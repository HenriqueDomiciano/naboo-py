"""High-level pyvisa client for the Naboo SCPI digital output controller.

The Naboo drives ``NabooClient.CHANNEL_COUNT`` digital output pins. Each
channel has its own queue of timed steps that is loaded first and started
afterwards, so several channels can be prepared and then run together.

Conventions used by the firmware and mirrored by this module:

* Channels are 1-based (1..``NabooClient.CHANNEL_COUNT``).
* A queue is a list of steps; each step drives the pin to a state and holds
  it for a duration in milliseconds.
* A step with a duration of 0 ms sets the state and moves on immediately.
  Since the pin always keeps the last state that was set, a trailing
  zero-duration step is the way to leave a pin at a chosen level.
* When a queue finishes, the pin stays at the last state that was set.
  Aborting a running channel is the exception: it drives the pin low.
* A repeat count of 0 means "run until aborted".
* Every failure is reported as ``-1,"Execution error"`` in the error queue.

Errors are not raised by default. Unless ``check_errors=True`` is passed to
``NabooClient`` or the code runs inside ``NabooClient.checked()``, a command
the firmware rejects fails silently and only shows up in the error queue.

Quick start:
    >>> with NabooClient(discover_naboo_resource()) as naboo:
    ...     with naboo.checked():
    ...         naboo.upload_sequence(1, [Step(True, 100), Step(False, 100)], repeat=5)
    ...         naboo.execute_channel(1)
    ...     naboo.wait_channel_idle(1)

Mapping of methods to SCPI commands:

=============================  ===========================================
Method                         Command
=============================  ===========================================
``idn``                        ``*IDN?``
``reset``                      ``*RST``
``clear_status``               ``*CLS``
``operation_complete``         ``*OPC?``
``system_error``               ``SYSTem:ERRor?``
``queue_on``                   ``DIGital:ON <ch>,<ms>``
``queue_off``                  ``DIGital:OFF <ch>,<ms>``
``get_queue``                  ``DIGital:QUEue? <ch>``
``clear_queues``               ``DIGital:CLEar``
``reset_channel``              ``DIGital:RESet <ch>``
``add_repeat``                 ``DIGital:REPeat <ch>,<n>``
``get_repeat``                 ``DIGital:REPeat? <ch>``
``execute``                    ``DIGital:EXECute``
``execute_channel``            ``DIGital:EXECute <ch>``
``abort_all_channels``         ``DIGital:EXECute:ABORt``
``abort_channel``              ``DIGital:EXECute:ABORt <ch>``
``execution_bitmap``           ``DIGital:EXECute:STATe?``
``pin_state``                  ``DIGital:STATe? <ch>``
=============================  ===========================================

All other methods are built from these commands.
"""

from __future__ import annotations

import logging
import time
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import Any, List, Optional, Tuple

import pyvisa
from pyvisa.resources import SerialInstrument

logger = logging.getLogger(__name__)


class NabooError(RuntimeError):
    """Raised when the instrument reports one or more errors.

    The firmware reports every failure as ``-1,"Execution error"``, so the
    exception tells you that something failed and which command was being
    checked (see ``context``), but not why.

    Attributes:
        errors: List of ``(code, message)`` tuples read from the error queue.
    """

    def __init__(self, errors: Sequence[Tuple[int, str]], context: str = "") -> None:
        """Build the exception message from the queued errors.

        Args:
            errors: ``(code, message)`` tuples read from the error queue.
            context: Text prepended to the message, typically the command that
                was being checked.
        """
        self.errors = list(errors)
        detail = "; ".join(f"{c}: {m}" for c, m in self.errors)
        prefix = f"{context}: " if context else ""
        super().__init__(f"{prefix}{detail}")


@dataclass(frozen=True)
class Step:
    """One queued output step: drive the pin to a level and hold it.

    Steps are immutable and hashable. A step with ``duration_ms=0`` sets the
    level and the queue moves straight on to the next step, so the level is
    kept until another step changes it. After the last step of a queue, the
    pin stays at the level of that step.

    Attributes:
        state: Pin level to drive (True = high, False = low).
        duration_ms: Time to hold the level, in milliseconds. 0 means "set the
            level and continue immediately". The firmware stores the state in
            bit 31 of a 32-bit word, so the duration is limited to
            ``Step.MAX_MS`` (31 bits, about 24.8 days).

    Raises:
        ValueError: If ``duration_ms`` is outside ``0..MAX_MS``.

    Example:
        >>> Step(True, 100)   # high for 100 ms
        >>> Step(False, 0)    # go low and leave the pin low
    """

    state: bool
    duration_ms: int

    MAX_MS = 0x7FFF_FFFF

    def __post_init__(self) -> None:
        if not 0 <= self.duration_ms <= self.MAX_MS:
            raise ValueError(
                f"duration_ms must be in 0..{self.MAX_MS}, got {self.duration_ms}"
            )


class LoggedVisaResource:
    """Wrapper around a PyVISA resource that logs all TX/RX traffic.

    Traffic is logged at DEBUG level on this module's logger, so enable it
    with ``logging.getLogger("naboo.client").setLevel(logging.DEBUG)`` (or the
    equivalent for the package name in use). ASCII traffic is logged with
    ``repr``; raw traffic is logged as hex plus ``repr``.

    Any attribute not defined here (``timeout``, ``close``, termination
    settings, ...) is forwarded to the wrapped resource, for reading and for
    assignment, so ``wrapper.timeout = 300`` changes the real resource's
    timeout. As a consequence, new attributes cannot be stored on the wrapper
    itself.
    """

    def __init__(self, resource: pyvisa.resources.MessageBasedResource):
        """Wrap an open PyVISA resource.

        Args:
            resource: The resource whose traffic should be logged.
        """
        object.__setattr__(self, "_res", resource)

    def write(self, message: str, *args: Any, **kwargs: Any) -> int:
        """Send a string and log it.

        Args:
            message: Command to send.
            *args: Passed through to the wrapped resource.
            **kwargs: Passed through to the wrapped resource.

        Returns:
            The value returned by the wrapped resource (bytes written).
        """
        logger.debug("TX [ASCII]: %r", message)
        return self._res.write(message, *args, **kwargs)

    def read(self, *args: Any, **kwargs: Any) -> str:
        """Read a string response and log it.

        Returns:
            The response, with the termination character removed.
        """
        response = self._res.read(*args, **kwargs)
        logger.debug("RX [ASCII]: %r", response)
        return response

    def query(self, message: str, *args: Any, **kwargs: Any) -> str:
        """Send a string, read the reply and log both.

        Args:
            message: Query to send.
            *args: Passed through to the wrapped resource.
            **kwargs: Passed through to the wrapped resource.

        Returns:
            The reply, with the termination character removed.
        """
        logger.debug("TX [QUERY]: %r", message)
        response = self._res.query(message, *args, **kwargs)
        logger.debug("RX [QUERY]: %r", response)
        return response

    def write_raw(self, message: bytes) -> int:
        """Send raw bytes and log them as hex and repr.

        Returns:
            The value returned by the wrapped resource (bytes written).
        """
        logger.debug("TX [%d B]: %s | raw=%r", len(message), message.hex(" "), message)
        return self._res.write_raw(message)

    def read_bytes(self, count: int, *args: Any, **kwargs: Any) -> bytes:
        """Read exactly ``count`` bytes and log them.

        Args:
            count: Number of bytes to read.
            *args: Passed through to the wrapped resource.
            **kwargs: Passed through to the wrapped resource.
        """
        data = self._res.read_bytes(count, *args, **kwargs)
        logger.debug("RX [%d B]: %s | raw=%r", len(data), data.hex(" "), data)
        return data

    def read_raw(self, *args: Any, **kwargs: Any) -> bytes:
        """Read a raw response and log it.

        Returns:
            The unprocessed bytes, including any termination character.
        """
        data = self._res.read_raw(*args, **kwargs)
        logger.debug("RX [%d B]: %s | raw=%r", len(data), data.hex(" "), data)
        return data

    def __getattr__(self, name: str) -> Any:
        return getattr(self._res, name)

    def __setattr__(self, name: str, value: Any) -> None:
        setattr(self._res, name, value)


class NabooClient:
    """High-level client for the Naboo SCPI digital output controller.

    Typical workflow: load a sequence onto a channel (``upload_sequence`` or
    the ``queue_*`` methods), start it (``execute_channel`` or ``execute``),
    then wait for it to finish (``wait_channel_idle``), or do all three with
    ``run_and_wait``.

    Error handling: by default commands are fire-and-forget, so a rejected
    command raises nothing. Use ``check_errors=True`` to verify every command,
    or wrap a block in ``checked()`` to verify it once at the end. Client-side
    validation (channel range, duration range, queue space for
    ``upload_sequence``) always runs first and raises ``ValueError`` without
    sending anything.

    All methods that talk to the instrument can also raise
    ``pyvisa.errors.VisaIOError`` (for example on an I/O timeout), and
    ``NabooError`` when ``check_errors`` is enabled.

    Firmware behaviour to be aware of:

    * Channels are 1-based (1..``CHANNEL_COUNT``).
    * A step with a duration of 0 ms sets the pin state and moves on
      immediately.
    * The pin always keeps the last state that was set, including after a
      queue has finished running. Aborting a channel drives it low.
    * A repeat count of 0 means "run until aborted".
    * Every failure is reported as ``-1,"Execution error"``, so the error
      queue shows that something failed, not what.
    * ``DIGital:EXECute`` accepts at most one channel, so starting several
      specific channels takes one command each.

    Attributes:
        CHANNEL_COUNT: Number of output channels.
        QUEUE_CAPACITY: Steps per channel queue. The firmware has no command
            that reports this, so it must match ``QUEUE_LEN`` in the firmware.
        check_errors: Whether every write is followed by an error-queue poll.
        inst: Logging wrapper around the PyVISA resource.
        raw_resource: The underlying PyVISA resource.

    Example:
        >>> with NabooClient(discover_naboo_resource()) as naboo:
        ...     naboo.run_and_wait(1, [Step(True, 100), Step(False, 100)], repeat=5)
    """

    CHANNEL_COUNT = 9
    QUEUE_CAPACITY = 256

    def __init__(
        self,
        resource_name: str,
        timeout_ms: int = 2000,
        baud_rate: int = 115200,
        check_errors: bool = False,
    ) -> None:
        """Open the serial resource and configure terminations.

        Both read and write termination are set to ``"\\n"``.

        Args:
            resource_name: VISA resource string, e.g. ``ASRL/dev/ttyACM0::INSTR``.
            timeout_ms: I/O timeout in milliseconds.
            baud_rate: Serial baud rate, passed to PyVISA as a keyword.
            check_errors: If True, every write is followed by a
                ``SYSTem:ERRor?`` poll and a ``NabooError`` is raised on
                failure. This doubles serial traffic, so it is off by
                default; ``checked()`` offers the same check per block.

        Raises:
            pyvisa.errors.VisaIOError: If the resource cannot be opened.
        """
        self._rm = pyvisa.ResourceManager("@py")
        self.raw_resource = self._rm.open_resource(resource_name)
        if isinstance(self.raw_resource, SerialInstrument):
            self.raw_resource.baud_rate = baud_rate
        self.raw_resource.timeout = timeout_ms
        self.raw_resource.write_termination = "\n"
        self.raw_resource.read_termination = "\n"
        self.inst = LoggedVisaResource(self.raw_resource)
        self.check_errors = check_errors

    def close(self) -> None:
        """Close the instrument and the resource manager.

        Running channels are not stopped and pins keep their current level.
        Call ``safe_state()`` first if the outputs must be left idle.
        """
        self.inst.close()
        self._rm.close()

    def __enter__(self) -> NabooClient:
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def _write(self, command: str) -> None:
        """Send a command and, if ``check_errors`` is set, raise on any error.

        Raises:
            NabooError: If ``check_errors`` is set and the error queue is not
                empty after the command.
        """
        self.inst.write(command)
        if self.check_errors:
            errors = self.drain_errors()
            if errors:
                raise NabooError(errors, context=command)

    def _query_int(self, command: str) -> int:
        """Send a query and parse the reply as an integer.

        Raises:
            ValueError: If the reply is not an integer.
        """
        return int(self.inst.query(command).strip())

    @classmethod
    def _validate_channel(cls, channel: int) -> None:
        """Raise ValueError unless ``channel`` is in ``1..CHANNEL_COUNT``."""
        if not 1 <= channel <= cls.CHANNEL_COUNT:
            raise ValueError(
                f"Channel must be between 1 and {cls.CHANNEL_COUNT}, got {channel}"
            )

    def idn(self) -> str:
        """Query ``*IDN?``.

        Returns:
            The identification string: manufacturer, model, serial, version.
        """
        return self.inst.query("*IDN?").strip()

    def reset(self) -> None:
        """Send ``*RST``: abort all channels, clear all queues and reset repeats to 1.

        The error queue is not cleared; use ``clear_status()`` for that.
        """
        self._write("*RST")

    def clear_status(self) -> None:
        """Send ``*CLS``: clear the error queue."""
        self._write("*CLS")

    def operation_complete(self) -> bool:
        """Query ``*OPC?``.

        This is a single, non-blocking query. To wait for completion use
        ``wait_until_idle`` or ``wait_channel_idle``.

        Returns:
            True if no channel is executing, False otherwise.
        """
        return self._query_int("*OPC?") == 1

    def system_error(self) -> Tuple[int, str]:
        """Query ``SYSTem:ERRor?`` and pop one entry from the error queue.

        Returns:
            ``(code, message)``. ``(0, "No error")`` means the queue is empty.
            Quotes around the message are removed.

        Raises:
            ValueError: If the reply does not start with an integer code.
        """
        raw = self.inst.query("SYSTem:ERRor?").strip()
        code, _, msg = raw.partition(",")
        return int(code), msg.strip().strip('"')

    def drain_errors(self, max_errors: int = 16) -> List[Tuple[int, str]]:
        """Read the error queue until it reports "No error".

        Args:
            max_errors: Upper bound on reads, as protection against a queue
                that never empties. If the queue holds more entries, the
                remainder is left in the queue.

        Returns:
            All errors read, as ``(code, message)`` tuples. Empty if none.
        """
        errors: List[Tuple[int, str]] = []
        for _ in range(max_errors):
            code, msg = self.system_error()
            if code == 0:
                break
            errors.append((code, msg))
        return errors

    def raise_on_error(self, context: str = "") -> None:
        """Drain the error queue and raise if it held anything.

        Args:
            context: Text prepended to the exception message.

        Raises:
            NabooError: If at least one error was queued.
        """
        errors = self.drain_errors()
        if errors:
            raise NabooError(errors, context)

    def checked(self) -> _CheckedBlock:
        """Return a context manager that verifies a block ran without errors.

        The error queue is cleared on entry; on a clean exit it is drained
        and ``NabooError`` is raised if anything was queued. If the block
        itself raises, the original exception propagates and the error queue
        is not read. This costs two extra round trips per block, much less
        than ``check_errors=True`` for blocks with many commands.

        Because the firmware reports every failure the same way, the exception
        says that something in the block failed, not which command.

        Returns:
            A context manager that yields this client.

        Raises:
            NabooError: On exit, if the firmware queued any error.

        Example:
            >>> with naboo.checked():
            ...     naboo.queue_on(1, 100)
            ...     naboo.execute_channel(1)
        """
        return _CheckedBlock(self)

    def queue_on(self, channel: int, duration_ms: int = 0) -> None:
        """Queue an "on" step (``DIGital:ON``).

        With the default duration of 0 ms the pin is set high and the queue
        continues immediately; the pin stays high until a later step (or an
        abort) changes it.

        Args:
            channel: Channel number, 1-based.
            duration_ms: How long to hold the pin high, in milliseconds.
                0 means "set high and continue immediately".

        Raises:
            ValueError: If the channel or duration is out of range.
        """
        self._queue_step(channel, True, duration_ms)

    def queue_off(self, channel: int, duration_ms: int = 0) -> None:
        """Queue an "off" step (``DIGital:OFF``).

        With the default duration of 0 ms the pin is set low and the queue
        continues immediately; the pin stays low until a later step changes it.

        Args:
            channel: Channel number, 1-based.
            duration_ms: How long to hold the pin low, in milliseconds.
                0 means "set low and continue immediately".

        Raises:
            ValueError: If the channel or duration is out of range.
        """
        self._queue_step(channel, False, duration_ms)

    def queue_step(self, channel: int, step: Step) -> None:
        """Queue a ``Step`` object on a channel.

        Args:
            channel: Channel number, 1-based.
            step: The step to append to the channel's queue.

        Raises:
            ValueError: If the channel is out of range.
        """
        self._queue_step(channel, step.state, step.duration_ms)

    def _queue_step(self, channel: int, state: bool, duration_ms: int) -> None:
        """Validate and send a single ON/OFF queue command."""
        self._validate_channel(channel)
        Step(state, duration_ms)
        verb = "ON" if state else "OFF"
        self._write(f"DIGital:{verb} {channel},{duration_ms}")

    def queue_steps(self, channel: int, steps: Iterable[Step]) -> None:
        """Queue several steps on a channel, in order.

        One command is sent per step. The queue space is not checked here; use
        ``upload_sequence`` for a check that happens before anything is sent.

        Args:
            channel: Channel number, 1-based.
            steps: Steps to append, in order.

        Raises:
            ValueError: If the channel is out of range.
        """
        for step in steps:
            self.queue_step(channel, step)

    def queue_pulse(
        self, channel: int, high_ms: int, low_ms: int = 0, count: int = 1
    ) -> None:
        """Queue ``count`` pulses, each high for ``high_ms`` then low for ``low_ms``.

        With the default ``low_ms=0`` the pin goes low immediately after each
        high phase, so consecutive pulses have no gap between them. After the
        last pulse the pin stays low.

        Args:
            channel: Channel number, 1-based.
            high_ms: Duration of the high phase, in milliseconds.
            low_ms: Duration of the low phase, in milliseconds.
            count: Number of pulses to queue (at least 1). Each pulse uses
                two queue slots.

        Raises:
            ValueError: If ``count`` is below 1 or other arguments are invalid.
        """
        if count < 1:
            raise ValueError("count must be >= 1")
        for _ in range(count):
            self.queue_on(channel, high_ms)
            self.queue_off(channel, low_ms)

    def clear_queues(self) -> None:
        """Send ``DIGital:CLEar``: empty every queue and reset every repeat count to 1."""
        self._write("DIGital:CLEar")

    def reset_channel(self, channel: int) -> None:
        """Send ``DIGital:RESet``: empty one channel's queue and reset its repeat to 1.

        A run already in progress is not affected, because the worker uses a
        private copy of the queue taken when the run starts.

        Args:
            channel: Channel number, 1-based.

        Raises:
            ValueError: If the channel is out of range.
        """
        self._validate_channel(channel)
        self._write(f"DIGital:RESet {channel}")

    def get_queue(self, channel: int) -> List[Tuple[int, int]]:
        """Read back a channel's queue.

        Args:
            channel: Channel number, 1-based.

        Returns:
            A list of ``(state, duration_ms)`` tuples with state 1 or 0.
            Empty if the queue is empty.

        Raises:
            ValueError: If the channel is out of range or the reply is
                malformed.
        """
        self._validate_channel(channel)
        raw = self.inst.query(f"DIGital:QUEue? {channel}").strip()
        if raw in ("0", ""):
            return []
        parts = [int(x) for x in raw.split(",")]
        if len(parts) % 2 != 0:
            raise ValueError(f"Unexpected queue response format: {raw!r}")
        return [(parts[i], parts[i + 1]) for i in range(0, len(parts), 2)]

    def get_steps(self, channel: int) -> List[Step]:
        """Read back a channel's queue as ``Step`` objects.

        Args:
            channel: Channel number, 1-based.

        Returns:
            The queued steps in order; empty if the queue is empty.

        Raises:
            ValueError: If the channel is out of range or the reply is
                malformed.
        """
        return [Step(bool(s), d) for s, d in self.get_queue(channel)]

    def queue_length(self, channel: int) -> int:
        """Return the number of steps queued on a channel.

        The firmware has no dedicated command for this; it is the number of
        steps returned by ``DIGital:QUEue?``, so the whole queue is
        transferred.

        Args:
            channel: Channel number, 1-based.

        Raises:
            ValueError: If the channel is out of range.
        """
        return len(self.get_queue(channel))

    def queue_free(self, channel: int) -> int:
        """Return how many more steps fit on a channel.

        Computed from ``QUEUE_CAPACITY``, which must match the firmware's
        queue size.

        Args:
            channel: Channel number, 1-based.

        Raises:
            ValueError: If the channel is out of range.
        """
        return self.QUEUE_CAPACITY - self.queue_length(channel)

    def add_repeat(self, channel: int, repetition: int) -> None:
        """Set how many times a channel's queue runs per execution.

        Despite the name, this replaces the current repeat count rather than
        adding to it; ``set_repeat`` is an alias with a more accurate name.

        Args:
            channel: Channel number, 1-based.
            repetition: Number of runs. 0 means run until aborted.

        Raises:
            ValueError: If ``repetition`` is negative or the channel is invalid.
        """
        if repetition < 0:
            raise ValueError("repetition must be >= 0")
        self._validate_channel(channel)
        self._write(f"DIGital:REPeat {channel},{repetition}")

    set_repeat = add_repeat

    def get_repeat(self, channel: int) -> int:
        """Query the repeat count of a channel (0 means until aborted).

        Args:
            channel: Channel number, 1-based.

        Raises:
            ValueError: If the channel is out of range.
        """
        self._validate_channel(channel)
        return self._query_int(f"DIGital:REPeat? {channel}")

    def upload_sequence(
        self,
        channel: int,
        steps: Sequence[Step],
        repeat: int = 1,
        replace: bool = True,
    ) -> None:
        """Load a complete sequence onto a channel without starting it.

        With ``replace=True`` this sends ``DIGital:RESet`` first, then one
        command per step, then the repeat count. A run already in progress on
        the channel is not affected (see ``reset_channel``).

        Args:
            channel: Channel number, 1-based.
            steps: Steps to queue, in order.
            repeat: Repeat count (0 means until aborted).
            replace: If True, the channel's queue is cleared first. If False,
                the steps are appended to what is already queued.

        Raises:
            ValueError: If the channel or repeat count is invalid, or the
                sequence does not fit in the free queue space. The space is
                checked before any step is sent, so a sequence that is too
                long leaves the queue empty (``replace=True``) or unchanged
                (``replace=False``).
        """
        self._validate_channel(channel)
        if replace:
            self.reset_channel(channel)
        free = self.queue_free(channel)
        if len(steps) > free:
            raise ValueError(
                f"Sequence of {len(steps)} steps does not fit "
                f"({free} free on channel {channel})"
            )
        self.queue_steps(channel, steps)
        self.add_repeat(channel, repeat)

    def execute(self) -> None:
        """Start every channel that has a non-empty queue (``DIGital:EXECute``).

        All channels are started by a single command, so this is the way to
        start several channels at the same moment. Returns immediately without
        waiting for the channels to finish.
        """
        self._write("DIGital:EXECute")

    def execute_channel(self, channel: int) -> None:
        """Start a single channel (``DIGital:EXECute <ch>``).

        The instrument reports an error if the channel is already running.
        Returns immediately without waiting for the run to finish; use
        ``wait_channel_idle`` for that.

        Args:
            channel: Channel number, 1-based.

        Raises:
            ValueError: If the channel is out of range.
        """
        self._validate_channel(channel)
        self._write(f"DIGital:EXECute {channel}")

    def execute_channels(self, channels: Iterable[int]) -> None:
        """Start several specific channels.

        One command is sent per channel, so the channels do not start at
        exactly the same instant. Use ``execute()`` to start all queued
        channels with a single command.

        Args:
            channels: Channel numbers, 1-based, started in the given order.

        Raises:
            ValueError: If a channel is out of range. Channels earlier in the
                iterable have already been started at that point.
        """
        for ch in channels:
            self.execute_channel(ch)

    def abort_channel(self, channel: int) -> None:
        """Abort a running channel; its pin is driven low.

        Args:
            channel: Channel number, 1-based.

        Raises:
            ValueError: If the channel is out of range.
        """
        self._validate_channel(channel)
        self._write(f"DIGital:EXECute:ABORt {channel}")

    def abort_all_channels(self) -> None:
        """Abort every running channel; their pins are driven low."""
        self._write("DIGital:EXECute:ABORt")

    def execution_bitmap(self) -> int:
        """Query ``DIGital:EXECute:STATe?``.

        Returns:
            Bitmap where bit ``n-1`` is set while channel ``n`` is executing.
            0 means every channel is idle.
        """
        return self._query_int("DIGital:EXECute:STATe?")

    def running_channels(self) -> List[int]:
        """Return the 1-based numbers of all channels currently executing."""
        bitmap = self.execution_bitmap()
        return [
            ch for ch in range(1, self.CHANNEL_COUNT + 1) if bitmap & (1 << (ch - 1))
        ]

    def is_running(self, channel: int) -> bool:
        """Return True if the channel is currently executing.

        Args:
            channel: Channel number, 1-based.

        Raises:
            ValueError: If the channel is out of range.
        """
        self._validate_channel(channel)
        return bool(self.execution_bitmap() & (1 << (channel - 1)))

    def pin_state(self, channel: int) -> int:
        """Query the current output level of a channel.

        The level is the last state that was set, so it is also valid for an
        idle channel whose queue has finished.

        Args:
            channel: Channel number, 1-based.

        Returns:
            1 if the pin is high, 0 if it is low.

        Raises:
            ValueError: If the channel is out of range.
        """
        self._validate_channel(channel)
        return self._query_int(f"DIGital:STATe? {channel}")

    def pin_states(self) -> List[int]:
        """Return the output level of every channel (index 0 is channel 1).

        Each channel is queried separately, so this costs one round trip per
        channel and the values are not an atomic snapshot.
        """
        return [self.pin_state(ch) for ch in range(1, self.CHANNEL_COUNT + 1)]

    def wait_until_idle(
        self, poll_interval_s: float = 0.05, max_wait_s: float = 10.0
    ) -> None:
        """Block until every channel is idle.

        Polls ``DIGital:EXECute:STATe?`` until it returns 0. A channel running
        with a repeat count of 0 never becomes idle, so abort it first or this
        times out.

        Args:
            poll_interval_s: Delay between polls, in seconds.
            max_wait_s: Maximum time to wait, in seconds. Raise this for
                sequences that run longer than the default.

        Raises:
            TimeoutError: If a channel is still running after ``max_wait_s``.
        """
        deadline = time.monotonic() + max_wait_s
        while self.execution_bitmap() != 0:
            if time.monotonic() > deadline:
                raise TimeoutError(
                    "Timed out waiting for Naboo execution_bitmap to return to 0."
                )
            time.sleep(poll_interval_s)

    def wait_channel_idle(
        self, channel: int, poll_interval_s: float = 0.05, max_wait_s: float = 10.0
    ) -> None:
        """Block until one channel is idle.

        Other channels are ignored, whether or not they are running. A channel
        running with a repeat count of 0 never becomes idle, so abort it first
        or this times out.

        Args:
            channel: Channel number, 1-based.
            poll_interval_s: Delay between polls, in seconds.
            max_wait_s: Maximum time to wait, in seconds. Raise this for
                sequences that run longer than the default.

        Raises:
            ValueError: If the channel is out of range.
            TimeoutError: If the channel is still running after ``max_wait_s``.
        """
        self._validate_channel(channel)
        deadline = time.monotonic() + max_wait_s
        while self.is_running(channel):
            if time.monotonic() > deadline:
                raise TimeoutError(
                    f"Timed out waiting for channel {channel} to finish."
                )
            time.sleep(poll_interval_s)

    def run_and_wait(
        self,
        channel: int,
        steps: Sequence[Step],
        repeat: int = 1,
        max_wait_s: float = 10.0,
    ) -> None:
        """Upload a sequence, run it and block until it finishes.

        The channel's queue is replaced by ``steps``. When this returns, the
        pin is at the level of the last step.

        Args:
            channel: Channel number, 1-based.
            steps: Steps to run, in order.
            repeat: Number of runs (at least 1).
            max_wait_s: Maximum time to wait for completion, in seconds. This
                is a fixed limit, not derived from the steps, so raise it when
                the total sequence time (all durations times ``repeat``)
                exceeds the default.

        Raises:
            ValueError: If ``repeat`` is 0, since that never finishes on its
                own (use ``upload_sequence`` and ``execute_channel`` instead),
                or if the channel is invalid or the sequence does not fit in
                the queue.
            TimeoutError: If the run is not finished within ``max_wait_s``. The
                channel keeps running; call ``abort_channel`` to stop it.
        """
        if repeat == 0:
            raise ValueError(
                "repeat=0 runs until aborted; use upload_sequence + execute_channel"
            )
        self.upload_sequence(channel, steps, repeat)
        self.execute_channel(channel)
        self.wait_channel_idle(channel, max_wait_s=max_wait_s)

    def safe_state(self) -> None:
        """Abort every channel and clear every queue.

        Aborting drives the pins of running channels low. Channels that were
        already idle keep the level they last had.
        """
        self.abort_all_channels()
        self.clear_queues()


class _CheckedBlock:
    """Context manager returned by ``NabooClient.checked()``.

    Clears the error queue on entry and, if the block completes without
    raising, drains it on exit and raises ``NabooError`` if it held anything.
    """

    def __init__(self, client: NabooClient) -> None:
        self._client = client

    def __enter__(self) -> NabooClient:
        self._client.clear_status()
        return self._client

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if exc_type is None:
            self._client.raise_on_error("checked block")


def discover_naboo_resource(prefer: Optional[str] = "USB") -> str:
    """Find a VISA resource to connect to.

    The resources are only listed, not opened or probed, so the result is the
    first name that matches, not a confirmed Naboo. If several devices are
    connected, pass the resource name to ``NabooClient`` directly.

    Args:
        prefer: Substring to look for (case-insensitive) in resource names.
            Pass None to take the first resource found.

    Returns:
        The first resource matching ``prefer``, or the first resource if none match.

    Raises:
        RuntimeError: If no VISA resources are found.
    """
    rm = pyvisa.ResourceManager("@py")
    try:
        resources = rm.list_resources()
        if not resources:
            raise RuntimeError(
                "No VISA resources found. Check USB connection and drivers."
            )
        logger.info("Discovered VISA resources: %s", resources)
        if prefer:
            for res in resources:
                if prefer.upper() in res.upper():
                    return res
        return resources[0]
    finally:
        rm.close()
