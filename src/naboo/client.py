"""High-level pyvisa client for the Naboo SCPI digital output controller.

Conventions used by the firmware and mirrored by this module:

* Channels are 1-based (1..``NabooClient.CHANNEL_COUNT``).
* A queue is a list of steps; each step drives the pin to a state and holds
  it for a duration in milliseconds.
* A repeat count of 0 means "run until aborted".
* Every failure is reported as ``-1,"Execution error"`` in the error queue.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Any, Iterable, List, Optional, Sequence, Tuple

import pyvisa

logger = logging.getLogger(__name__)


class NabooError(RuntimeError):
    """Raised when the instrument reports one or more errors.

    Attributes:
        errors: List of ``(code, message)`` tuples read from the error queue.
    """

    def __init__(self, errors: Sequence[Tuple[int, str]], context: str = "") -> None:
        self.errors = list(errors)
        detail = "; ".join(f"{c}: {m}" for c, m in self.errors)
        prefix = f"{context}: " if context else ""
        super().__init__(f"{prefix}{detail}")


@dataclass(frozen=True)
class Step:
    """One queued output step.

    Attributes:
        state: Pin level to drive (True = high, False = low).
        duration_ms: Time to hold the level, in milliseconds. The firmware
            stores the state in bit 31 of a 32-bit word, so the duration is
            limited to ``Step.MAX_MS`` (31 bits).

    Raises:
        ValueError: If ``duration_ms`` is outside ``0..MAX_MS``.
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

    Traffic is logged at DEBUG level on this module's logger. Any attribute
    not defined here (``timeout``, ``close``, termination settings, ...) is
    forwarded to the wrapped resource, for reading and for assignment, so
    ``wrapper.timeout = 300`` changes the real resource's timeout.
    """

    def __init__(self, resource: pyvisa.resources.MessageBasedResource):
        object.__setattr__(self, "_res", resource)

    def write(self, message: str, *args: Any, **kwargs: Any) -> int:
        """Send a string and log it."""
        logger.debug("TX [ASCII]: %r", message)
        return self._res.write(message, *args, **kwargs)

    def read(self, *args: Any, **kwargs: Any) -> str:
        """Read a string response and log it."""
        response = self._res.read(*args, **kwargs)
        logger.debug("RX [ASCII]: %r", response)
        return response

    def query(self, message: str, *args: Any, **kwargs: Any) -> str:
        """Send a string, read the reply and log both."""
        logger.debug("TX [QUERY]: %r", message)
        response = self._res.query(message, *args, **kwargs)
        logger.debug("RX [QUERY]: %r", response)
        return response

    def write_raw(self, message: bytes) -> int:
        """Send raw bytes and log them as hex and repr."""
        logger.debug("TX [%d B]: %s | raw=%r", len(message), message.hex(" "), message)
        return self._res.write_raw(message)

    def read_bytes(self, count: int, *args: Any, **kwargs: Any) -> bytes:
        """Read exactly ``count`` bytes and log them."""
        data = self._res.read_bytes(count, *args, **kwargs)
        logger.debug("RX [%d B]: %s | raw=%r", len(data), data.hex(" "), data)
        return data

    def read_raw(self, *args: Any, **kwargs: Any) -> bytes:
        """Read a raw response and log it."""
        data = self._res.read_raw(*args, **kwargs)
        logger.debug("RX [%d B]: %s | raw=%r", len(data), data.hex(" "), data)
        return data

    def __getattr__(self, name: str) -> Any:
        return getattr(self._res, name)

    def __setattr__(self, name: str, value: Any) -> None:
        setattr(self._res, name, value)


class NabooClient:
    """High-level client for the Naboo SCPI digital output controller.

    Firmware behaviour to be aware of:

    * Channels are 1-based (1..``CHANNEL_COUNT``).
    * A repeat count of 0 means "run until aborted".
    * Every failure is reported as ``-1,"Execution error"``, so the error
      queue shows that something failed, not what.
    * ``DIGital:EXECute`` accepts at most one channel, so starting several
      specific channels takes one command each.

    Attributes:
        CHANNEL_COUNT: Number of output channels.
        QUEUE_CAPACITY: Steps per channel queue. The firmware has no command
            that reports this, so it must match ``QUEUE_LEN`` in the firmware.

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

        Args:
            resource_name: VISA resource string, e.g. ``ASRL/dev/ttyACM0::INSTR``.
            timeout_ms: I/O timeout in milliseconds.
            baud_rate: Serial baud rate, passed to PyVISA as a keyword.
            check_errors: If True, every write is followed by a
                ``SYSTem:ERRor?`` poll and a ``NabooError`` is raised on
                failure. This doubles serial traffic, so it is off by
                default; ``checked()`` offers the same check per block.
        """
        self._rm = pyvisa.ResourceManager("@py")
        self.raw_resource = self._rm.open_resource(resource_name, baud_rate=baud_rate)
        self.raw_resource.timeout = timeout_ms
        self.raw_resource.write_termination = "\n"
        self.raw_resource.read_termination = "\n"
        self.inst = LoggedVisaResource(self.raw_resource)
        self.check_errors = check_errors

    def close(self) -> None:
        """Close the instrument and the resource manager."""
        self.inst.close()
        self._rm.close()

    def __enter__(self) -> "NabooClient":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def _write(self, command: str) -> None:
        """Send a command and, if ``check_errors`` is set, raise on any error."""
        self.inst.write(command)
        if self.check_errors:
            errors = self.drain_errors()
            if errors:
                raise NabooError(errors, context=command)

    def _query_int(self, command: str) -> int:
        """Send a query and parse the reply as an integer."""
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
        """Send ``*RST``: abort all channels, clear all queues and reset repeats to 1."""
        self._write("*RST")

    def clear_status(self) -> None:
        """Send ``*CLS``: clear the error queue."""
        self._write("*CLS")

    def operation_complete(self) -> bool:
        """Query ``*OPC?``.

        Returns:
            True if no channel is executing, False otherwise.
        """
        return self._query_int("*OPC?") == 1

    def system_error(self) -> Tuple[int, str]:
        """Query ``SYSTem:ERRor?`` and pop one entry from the error queue.

        Returns:
            ``(code, message)``. ``(0, "No error")`` means the queue is empty.
        """
        raw = self.inst.query("SYSTem:ERRor?").strip()
        code, _, msg = raw.partition(",")
        return int(code), msg.strip().strip('"')

    def drain_errors(self, max_errors: int = 16) -> List[Tuple[int, str]]:
        """Read the error queue until it reports "No error".

        Args:
            max_errors: Upper bound on reads, as protection against a queue
                that never empties.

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

    def checked(self) -> "_CheckedBlock":
        """Return a context manager that verifies a block ran without errors.

        The error queue is cleared on entry; on a clean exit it is drained
        and ``NabooError`` is raised if anything was queued.

        Example:
            >>> with naboo.checked():
            ...     naboo.queue_on(1, 100)
            ...     naboo.execute_channel(1)
        """
        return _CheckedBlock(self)

    def queue_on(self, channel: int, duration_ms: int = 0) -> None:
        """Queue an "on" step (``DIGital:ON``).

        Args:
            channel: Channel number, 1-based.
            duration_ms: How long to hold the pin high, in milliseconds.

        Raises:
            ValueError: If the channel or duration is out of range.
        """
        self._queue_step(channel, True, duration_ms)

    def queue_off(self, channel: int, duration_ms: int = 0) -> None:
        """Queue an "off" step (``DIGital:OFF``).

        Args:
            channel: Channel number, 1-based.
            duration_ms: How long to hold the pin low, in milliseconds.

        Raises:
            ValueError: If the channel or duration is out of range.
        """
        self._queue_step(channel, False, duration_ms)

    def queue_step(self, channel: int, step: Step) -> None:
        """Queue a ``Step`` object on a channel."""
        self._queue_step(channel, step.state, step.duration_ms)

    def _queue_step(self, channel: int, state: bool, duration_ms: int) -> None:
        """Validate and send a single ON/OFF queue command."""
        self._validate_channel(channel)
        Step(state, duration_ms)
        verb = "ON" if state else "OFF"
        self._write(f"DIGital:{verb} {channel},{duration_ms}")

    def queue_steps(self, channel: int, steps: Iterable[Step]) -> None:
        """Queue several steps on a channel, in order."""
        for step in steps:
            self.queue_step(channel, step)

    def queue_pulse(
        self, channel: int, high_ms: int, low_ms: int = 0, count: int = 1
    ) -> None:
        """Queue ``count`` pulses, each high for ``high_ms`` then low for ``low_ms``.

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
        """
        self._validate_channel(channel)
        self._write(f"DIGital:RESet {channel}")

    def get_queue(self, channel: int) -> List[Tuple[int, int]]:
        """Read back a channel's queue.

        Returns:
            A list of ``(state, duration_ms)`` tuples with state 1 or 0.
            Empty if the queue is empty.

        Raises:
            ValueError: If the reply is malformed.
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
        """Read back a channel's queue as ``Step`` objects."""
        return [Step(bool(s), d) for s, d in self.get_queue(channel)]

    def queue_length(self, channel: int) -> int:
        """Return the number of steps queued on a channel.

        The firmware has no dedicated command for this; it is the number of
        steps returned by ``DIGital:QUEue?``.
        """
        return len(self.get_queue(channel))

    def queue_free(self, channel: int) -> int:
        """Return how many more steps fit on a channel.

        Computed from ``QUEUE_CAPACITY``, which must match the firmware's
        queue size.
        """
        return self.QUEUE_CAPACITY - self.queue_length(channel)

    def add_repeat(self, channel: int, repetition: int) -> None:
        """Set how many times a channel's queue runs per execution.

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
        """Query the repeat count of a channel (0 means until aborted)."""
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

        Args:
            channel: Channel number, 1-based.
            steps: Steps to queue, in order.
            repeat: Repeat count (0 means until aborted).
            replace: If True, the channel's queue is cleared first.

        Raises:
            ValueError: If the sequence does not fit in the free queue space.
                This is checked before any step is sent.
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
        """Start every channel that has a non-empty queue (``DIGital:EXECute``)."""
        self._write("DIGital:EXECute")

    def execute_channel(self, channel: int) -> None:
        """Start a single channel (``DIGital:EXECute <ch>``).

        The instrument reports an error if the channel is already running.
        """
        self._validate_channel(channel)
        self._write(f"DIGital:EXECute {channel}")

    def execute_channels(self, channels: Iterable[int]) -> None:
        """Start several specific channels.

        One command is sent per channel, so the channels do not start at
        exactly the same instant. Use ``execute()`` to start all queued
        channels with a single command.
        """
        for ch in channels:
            self.execute_channel(ch)

    def abort_channel(self, channel: int) -> None:
        """Abort a running channel; its pin is driven low."""
        self._validate_channel(channel)
        self._write(f"DIGital:EXECute:ABORt {channel}")

    def abort_all_channels(self) -> None:
        """Abort every running channel."""
        self._write("DIGital:EXECute:ABORt")

    def execution_bitmap(self) -> int:
        """Query ``DIGital:EXECute:STATe?``.

        Returns:
            Bitmap where bit ``n-1`` is set while channel ``n`` is executing.
        """
        return self._query_int("DIGital:EXECute:STATe?")

    def running_channels(self) -> List[int]:
        """Return the 1-based numbers of all channels currently executing."""
        bitmap = self.execution_bitmap()
        return [
            ch for ch in range(1, self.CHANNEL_COUNT + 1) if bitmap & (1 << (ch - 1))
        ]

    def is_running(self, channel: int) -> bool:
        """Return True if the channel is currently executing."""
        self._validate_channel(channel)
        return bool(self.execution_bitmap() & (1 << (channel - 1)))

    def pin_state(self, channel: int) -> int:
        """Query the current output level of a channel.

        Returns:
            1 if the pin is high, 0 if it is low.
        """
        self._validate_channel(channel)
        return self._query_int(f"DIGital:STATe? {channel}")

    def pin_states(self) -> List[int]:
        """Return the output level of every channel (index 0 is channel 1).

        Each channel is queried separately, so this costs one round trip per channel.
        """
        return [self.pin_state(ch) for ch in range(1, self.CHANNEL_COUNT + 1)]

    def wait_until_idle(
        self, poll_interval_s: float = 0.05, max_wait_s: float = 10.0
    ) -> None:
        """Block until every channel is idle.

        Args:
            poll_interval_s: Delay between polls, in seconds.
            max_wait_s: Maximum time to wait, in seconds.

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

        Args:
            channel: Channel number, 1-based.
            poll_interval_s: Delay between polls, in seconds.
            max_wait_s: Maximum time to wait, in seconds.

        Raises:
            TimeoutError: If the channel is still running after ``max_wait_s``.
        """
        self._validate_channel(channel)
        deadline = time.monotonic() + max_wait_s
        while self.is_running(channel):
            if time.monotonic() > deadline:
                raise TimeoutError(f"Timed out waiting for channel {channel} to finish.")
            time.sleep(poll_interval_s)

    def run_and_wait(
        self,
        channel: int,
        steps: Sequence[Step],
        repeat: int = 1,
        max_wait_s: float = 10.0,
    ) -> None:
        """Upload a sequence, run it and block until it finishes.

        Args:
            channel: Channel number, 1-based.
            steps: Steps to run, in order.
            repeat: Number of runs (at least 1).
            max_wait_s: Maximum time to wait for completion, in seconds.

        Raises:
            ValueError: If ``repeat`` is 0, since that never finishes on its
                own. Use ``upload_sequence`` and ``execute_channel`` instead.
            TimeoutError: If the run is not finished within ``max_wait_s``.
        """
        if repeat == 0:
            raise ValueError(
                "repeat=0 runs until aborted; use upload_sequence + execute_channel"
            )
        self.upload_sequence(channel, steps, repeat)
        self.execute_channel(channel)
        self.wait_channel_idle(channel, max_wait_s=max_wait_s)

    def safe_state(self) -> None:
        """Abort every channel and clear every queue."""
        self.abort_all_channels()
        self.clear_queues()


class _CheckedBlock:
    """Context manager returned by ``NabooClient.checked()``."""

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
