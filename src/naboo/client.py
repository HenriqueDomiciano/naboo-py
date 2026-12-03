import logging
import time
from typing import Any, List, Tuple

import pyvisa


logger = logging.getLogger(__name__)


class LoggedVisaResource:
    """Wrapper around a PyVISA resource that logs all TX/RX traffic."""

    def __init__(self, resource: pyvisa.resources.MessageBasedResource):
        self._res = resource

    def write(self, message: str, *args: Any, **kwargs: Any) -> int:
        logger.debug("TX [ASCII]: %r", message)
        return self._res.write(message, *args, **kwargs)

    def read(self, *args: Any, **kwargs: Any) -> str:
        response = self._res.read(*args, **kwargs)
        logger.debug("RX [ASCII]: %r", response)
        return response

    def query(self, message: str, *args: Any, **kwargs: Any) -> str:
        # Logs TX and RX clearly without duplicating if write/read are separate
        logger.debug("TX [QUERY]: %r", message)
        response = self._res.query(message, *args, **kwargs)
        logger.debug("RX [QUERY]: %r", response)
        return response

    def write_raw(self, message: bytes) -> int:
        logger.debug("TX [%d B]: %s | raw=%r", len(message), message.hex(" "), message)
        return self._res.write_raw(message)

    def read_bytes(self, count: int, *args: Any, **kwargs: Any) -> bytes:
        data = self._res.read_bytes(count, *args, **kwargs)
        logger.debug("RX [%d B]: %s | raw=%r", len(data), data.hex(" "), data)
        return data

    def read_raw(self, *args: Any, **kwargs: Any) -> bytes:
        data = self._res.read_raw(*args, **kwargs)
        logger.debug("RX [%d B]: %s | raw=%r", len(data), data.hex(" "), data)
        return data

    def __getattr__(self, name: str) -> Any:
        # Forward all other PyVISA attributes/methods (timeout, termination, close, etc.)
        return getattr(self._res, name)


class NabooClient:
    """High-level pyvisa client for the Naboo SCPI digital output controller."""

    CHANNEL_COUNT = 9

    def __init__(self, resource_name: str, timeout_ms: int = 2000) -> None:
        self._rm = pyvisa.ResourceManager("@py")
        self.raw_resource = self._rm.open_resource(resource_name)
        self.raw_resource.timeout = timeout_ms
        self.raw_resource.write_termination = "\n"
        self.raw_resource.read_termination = "\n"
        self.inst = LoggedVisaResource(
            self.raw_resource
        ) 

    def close(self) -> None:
        self.inst.close()
        self._rm.close()

    def __enter__(self) -> "NabooClient":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def idn(self) -> str:
        return self.inst.query("*IDN?").strip()

    def queue_on(self, channel: int, duration_ms: int = 0) -> None:
        """
        Queue a digital output on command for the specified channel.
        """
        self._validate_channel(channel)
        self.inst.write(f"DIGital:ON {channel},{duration_ms}")

    def queue_off(self, channel: int, duration_ms: int = 0) -> None:
        """
        Queue a digital output off command for the specified channel.
        """
        self._validate_channel(channel)
        self.inst.write(f"DIGital:OFF {channel},{duration_ms}")

    def clear_queues(self) -> None:
        """
        Clear all queued commands for all channels.
        """
        self.inst.write("DIGital:CLEar")

    def execute(self) -> None:
        """
        Execute all queued commands for all channels.
        """
        self.inst.write("DIGital:EXECute")

    def execution_bitmap(self) -> int:
        """
        Get the execution bitmap, which indicates which channels are currently executing.
        Each bit in the bitmap corresponds to a channel (1-9). A bit value of
        1 indicates that the channel is executing, while a bit value of 0 indicates that it is idle.
        """
        return int(self.inst.query("DIGital:EXECute:STATe?").strip())

    def pin_state(self, channel: int) -> int:
        """
        Get the current state of the specified channel's digital output pin.
        Returns 1 if the pin is high (on) and 0 if the pin is low (off).
        """
        self._validate_channel(channel)
        return int(self.inst.query(f"DIGital:STATe? {channel}").strip())

    def get_queue(self, channel: int) -> List[Tuple[int, int]]:
        """
        Get the current queue for the specified channel.
        Returns a list of tuples representing the queued commands.
        """
        self._validate_channel(channel)
        raw = self.inst.query(f"DIGital:QUEue? {channel}").strip()
        if raw == "0" or raw == "":
            return []

        parts = [int(x) for x in raw.split(",")]
        if len(parts) % 2 != 0:
            raise ValueError(f"Unexpected queue response format: {raw!r}")

        return [(parts[i], parts[i + 1]) for i in range(0, len(parts), 2)]

    def wait_until_idle(
        self, poll_interval_s: float = 0.05, max_wait_s: float = 10.0
    ) -> None:
        """
        Wait until the execution bitmap returns to 0, indicating that all channels are idle.
        Raises a TimeoutError if the wait exceeds max_wait_s.
        """
        deadline = time.monotonic() + max_wait_s
        while self.execution_bitmap() != 0:
            if time.monotonic() > deadline:
                raise TimeoutError(
                    "Timed out waiting for Naboo execution_bitmap to return to 0."
                )
            time.sleep(poll_interval_s)

    def abort_channel(self, channel: int):
        """
        Abort execution for the specified channel.
        """
        self._validate_channel(channel)
        self.inst.write(f"DIGital:EXECute:ABORt {channel}")

    def abort_all_channels(self):
        """
        Abort execution for all channels.
        """
        self.inst.write("DIGital:EXECute:ABORt")

    def reset_channel(self, channel: int):
        """
        Reset the specified channel.
        """
        self._validate_channel(channel)
        self.inst.write(f"DIGital:RESet {channel}")

    @classmethod
    def _validate_channel(cls, channel: int) -> None:
        if not 1 <= channel <= cls.CHANNEL_COUNT:
            raise ValueError(
                f"Channel must be between 1 and {cls.CHANNEL_COUNT}, got {channel}"
            )

    def add_repeat(self, channel: int, repetition: int):
        """
        Add a repeat command for the specified channel.
        """
        self._validate_channel(channel)
        self.inst.write(f"DIGital:REPeat {channel},{repetition}")

    def get_repeat(self, channel: int) -> int:
        """
        Get the current repeat count for the specified channel.
        """
        self._validate_channel(channel)
        return int(self.inst.query(f"DIGital:REPeat? {channel}").strip())

    def execute_channel(self, channel: int):
        """
        Execute the specified channel.
        """
        self._validate_channel(channel)
        self.inst.write(f"DIGital:EXECute {channel}")


def discover_naboo_resource() -> str:
    rm = pyvisa.ResourceManager()
    try:
        resources = rm.list_resources()
        if not resources:
            raise RuntimeError(
                "No VISA resources found. Check USB connection and drivers."
            )
        print("Discovered VISA resources:", resources)
        for res in resources:
            if "USB" in res.upper():
                return res
        return resources[0]
    finally:
        rm.close()
