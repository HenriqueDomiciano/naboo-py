import argparse
import sys
import time
from typing import List, Tuple

import pyvisa


class NabooClient:
    """High-level pyvisa client for the Naboo SCPI digital output controller."""

    CHANNEL_COUNT = 9

    def __init__(self, resource_name: str, timeout_ms: int = 2000) -> None:
        self._rm = pyvisa.ResourceManager()
        self.inst = self._rm.open_resource(resource_name)
        self.inst.timeout = timeout_ms
        self.inst.write_termination = "\n"
        self.inst.read_termination = "\n"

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
        self._validate_channel(channel)
        self.inst.write(f"DIGital:ON {channel},{duration_ms}")

    def queue_off(self, channel: int, duration_ms: int = 0) -> None:
        self._validate_channel(channel)
        self.inst.write(f"DIGital:OFF {channel},{duration_ms}")

    def clear_queues(self) -> None:
        self.inst.write("DIGital:CLEar")

    def execute(self) -> None:
        self.inst.write("DIGital:EXECute")

    def execution_bitmap(self) -> int:
        return int(self.inst.query("DIGital:EXECute:STATe?").strip())

    def pin_state(self, channel: int) -> int:
        self._validate_channel(channel)
        return int(self.inst.query(f"DIGital:STATe? {channel}").strip())

    def get_queue(self, channel: int) -> List[Tuple[int, int]]:
        self._validate_channel(channel)
        raw = self.inst.query(f"DIGital:QUEue? {channel}").strip()
        if raw == "0" or raw == "":
            return []

        parts = [int(x) for x in raw.split(",")]
        if len(parts) % 2 != 0:
            raise ValueError(f"Unexpected queue response format: {raw!r}")

        return [(parts[i], parts[i + 1]) for i in range(0, len(parts), 2)]

    def wait_until_idle(self, poll_interval_s: float = 0.05, max_wait_s: float = 10.0) -> None:
        deadline = time.monotonic() + max_wait_s
        while self.execution_bitmap() != 0:
            if time.monotonic() > deadline:
                raise TimeoutError("Timed out waiting for Naboo execution_bitmap to return to 0.")
            time.sleep(poll_interval_s)

    def abort_channel(self, channel:int):
        self._validate_channel(channel)
        self.inst.write(f"DIGital:EXECute:ABORt {channel}")        

    def abort_all_channels(self):
        self.inst.write("DIGital:EXECute:ABORt")        
    
    def reset_channel(self, channel:int):
        self._validate_channel(channel)
        self.inst.write(f"DIGital:RESet {channel}")        
    
    @classmethod
    def _validate_channel(cls, channel: int) -> None:
        if not 1 <= channel <= cls.CHANNEL_COUNT:
            raise ValueError(f"Channel must be between 1 and {cls.CHANNEL_COUNT}, got {channel}")


def discover_naboo_resource() -> str:
    rm = pyvisa.ResourceManager()
    try:
        resources = rm.list_resources()
        if not resources:
            raise RuntimeError("No VISA resources found. Check USB connection and drivers.")
        print("Discovered VISA resources:", resources)
        for res in resources:
            if "USB" in res.upper():
                return res
        return resources[0]
    finally:
        rm.close()

