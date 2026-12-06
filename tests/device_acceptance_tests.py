#!/usr/bin/env python3
"""Hardware-in-the-loop test suite for the Naboo SCPI digital output controller.

Needs ``naboo_client.py`` (NabooClient) in the same folder.

GPIO is checked in two ways:

* Automatically: the host polls ``DIGital:STATe? <ch>`` and records when the
  reported pin level changes. That level comes from the firmware's
  gpio_bitmap, so it proves the worker drove the pin through each step, not
  what the pin voltage is.
* Manually (``--manual``): each channel is held high in turn and you confirm
  with an LED or multimeter on the physical pin.

Usage:
    python test_naboo.py                        auto-discover the device
    python test_naboo.py -r ASRL/dev/ttyACM0::INSTR
    python test_naboo.py -k repeat -k abort     tests whose name contains any keyword
    python test_naboo.py --list                 show test names and exit
    python test_naboo.py -x                     stop at the first failure
    python test_naboo.py --repeat 5             run the selection 5 times (flakiness)
    python test_naboo.py --tol 0.25             widen timing tolerance, in seconds
    python test_naboo.py --capacity 128         steps per queue, if QUEUE_LEN is not 256
    python test_naboo.py --log                  log all serial traffic at DEBUG level
    python test_naboo.py --manual               also run the physical pin walk
"""

import argparse
import contextlib
import logging
import sys
import time
import traceback

import pyvisa

from naboo import NabooClient, NabooError, Step, discover_naboo_resource

CH = NabooClient.CHANNEL_COUNT
ALL_MASK = (1 << CH) - 1
TOL = 0.15
TESTS = []


def test(fn):
    """Register a function as a test. Each test receives a connected NabooClient."""
    TESTS.append(fn)
    return fn


def check(cond, msg):
    """Raise AssertionError with ``msg`` if ``cond`` is falsy."""
    if not cond:
        raise AssertionError(msg)


def approx(actual, expected, what, tol=None):
    """Assert that a measured time is within ``tol`` seconds of ``expected``.

    Polling over a USB serial link limits timing resolution, so the default
    tolerance is the global ``TOL`` (adjustable with ``--tol``).
    """
    tol = TOL if tol is None else tol
    if abs(actual - expected) > tol:
        raise AssertionError(
            f"{what}: expected {expected:.3f}s +/- {tol}s, got {actual:.3f}s"
        )


def check_bitmap(n, expected, what=""):
    """Assert the execution bitmap equals ``expected``, with both shown in binary."""
    got = n.execution_bitmap()
    prefix = f"{what}: " if what else ""
    check(got == expected, f"{prefix}bitmap expected {expected:#b}, got {got:#b}")


def check_no_errors(n, what):
    """Assert the error queue is empty.

    Only the error code is compared, because the wording of the "No error"
    reply depends on how the firmware formats strings.
    """
    code, msg = n.system_error()
    check(code == 0, f"{what}: error queue not empty ({code}, {msg!r})")


def sample_pin(n, ch, duration_s, t0=None):
    """Poll a pin for ``duration_s`` seconds.

    Returns:
        ``[(seconds_since_t0, level), ...]``, one entry per observed change.
    """
    t0 = time.monotonic() if t0 is None else t0
    out, last = [], None
    while time.monotonic() - t0 < duration_s:
        s = n.pin_state(ch)
        if s != last:
            out.append((time.monotonic() - t0, s))
            last = s
    return out


def expect_no_reply(n, cmd):
    """Assert that a query is rejected by the firmware.

    A failing query produces no reply, so it must time out on the host.
    """
    old = n.inst.timeout
    n.inst.timeout = 300
    try:
        n.inst.query(cmd)
    except pyvisa.errors.VisaIOError:
        return
    finally:
        n.inst.timeout = old
    raise AssertionError(f"{cmd!r} should have failed but it replied")


def all_pins(n):
    """Return the reported level of every channel."""
    return n.pin_states()


def reset_device(n):
    """Return the device to a known idle state.

    Aborts all runs, clears queues, repeats and the error queue, and drives
    any pin left high by a finished run back to low.
    """
    n.abort_all_channels()
    time.sleep(0.2)
    n.wait_until_idle(max_wait_s=3)
    n.clear_queues()

    high = [c for c in range(1, CH + 1) if n.pin_state(c) == 1]
    for c in high:
        n.queue_off(c, 0)
        n.execute_channel(c)
    if high:
        n.wait_until_idle(max_wait_s=3)
        n.clear_queues()
    check(all_pins(n) == [0] * CH, f"could not force pins low: {all_pins(n)}")
    n.clear_status()


@test
def idn(n):
    parts = n.idn().split(",")
    check(len(parts) == 4, f"*IDN? should have 4 fields, got {parts}")
    check("Naboo" in parts[1], f"model field is {parts[1]!r}")


@test
def idle_state(n):
    check_bitmap(n, 0, "idle")
    check(all_pins(n) == [0] * CH, "all pins should be low when idle")
    check(n.operation_complete(), "*OPC? should report complete when idle")
    check_no_errors(n, "idle device")
    for c in range(1, CH + 1):
        check(n.get_queue(c) == [], f"queue {c} should be empty")
        check(n.get_repeat(c) == 1, f"repeat {c} should default to 1")


@test
def queue_readback(n):
    n.queue_on(1, 100)
    n.queue_off(1, 200)
    n.queue_on(1, 300)
    check(n.get_queue(1) == [(1, 100), (0, 200), (1, 300)], f"got {n.get_queue(1)}")
    check(n.get_queue(2) == [], "other channels must stay empty")


@test
def queue_default_duration(n):
    n.queue_on(2)
    n.queue_off(2)
    check(n.get_queue(2) == [(1, 0), (0, 0)], f"got {n.get_queue(2)}")


@test
def queue_isolation_all_channels(n):
    for c in range(1, CH + 1):
        for _ in range(c):
            n.queue_on(c, c * 10)
    for c in range(1, CH + 1):
        q = n.get_queue(c)
        check(q == [(1, c * 10)] * c, f"channel {c}: {q}")


@test
def queue_capacity_limit(n):
    """Fill a queue to ``NabooClient.QUEUE_CAPACITY`` and check the next step is refused."""
    cap = NabooClient.QUEUE_CAPACITY
    for _ in range(cap):
        n.queue_on(1, 1)
    held = len(n.get_queue(1))
    check(held == cap, f"queue should hold {cap} steps, holds {held}")
    n.queue_on(1, 99)
    q = n.get_queue(1)
    check(len(q) == cap and q[-1] == (1, 1), "the step beyond capacity must be rejected")
    check(n.get_queue(2) == [], "other channels must be unaffected")


@test
def packed_step_roundtrip(n):
    """State and duration share one 32-bit word in the firmware; neither may leak."""
    values = [
        (1, 0),
        (0, 0),
        (1, 1),
        (0, 1),
        (1, 0x40000000),
        (0, Step.MAX_MS),
        (1, Step.MAX_MS),
    ]
    for state, ms in values:
        n.inst.write(f"DIGital:{'ON' if state else 'OFF'} 1,{ms}")
    check(n.get_queue(1) == values, f"got {n.get_queue(1)}")


@test
def duration_above_limit_is_rejected(n):
    n.inst.write(f"DIGital:ON 1,{Step.MAX_MS + 1}")
    n.inst.write(f"DIGital:OFF 1,{2**32 - 1}")
    check(n.get_queue(1) == [], f"over-limit steps must not be queued, got {n.get_queue(1)}")


@test
def clear_queues(n):
    for c in range(1, CH + 1):
        n.queue_pulse(c, 100)
        n.add_repeat(c, 4)
    n.clear_queues()
    for c in range(1, CH + 1):
        check(n.get_queue(c) == [], f"queue {c} not cleared")
        check(n.get_repeat(c) == 1, f"repeat {c} not restored to 1")


@test
def reset_single_channel(n):
    n.queue_pulse(1, 100)
    n.queue_pulse(2, 100)
    n.add_repeat(1, 5)
    n.add_repeat(2, 5)
    n.reset_channel(1)
    check(n.get_queue(1) == [] and n.get_repeat(1) == 1, "channel 1 should be reset")
    check(len(n.get_queue(2)) == 2 and n.get_repeat(2) == 5, "channel 2 must be untouched")


@test
def short_and_lowercase_headers(n):
    n.inst.write("dig:on 1,50")
    n.inst.write("DIG:OFF 1,60")
    check(n.inst.query("dig:que? 1").strip() == "1,50,0,60", "short form queue readback")
    check(int(n.inst.query("DIG:EXEC:STAT?")) == 0, "short form EXEC:STAT?")
    n.inst.write("DIG:EXEC:ABOR")
    n.inst.write("DIG:CLE")


@test
def invalid_queries_get_no_reply(n):
    for cmd in (
        "DIGital:QUEue? 0",
        f"DIGital:QUEue? {CH + 1}",
        "DIGital:QUEue?",
        "DIGital:STATe? 0",
        f"DIGital:STATe? {CH + 1}",
        "DIGital:REPeat? 0",
        f"DIGital:REPeat? {CH + 1}",
        "DIGital:BOGUS?",
    ):
        expect_no_reply(n, cmd)


@test
def invalid_channel_writes_do_nothing(n):
    for cmd in (
        "DIGital:ON 0,100",
        f"DIGital:ON {CH + 1},100",
        "DIGital:OFF 0,100",
        f"DIGital:OFF {CH + 1},100",
        "DIGital:REPeat 0,5",
        f"DIGital:REPeat {CH + 1},5",
        "DIGital:RESet 0",
        f"DIGital:RESet {CH + 1}",
    ):
        n.inst.write(cmd)
    for c in range(1, CH + 1):
        check(n.get_queue(c) == [], f"queue {c} should still be empty")
        check(n.get_repeat(c) == 1, f"repeat {c} should still be 1")


@test
def invalid_execute_and_abort_channel(n):
    n.queue_pulse(1, 500)
    for cmd in ("DIGital:EXECute 0", f"DIGital:EXECute {CH + 1}", "DIGital:EXECute abc"):
        n.inst.write(cmd)
    time.sleep(0.1)
    check_bitmap(n, 0, "invalid EXECute must not start anything")
    check(n.pin_state(1) == 0, "pin must stay low")
    n.execute_channel(1)
    time.sleep(0.1)
    n.inst.write("DIGital:EXECute:ABORt 0")
    n.inst.write(f"DIGital:EXECute:ABORt {CH + 1}")
    time.sleep(0.1)
    check_bitmap(n, 1, "invalid ABORt must not stop channel 1")


@test
def error_queue_empty_after_valid_commands(n):
    n.queue_on(1, 10)
    n.queue_off(1, 10)
    n.clear_queues()
    check_no_errors(n, "valid commands must not queue errors")


@test
def invalid_command_queues_error(n):
    """Relies on the firmware pushing every rejected command into the error queue."""
    n.inst.write("DIGital:ON 0,100")
    errors = n.drain_errors()
    check(len(errors) >= 1, "invalid channel should queue an error")
    check_no_errors(n, "queue should be empty after draining")


@test
def clear_status_empties_error_queue(n):
    n.inst.write("DIGital:ON 0,100")
    n.clear_status()
    check_no_errors(n, "*CLS must empty the error queue")


@test
def error_queue_is_bounded(n):
    """The firmware keeps at most 8 errors and silently drops the rest."""
    for _ in range(20):
        n.inst.write("DIGital:ON 0,100")
    errors = n.drain_errors(max_errors=32)
    check(len(errors) == 8, f"expected exactly 8 stored errors, got {len(errors)}")


@test
def checked_block_passes_on_valid_commands(n):
    with n.checked():
        n.queue_on(1, 100)
        n.queue_off(1, 100)


@test
def checked_block_raises_on_invalid_command(n):
    try:
        with n.checked():
            n.inst.write("DIGital:ON 0,100")
    except NabooError as e:
        check(len(e.errors) >= 1, "exception should carry the errors")
        return
    raise AssertionError("checked() should have raised NabooError")


@test
def operation_complete_follows_execution(n):
    check(n.operation_complete(), "idle device should report complete")
    n.queue_pulse(1, 500)
    n.execute()
    time.sleep(0.1)
    check(not n.operation_complete(), "*OPC? should report busy during a run")
    n.wait_until_idle()
    check(n.operation_complete(), "*OPC? should report complete after the run")


@test
def reset_command_aborts_and_clears(n):
    n.queue_pulse(1, 5000)
    n.queue_pulse(2, 5000)
    n.add_repeat(1, 4)
    n.execute()
    time.sleep(0.2)
    check_bitmap(n, 0b11, "before *RST")
    n.reset()
    time.sleep(0.15)
    check_bitmap(n, 0, "after *RST")
    check(all_pins(n) == [0] * CH, f"pins after *RST: {all_pins(n)}")
    check(n.get_queue(1) == [] and n.get_queue(2) == [], "*RST must clear queues")
    check(n.get_repeat(1) == 1, "*RST must restore repeat to 1")


@test
def upload_sequence_replaces_queue(n):
    n.queue_on(1, 999)
    steps = [Step(True, 100), Step(False, 200), Step(True, 300)]
    n.upload_sequence(1, steps, repeat=3)
    check(n.get_steps(1) == steps, f"got {n.get_steps(1)}")
    check(n.get_repeat(1) == 3, "repeat should be applied")


@test
def upload_sequence_can_append(n):
    n.queue_on(1, 50)
    n.upload_sequence(1, [Step(False, 60)], replace=False)
    check(n.get_queue(1) == [(1, 50), (0, 60)], f"got {n.get_queue(1)}")


@test
def upload_sequence_too_long_sends_nothing(n):
    steps = [Step(True, 1)] * (NabooClient.QUEUE_CAPACITY + 1)
    try:
        n.upload_sequence(1, steps)
    except ValueError:
        check(n.get_queue(1) == [], "nothing may be queued when the sequence cannot fit")
        return
    raise AssertionError("an oversized sequence should raise ValueError")


@test
def client_rejects_invalid_arguments(n):
    for call in (
        lambda: n.queue_on(0, 10),
        lambda: n.queue_off(CH + 1, 10),
        lambda: n.queue_on(1, Step.MAX_MS + 1),
        lambda: n.queue_on(1, -1),
        lambda: n.add_repeat(1, -1),
        lambda: n.queue_pulse(1, 10, 10, count=0),
    ):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("client should have raised ValueError")
    check(n.get_queue(1) == [], "rejected calls must not reach the device")


@test
def gpio_waveform_matches_queue(n):
    """Expected: high 0-0.3 s, low 0.3-0.6 s, high 0.6-0.9 s, low after."""
    n.queue_on(1, 300)
    n.queue_off(1, 300)
    n.queue_on(1, 300)
    n.queue_off(1, 0)
    t0 = time.monotonic()
    n.execute()
    edges = sample_pin(n, 1, 1.3, t0)

    if edges and edges[0][1] == 0:
        edges = edges[1:]

    levels = [s for _, s in edges]
    check(levels == [1, 0, 1, 0], f"levels seen: {levels}")
    approx(edges[1][0], 0.3, "first falling edge")
    approx(edges[2][0], 0.6, "second rising edge")
    approx(edges[3][0], 0.9, "final falling edge")


@test
def execute_sets_and_clears_bitmap(n):
    n.queue_pulse(1, 500)
    n.execute()
    time.sleep(0.1)
    check_bitmap(n, 1)
    check(n.pin_state(1) == 1, "pin should be high during the step")
    n.wait_until_idle()
    check(n.pin_state(1) == 0, "pin should be low after the run")


@test
def execute_with_empty_queues_is_noop(n):
    n.execute()
    time.sleep(0.1)
    check_bitmap(n, 0, "nothing queued, nothing should run")


@test
def queue_survives_execute_and_replays(n):
    n.queue_pulse(1, 200)
    n.execute()
    n.wait_until_idle()
    check(n.get_queue(1) == [(1, 200), (0, 0)], "queue must be kept after a run")
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.05)
    check(n.pin_state(1) == 1, "second run should drive the pin again")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 0.2, "replay duration", tol=0.25)


@test
def execute_single_channel_only(n):
    n.queue_pulse(1, 600)
    n.queue_pulse(2, 600)
    n.execute_channel(1)
    time.sleep(0.1)
    check_bitmap(n, 0b01)
    check(n.pin_state(1) == 1 and n.pin_state(2) == 0, "only channel 1 may be high")
    n.wait_until_idle()
    n.execute()
    time.sleep(0.1)
    check_bitmap(n, 0b11, "bare EXECute should start both channels")
    n.wait_until_idle()


@test
def running_channels_helper(n):
    n.queue_pulse(1, 600)
    n.queue_pulse(3, 600)
    n.execute()
    time.sleep(0.1)
    check(n.running_channels() == [1, 3], f"got {n.running_channels()}")
    check(n.is_running(1) and n.is_running(3) and not n.is_running(2), "is_running mismatch")
    n.wait_until_idle()
    check(n.running_channels() == [], "nothing should be running afterwards")


@test
def execute_channels_starts_selected_only(n):
    for c in (1, 2, 3):
        n.queue_pulse(c, 600)
    n.execute_channels([1, 3])
    time.sleep(0.1)
    check_bitmap(n, 0b101)
    n.wait_until_idle()


@test
def start_second_channel_while_first_runs(n):
    n.queue_pulse(1, 1500)
    n.queue_pulse(2, 500)
    n.execute_channel(1)
    time.sleep(0.2)
    n.execute_channel(2)
    time.sleep(0.1)
    check_bitmap(n, 0b11, "both should be running")
    time.sleep(0.6)
    check_bitmap(n, 0b01, "only channel 1 should remain")
    check(n.pin_state(1) == 1 and n.pin_state(2) == 0, "pin levels after ch2 finished")
    n.wait_until_idle()


@test
def busy_channel_rejects_second_execute(n):
    n.queue_pulse(1, 1000)
    t0 = time.monotonic()
    n.execute_channel(1)
    time.sleep(0.2)
    n.execute_channel(1)
    time.sleep(0.1)
    check(n.execution_bitmap() == 1 and n.pin_state(1) == 1, "first run must continue")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 1.0, "total time (a restart would give ~1.3s)", tol=0.25)


@test
def all_channels_in_parallel(n):
    for c in range(1, CH + 1):
        n.queue_pulse(c, 800)
    n.execute()
    time.sleep(0.05)
    check_bitmap(n, ALL_MASK)
    check(all_pins(n) == [1] * CH, f"pins {all_pins(n)}")
    n.wait_until_idle()
    check(all_pins(n) == [0] * CH, f"pins after run {all_pins(n)}")


@test
def different_durations_finish_independently(n):
    n.queue_pulse(1, 300)
    n.queue_pulse(2, 900)
    n.execute()
    time.sleep(0.5)
    check_bitmap(n, 0b10, "only channel 2 should remain")
    check(n.pin_state(1) == 0 and n.pin_state(2) == 1, "pin states mid-run")
    n.wait_until_idle()


@test
def full_queue_executes_completely(n):
    cap = NabooClient.QUEUE_CAPACITY
    n.queue_pulse(1, 2, 2, count=cap // 2)
    held = len(n.get_queue(1))
    check(held == cap, f"queue should hold {cap} steps, holds {held}; errors: {n.drain_errors()}")
    t0 = time.monotonic()
    n.execute()
    n.wait_until_idle(max_wait_s=5)
    approx(time.monotonic() - t0, cap * 0.002, "full queue duration", tol=0.4)
    check(n.pin_state(1) == 0, "last step is off, pin should be low")


@test
def run_and_wait_matches_total_time(n):
    steps = [Step(True, 200), Step(False, 200)]
    t0 = time.monotonic()
    n.run_and_wait(1, steps, repeat=2)
    approx(time.monotonic() - t0, 0.8, "run_and_wait duration", tol=0.4)
    check_bitmap(n, 0)


@test
def run_and_wait_rejects_infinite_repeat(n):
    try:
        n.run_and_wait(1, [Step(True, 10)], repeat=0)
    except ValueError:
        return
    raise AssertionError("repeat=0 should be rejected by run_and_wait")


@test
def natural_end_keeps_last_level(n):
    n.queue_off(1, 100)
    n.queue_on(1, 200)
    n.execute()
    n.wait_until_idle()
    check(n.pin_state(1) == 1, "pin should keep the last step's level")
    check_bitmap(n, 0, "bitmap must clear even though the pin stays high")


@test
def repeat_set_and_get(n):
    check(n.get_repeat(1) == 1, "default repeat is 1")
    n.add_repeat(1, 5)
    n.add_repeat(2, 0)
    n.add_repeat(3, 100)
    values = (n.get_repeat(1), n.get_repeat(2), n.get_repeat(3))
    check(values == (5, 0, 100), f"per-channel repeat values: {values}")
    check(n.get_repeat(4) == 1, "untouched channel keeps default")


@test
def repeat_default_runs_once(n):
    n.queue_pulse(1, 100, 100)
    t0 = time.monotonic()
    n.execute()
    edges = sample_pin(n, 1, 0.7, t0)
    check([s for _, s in edges].count(1) == 1, f"expected 1 pulse, edges {edges}")


@test
def repeat_count_matches_pulses(n):
    n.queue_pulse(1, 100, 100)
    n.add_repeat(1, 4)
    t0 = time.monotonic()
    n.execute()
    edges = sample_pin(n, 1, 1.2, t0)
    highs = [s for _, s in edges].count(1)
    check(highs == 4, f"expected 4 pulses, saw {highs}: {edges}")
    n.wait_until_idle()


@test
def repeat_total_duration(n):
    """Five cycles of 0.3 s each should take about 1.5 s."""
    n.queue_pulse(1, 150, 150)
    n.add_repeat(1, 5)
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.2)
    check_bitmap(n, 1, "should still be running after 0.2s")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 1.5, "total repeat time", tol=0.3)


@test
def repeat_infinite_until_abort(n):
    n.queue_pulse(1, 100, 100)
    n.add_repeat(1, 0)
    n.execute()
    time.sleep(1.5)
    check_bitmap(n, 1, "infinite repeat should still be running")
    n.abort_channel(1)
    time.sleep(0.15)
    check(n.execution_bitmap() == 0 and n.pin_state(1) == 0, "abort should stop it and drive low")


@test
def repeat_applies_per_channel(n):
    n.queue_pulse(1, 100, 100)
    n.queue_pulse(2, 100, 100)
    n.add_repeat(1, 2)
    n.add_repeat(2, 6)
    n.execute()
    time.sleep(0.7)
    check_bitmap(n, 0b10, "channel 1 should be done")
    n.wait_until_idle()


@test
def abort_single_channel(n):
    n.queue_pulse(1, 5000)
    n.queue_pulse(2, 5000)
    n.execute()
    time.sleep(0.2)
    n.abort_channel(1)
    time.sleep(0.15)
    check_bitmap(n, 0b10, "only channel 2 should remain")
    check(n.pin_state(1) == 0 and n.pin_state(2) == 1, "ch1 low, ch2 still high")
    n.abort_all_channels()


@test
def abort_all_channels(n):
    for c in range(1, CH + 1):
        n.queue_pulse(c, 5000)
    n.execute()
    time.sleep(0.2)
    check_bitmap(n, ALL_MASK, "all channels should be running")
    t0 = time.monotonic()
    n.abort_all_channels()
    time.sleep(0.15)
    check_bitmap(n, 0)
    check(all_pins(n) == [0] * CH, f"pins {all_pins(n)}")
    check(time.monotonic() - t0 < 1.0, "abort must interrupt the 5s steps, not wait for them")


@test
def abort_keeps_queue_and_repeat(n):
    n.queue_pulse(1, 3000)
    n.add_repeat(1, 3)
    n.execute()
    time.sleep(0.2)
    n.abort_channel(1)
    time.sleep(0.15)
    check(n.get_queue(1) == [(1, 3000), (0, 0)], "queue must survive an abort")
    check(n.get_repeat(1) == 3, "repeat must survive an abort")


@test
def abort_drives_pin_low_after_on_step(n):
    n.queue_on(1, 5000)
    n.execute()
    time.sleep(0.2)
    check(n.pin_state(1) == 1, "pin should be high mid-run")
    n.abort_channel(1)
    time.sleep(0.2)
    check(n.pin_state(1) == 0, "abort must drive the pin low")
    check_bitmap(n, 0)


@test
def abort_on_idle_channel_has_no_side_effects(n):
    """A stale abort left behind by an idle abort would kill the next run."""
    n.queue_on(1, 100)
    n.execute_channel(1)
    n.wait_until_idle()
    check(n.pin_state(1) == 1, "precondition: pin should be high")

    n.abort_channel(1)
    n.abort_all_channels()
    time.sleep(0.15)
    check(n.pin_state(1) == 1, "abort on an idle channel must not touch the pin")
    check_bitmap(n, 0)

    n.clear_queues()
    n.queue_pulse(1, 300)
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.1)
    check(n.pin_state(1) == 1, "stale abort killed the next run")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 0.3, "run duration after idle abort", tol=0.25)


@test
def rerun_after_abort(n):
    n.queue_pulse(1, 400)
    n.execute()
    time.sleep(0.1)
    n.abort_channel(1)
    time.sleep(0.15)
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.1)
    check(n.pin_state(1) == 1, "pin should go high on the new run")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 0.4, "full run after abort", tol=0.25)


@test
def reset_during_run_does_not_stop_it(n):
    n.queue_pulse(1, 800)
    n.execute()
    time.sleep(0.1)
    n.reset_channel(1)
    check(n.get_queue(1) == [], "queue should be cleared")
    check(n.execution_bitmap() == 1 and n.pin_state(1) == 1, "run must continue")
    n.wait_until_idle()


@test
def clear_during_run_does_not_stop_it(n):
    n.queue_pulse(1, 800)
    n.execute()
    time.sleep(0.1)
    n.clear_queues()
    check(n.execution_bitmap() == 1 and n.pin_state(1) == 1, "run must continue")
    n.wait_until_idle()


@test
def changing_repeat_during_run_has_no_effect(n):
    n.queue_pulse(1, 150, 150)
    n.add_repeat(1, 2)
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.1)
    n.add_repeat(1, 50)
    n.wait_until_idle()
    approx(time.monotonic() - t0, 0.6, "run length", tol=0.3)


@test
def editing_queue_during_run_does_not_change_the_run(n):
    """The worker runs a private copy of the queue taken when the run starts."""
    n.queue_pulse(1, 200, 200)
    n.add_repeat(1, 2)
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.1)
    n.reset_channel(1)
    n.queue_on(1, 5000)
    n.wait_until_idle()
    approx(time.monotonic() - t0, 0.8, "run must follow the original queue", tol=0.3)
    q = n.get_queue(1)
    check(q == [(1, 5000)], f"the edited queue must be kept for the next run, got {q}; errors: {n.drain_errors()}")


def manual_pin_walk(n):
    """Hold each channel high for 3 s and ask the operator to confirm it.

    Returns:
        List of channels the operator did not confirm.
    """
    print("\nManual pin walk: each channel goes high for 3 s. Watch the pin with an LED or multimeter.")
    failures = []
    for c in range(1, CH + 1):
        reset_device(n)
        n.queue_pulse(c, 3000)
        n.execute()
        ans = input(f"  Channel {c} (GP{c + 1}) is high now. Do you see it? [Y/n] ").strip().lower()
        n.abort_channel(c)
        if ans.startswith("n"):
            failures.append(c)
    reset_device(n)
    return failures


def run_tests(n, selected, fail_fast):
    """Run the selected tests with a clean device before and after each one.

    Returns:
        List of ``(name, passed, message, seconds)`` tuples.
    """
    results = []
    for fn in selected:
        started = time.monotonic()
        error = ""
        try:
            reset_device(n)
            fn(n)
        except Exception as e:  # noqa: BLE001
            error = f"{type(e).__name__}: {e}"
            if not isinstance(e, AssertionError):
                traceback.print_exc()
        finally:
            try:
                reset_device(n)
            except Exception as e:  # noqa: BLE001
                print(f"  WARN  device reset after {fn.__name__} failed: {e}")
        elapsed = time.monotonic() - started
        status = "FAIL" if error else "PASS"
        suffix = f": {error}" if error else ""
        print(f"  {status}  {fn.__name__} ({elapsed:.2f}s){suffix}")
        results.append((fn.__name__, not error, error, elapsed))
        if error and fail_fast:
            break
    return results


def parse_args():
    ap = argparse.ArgumentParser(description="Naboo hardware-in-the-loop tests")
    ap.add_argument("-r", "--resource", help="VISA resource name (default: auto-discover)")
    ap.add_argument(
        "-k", "--keyword", action="append",
        help="only run tests whose name contains this (repeatable)",
    )
    ap.add_argument("--list", action="store_true", help="list test names and exit")
    ap.add_argument("-x", "--fail-fast", action="store_true", help="stop at the first failure")
    ap.add_argument("--repeat", type=int, default=1, help="run the selection N times")
    ap.add_argument("--tol", type=float, default=TOL, help="timing tolerance in seconds")
    ap.add_argument(
        "--capacity", type=int, default=NabooClient.QUEUE_CAPACITY,
        help="steps per channel queue (QUEUE_LEN in the firmware)",
    )
    ap.add_argument("--log", action="store_true", help="log serial traffic at DEBUG level")
    ap.add_argument("--manual", action="store_true", help="also run the physical pin walk")
    ap.add_argument("--timeout", type=int, default=2000, help="VISA timeout in ms")
    return ap.parse_args()


def main():
    global TOL
    args = parse_args()
    TOL = args.tol
    NabooClient.QUEUE_CAPACITY = args.capacity
    if args.log:
        logging.basicConfig(level=logging.DEBUG)

    selected = [
        t for t in TESTS
        if not args.keyword or any(k in t.__name__ for k in args.keyword)
    ]
    if args.list:
        for t in selected:
            print(t.__name__)
        return 0
    if not selected:
        print("No tests match the given keywords.")
        return 2

    resource = args.resource or discover_naboo_resource()
    results = []
    manual_failed = []

    with NabooClient(resource, timeout_ms=args.timeout) as n:
        print(f"Connected to {n.idn()} on {resource}\n")
        try:
            for run in range(args.repeat):
                if args.repeat > 1:
                    print(f"--- run {run + 1}/{args.repeat} ---")
                results += run_tests(n, selected, args.fail_fast)
                if args.fail_fast and any(not r[1] for r in results):
                    break
            if args.manual:
                manual_failed = manual_pin_walk(n)
        except KeyboardInterrupt:
            print("\nInterrupted.")
        finally:
            with contextlib.suppress(Exception):
                n.safe_state()

    failed = [r for r in results if not r[1]]
    total_time = sum(r[3] for r in results)
    print(f"\n{len(results) - len(failed)}/{len(results)} automatic tests passed in {total_time:.1f}s")
    if failed:
        print("Failures:")
        for name, _, msg, _ in failed:
            print(f"  {name}: {msg}")
    if args.manual:
        print(
            "Manual pin walk: "
            + ("all channels confirmed" if not manual_failed else f"channels not confirmed: {manual_failed}")
        )
    return 1 if failed or manual_failed else 0


if __name__ == "__main__":
    sys.exit(main())
