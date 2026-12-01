#!/usr/bin/env python3
"""
Hardware-in-the-loop test suite for the Naboo SCPI digital output controller.

Needs naboo_client.py (your NabooClient) in the same folder.

GPIO is checked in two ways:
  * Automatically: the host polls DIGital:STATe? <ch> and records when the
    reported pin level changes. That level comes from the firmware's
    gpio_bitmap, so it proves the worker really drove the pin through each
    step, not what the pin voltage is.
  * Manually (--manual): the script holds each channel high, one by one, and
    asks you to confirm with an LED / multimeter on the physical pin.

Usage:
    python test_naboo.py                       # auto-discover the device
    python test_naboo.py -r ASRL/dev/ttyACM0::INSTR
    python test_naboo.py -k repeat             # only tests with "repeat" in the name
    python test_naboo.py --manual              # also run the physical pin walk
"""
import argparse
import sys
import time
import traceback

import pyvisa

from naboo import NabooClient, discover_naboo_resource

CH = NabooClient.CHANNEL_COUNT
ALL_MASK = (1 << CH) - 1
TOL = 0.15  # seconds; polling over USB serial limits timing resolution
TESTS = []


# --------------------------------------------------------------------------- #
# helpers
# --------------------------------------------------------------------------- #
def test(fn):
    TESTS.append(fn)
    return fn


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)


def approx(actual, expected, what, tol=TOL):
    if abs(actual - expected) > tol:
        raise AssertionError(f"{what}: expected {expected:.3f}s +/- {tol}s, got {actual:.3f}s")


def sample_pin(n, ch, duration_s, t0=None):
    """Poll a pin for duration_s. Returns [(t_since_t0, level), ...] on each change."""
    t0 = time.monotonic() if t0 is None else t0
    out, last = [], None
    while time.monotonic() - t0 < duration_s:
        s = n.pin_state(ch)
        if s != last:
            out.append((time.monotonic() - t0, s))
            last = s
    return out


def expect_no_reply(n, cmd):
    """A query that fails in the firmware sends nothing back, so it must time out."""
    old = n.inst.timeout
    n.inst.timeout = 300
    try:
        n.inst.query(cmd)
    except pyvisa.errors.VisaIOError:
        return
    finally:
        n.inst.timeout = old
    raise AssertionError(f"{cmd!r} should have failed but it replied")


def queue_pulse(n, ch, high_ms, low_ms=0):
    n.queue_on(ch, high_ms)
    n.queue_off(ch, low_ms)


def all_pins(n):
    return [n.pin_state(c) for c in range(1, CH + 1)]


def reset_device(n):
    n.abort_all_channels()
    time.sleep(0.2)
    n.wait_until_idle(max_wait_s=3)
    n.clear_queues()
    for c in range(1, CH + 1):
        n.add_repeat(c, 1)

    high = [c for c in range(1, CH + 1) if n.pin_state(c) == 1]
    for c in high:
        n.queue_off(c, 0)
        n.execute_channel(c)
    if high:
        n.wait_until_idle(max_wait_s=3)
        n.clear_queues()
    check(all_pins(n) == [0] * CH, f"could not force pins low: {all_pins(n)}")

# --------------------------------------------------------------------------- #
# basics, queue handling
# --------------------------------------------------------------------------- #
@test
def idn(n):
    parts = n.idn().split(",")
    check(len(parts) == 4, f"*IDN? should have 4 fields, got {parts}")
    check("Naboo" in parts[1], f"model field is {parts[1]!r}")


@test
def idle_state(n):
    check(n.execution_bitmap() == 0, "bitmap should be 0 when idle")
    check(all_pins(n) == [0] * CH, "all pins should be low when idle")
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
def queue_capacity(n):
    for _ in range(256):
        n.queue_on(1, 1)
    check(len(n.get_queue(1)) == 256, "queue should hold 256 steps")
    n.queue_on(1, 99)  # 257th: firmware answers OutOfMemory, silently here
    q = n.get_queue(1)
    check(len(q) == 256 and q[-1] == (1, 1), "257th step must be rejected")


@test
def clear_queues(n):
    for c in range(1, CH + 1):
        queue_pulse(n, c, 100)
        n.add_repeat(c, 4)
    n.clear_queues()
    for c in range(1, CH + 1):
        check(n.get_queue(c) == [], f"queue {c} not cleared")
        check(n.get_repeat(c) == 1, f"repeat {c} not restored to 1")


@test
def reset_single_channel(n):
    queue_pulse(n, 1, 100)
    queue_pulse(n, 2, 100)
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


# --------------------------------------------------------------------------- #
# invalid input (firmware returns nothing; state must not change)
# --------------------------------------------------------------------------- #
@test
def invalid_queries_get_no_reply(n):
    for cmd in ("DIGital:QUEue? 0", f"DIGital:QUEue? {CH + 1}", "DIGital:QUEue?",
                "DIGital:STATe? 0", f"DIGital:STATe? {CH + 1}",
                "DIGital:REPeat? 0", f"DIGital:REPeat? {CH + 1}",
                "DIGital:BOGUS?"):
        expect_no_reply(n, cmd)


@test
def invalid_channel_writes_do_nothing(n):
    for cmd in ("DIGital:ON 0,100", f"DIGital:ON {CH + 1},100",
                "DIGital:OFF 0,100", f"DIGital:OFF {CH + 1},100",
                "DIGital:REPeat 0,5", f"DIGital:REPeat {CH + 1},5",
                "DIGital:RESet 0", f"DIGital:RESet {CH + 1}"):
        n.inst.write(cmd)
    for c in range(1, CH + 1):
        check(n.get_queue(c) == [], f"queue {c} should still be empty")
        check(n.get_repeat(c) == 1, f"repeat {c} should still be 1")


@test
def invalid_execute_and_abort_channel(n):
    queue_pulse(n, 1, 500)
    for cmd in ("DIGital:EXECute 0", f"DIGital:EXECute {CH + 1}", "DIGital:EXECute abc"):
        n.inst.write(cmd)
    time.sleep(0.1)
    check(n.execution_bitmap() == 0, "invalid EXECute must not start anything")
    check(n.pin_state(1) == 0, "pin must stay low")
    n.execute_channel(1)
    time.sleep(0.1)
    n.inst.write("DIGital:EXECute:ABORt 0")
    n.inst.write(f"DIGital:EXECute:ABORt {CH + 1}")
    time.sleep(0.1)
    check(n.execution_bitmap() == 1, "invalid ABORt must not stop channel 1")


# --------------------------------------------------------------------------- #
# execution + GPIO waveform
# --------------------------------------------------------------------------- #
@test
def gpio_waveform_matches_queue(n):
    # expected: high 0-0.3s, low 0.3-0.6s, high 0.6-0.9s, low after
    n.queue_on(1, 300)
    n.queue_off(1, 300)
    n.queue_on(1, 300)
    n.queue_off(1, 0)
    t0 = time.monotonic()
    n.execute()
    edges = sample_pin(n, 1, 1.3, t0)

    # The first poll can land before the worker has started; drop that initial low.
    if edges and edges[0][1] == 0:
        edges = edges[1:]

    levels = [s for _, s in edges]
    check(levels == [1, 0, 1, 0], f"levels seen: {levels}")
    approx(edges[1][0], 0.3, "first falling edge")
    approx(edges[2][0], 0.6, "second rising edge")
    approx(edges[3][0], 0.9, "final falling edge")


@test
def execute_sets_and_clears_bitmap(n):
    queue_pulse(n, 1, 500)
    n.execute()
    time.sleep(0.1)
    check(n.execution_bitmap() == 1, f"bitmap should be 1, got {n.execution_bitmap()}")
    check(n.pin_state(1) == 1, "pin should be high during the step")
    n.wait_until_idle()
    check(n.pin_state(1) == 0, "pin should be low after the run")


@test
def execute_with_empty_queues_is_noop(n):
    n.execute()
    time.sleep(0.1)
    check(n.execution_bitmap() == 0, "nothing queued, nothing should run")


@test
def queue_survives_execute_and_replays(n):
    queue_pulse(n, 1, 200)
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
    queue_pulse(n, 1, 600)
    queue_pulse(n, 2, 600)
    n.execute_channel(1)
    time.sleep(0.1)
    check(n.execution_bitmap() == 0b01, f"bitmap {n.execution_bitmap():#b}")
    check(n.pin_state(1) == 1 and n.pin_state(2) == 0, "only channel 1 may be high")
    n.wait_until_idle()
    n.execute()  # no parameter: everything queued
    time.sleep(0.1)
    check(n.execution_bitmap() == 0b11, "bare EXECute should start both channels")
    n.wait_until_idle()


@test
def start_second_channel_while_first_runs(n):
    queue_pulse(n, 1, 1500)
    queue_pulse(n, 2, 500)
    n.execute_channel(1)
    time.sleep(0.2)
    n.execute_channel(2)
    time.sleep(0.1)
    check(n.execution_bitmap() == 0b11, f"expected both running, got {n.execution_bitmap():#b}")
    time.sleep(0.6)  # channel 2 done, channel 1 still going
    check(n.execution_bitmap() == 0b01, f"expected only channel 1, got {n.execution_bitmap():#b}")
    check(n.pin_state(1) == 1 and n.pin_state(2) == 0, "pin levels after ch2 finished")
    n.wait_until_idle()


@test
def busy_channel_rejects_second_execute(n):
    queue_pulse(n, 1, 1000)
    t0 = time.monotonic()
    n.execute_channel(1)
    time.sleep(0.2)
    n.execute_channel(1)  # TriggerError in firmware, silently here
    time.sleep(0.1)
    check(n.execution_bitmap() == 1 and n.pin_state(1) == 1, "first run must continue")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 1.0, "total time (a restart would give ~1.3s)", tol=0.25)


@test
def all_channels_in_parallel(n):
    for c in range(1, CH + 1):
        queue_pulse(n, c, 800)
    n.execute()
    time.sleep(0.05)
    check(n.execution_bitmap() == ALL_MASK, f"bitmap {n.execution_bitmap():#b}")
    check(all_pins(n) == [1] * CH, f"pins {all_pins(n)}")
    n.wait_until_idle()
    check(all_pins(n) == [0] * CH, f"pins after run {all_pins(n)}")


@test
def different_durations_finish_independently(n):
    queue_pulse(n, 1, 300)
    queue_pulse(n, 2, 900)
    n.execute()
    time.sleep(0.5)
    check(n.execution_bitmap() == 0b10, f"only channel 2 should remain, got {n.execution_bitmap():#b}")
    check(n.pin_state(1) == 0 and n.pin_state(2) == 1, "pin states mid-run")
    n.wait_until_idle()


# --------------------------------------------------------------------------- #
# repeat
# --------------------------------------------------------------------------- #
@test
def repeat_set_and_get(n):
    check(n.get_repeat(1) == 1, "default repeat is 1")
    n.add_repeat(1, 5)
    n.add_repeat(2, 0)
    n.add_repeat(3, 100)
    check((n.get_repeat(1), n.get_repeat(2), n.get_repeat(3)) == (5, 0, 100), "per-channel repeat values")
    check(n.get_repeat(4) == 1, "untouched channel keeps default")


@test
def repeat_default_runs_once(n):
    queue_pulse(n, 1, 100, 100)
    t0 = time.monotonic()
    n.execute()
    edges = sample_pin(n, 1, 0.7, t0)
    check([s for _, s in edges].count(1) == 1, f"expected 1 pulse, edges {edges}")


@test
def repeat_count_matches_pulses(n):
    queue_pulse(n, 1, 100, 100)
    n.add_repeat(1, 4)
    t0 = time.monotonic()
    n.execute()
    edges = sample_pin(n, 1, 1.2, t0)
    highs = [s for _, s in edges].count(1)
    check(highs == 4, f"expected 4 pulses, saw {highs}: {edges}")
    n.wait_until_idle()


@test
def repeat_total_duration(n):
    queue_pulse(n, 1, 150, 150)  # 0.3s per cycle
    n.add_repeat(1, 5)           # 1.5s total
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.2)
    check(n.execution_bitmap() == 1, "should still be running after 0.2s")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 1.5, "total repeat time", tol=0.3)


@test
def repeat_infinite_until_abort(n):
    queue_pulse(n, 1, 100, 100)
    n.add_repeat(1, 0)
    n.execute()
    time.sleep(1.5)
    check(n.execution_bitmap() == 1, "infinite repeat should still be running")
    n.abort_channel(1)
    time.sleep(0.15)
    check(n.execution_bitmap() == 0 and n.pin_state(1) == 0, "abort should stop it and drive low")


@test
def repeat_applies_per_channel(n):
    queue_pulse(n, 1, 100, 100)
    queue_pulse(n, 2, 100, 100)
    n.add_repeat(1, 2)   # 0.4s
    n.add_repeat(2, 6)   # 1.2s
    n.execute()
    time.sleep(0.7)
    check(n.execution_bitmap() == 0b10, f"channel 1 should be done, got {n.execution_bitmap():#b}")
    n.wait_until_idle()


# --------------------------------------------------------------------------- #
# abort / reset / clear during runs
# --------------------------------------------------------------------------- #
@test
def abort_single_channel(n):
    queue_pulse(n, 1, 5000)
    queue_pulse(n, 2, 5000)
    n.execute()
    time.sleep(0.2)
    n.abort_channel(1)
    time.sleep(0.15)
    check(n.execution_bitmap() == 0b10, f"only channel 2 should remain, got {n.execution_bitmap():#b}")
    check(n.pin_state(1) == 0 and n.pin_state(2) == 1, "ch1 low, ch2 still high")
    n.abort_all_channels()


@test
def abort_all_channels(n):
    for c in range(1, CH + 1):
        queue_pulse(n, c, 5000)
    n.execute()
    time.sleep(0.2)
    check(n.execution_bitmap() == ALL_MASK, "all channels should be running")
    t0 = time.monotonic()
    n.abort_all_channels()
    time.sleep(0.15)
    check(n.execution_bitmap() == 0, "bitmap should be 0")
    check(all_pins(n) == [0] * CH, f"pins {all_pins(n)}")
    check(time.monotonic() - t0 < 1.0, "abort must interrupt the 5s steps, not wait for them")


@test
def abort_keeps_queue_and_repeat(n):
    queue_pulse(n, 1, 3000)
    n.add_repeat(1, 3)
    n.execute()
    time.sleep(0.2)
    n.abort_channel(1)
    time.sleep(0.15)
    check(n.get_queue(1) == [(1, 3000), (0, 0)], "queue must survive an abort")
    check(n.get_repeat(1) == 3, "repeat must survive an abort")


@test
def abort_on_idle_channel_has_no_side_effects(n):
    # leave channel 1 high after a natural end
    n.queue_on(1, 100)
    n.execute_channel(1)
    n.wait_until_idle()
    check(n.pin_state(1) == 1, "precondition: pin should be high")

    n.abort_channel(1)
    n.abort_all_channels()
    time.sleep(0.15)
    check(n.pin_state(1) == 1, "abort on an idle channel must not touch the pin")
    check(n.execution_bitmap() == 0, "bitmap should stay 0")

    # a stale abort would kill this run immediately
    n.clear_queues()
    queue_pulse(n, 1, 300)
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.1)
    check(n.pin_state(1) == 1, "stale abort killed the next run")
    n.wait_until_idle()
    approx(time.monotonic() - t0, 0.3, "run duration after idle abort", tol=0.25)


@test
def rerun_after_abort(n):
    queue_pulse(n, 1, 400)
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
    queue_pulse(n, 1, 800)
    n.execute()
    time.sleep(0.1)
    n.reset_channel(1)
    check(n.get_queue(1) == [], "queue should be cleared")
    check(n.execution_bitmap() == 1 and n.pin_state(1) == 1, "run must continue")
    n.wait_until_idle()


@test
def clear_during_run_does_not_stop_it(n):
    queue_pulse(n, 1, 800)
    n.execute()
    time.sleep(0.1)
    n.clear_queues()
    check(n.execution_bitmap() == 1 and n.pin_state(1) == 1, "run must continue")
    n.wait_until_idle()


@test
def changing_repeat_during_run_has_no_effect(n):
    queue_pulse(n, 1, 150, 150)
    n.add_repeat(1, 2)  # 0.6s
    t0 = time.monotonic()
    n.execute()
    time.sleep(0.1)
    n.add_repeat(1, 50)
    n.wait_until_idle()
    approx(time.monotonic() - t0, 0.6, "run length", tol=0.3)


# --------------------------------------------------------------------------- #
# manual physical check
# --------------------------------------------------------------------------- #
def manual_pin_walk(n):
    print("\nManual pin walk: each channel goes high for 3 s. Watch the pin with an LED or multimeter.")
    failures = []
    for c in range(1, CH + 1):
        reset_device(n)
        queue_pulse(n, c, 3000)
        n.execute()
        ans = input(f"  Channel {c} (GP{c + 1}) is high now. Do you see it? [Y/n] ").strip().lower()
        n.abort_channel(c)
        if ans.startswith("n"):
            failures.append(c)
    reset_device(n)
    return failures

@test
def natural_end_keeps_last_level(n):
    n.queue_off(1, 100)
    n.queue_on(1, 200)           # last step is ON
    n.execute()
    n.wait_until_idle()
    check(n.pin_state(1) == 1, "pin should keep the last step's level")
    check(n.execution_bitmap() == 0, "bitmap must clear even though the pin stays high")


@test
def abort_drives_pin_low_after_on_step(n):
    n.queue_on(1, 5000)
    n.execute()
    time.sleep(0.2)
    check(n.pin_state(1) == 1, "pin should be high mid-run")
    n.abort_channel(1)
    time.sleep(0.2)
    check(n.pin_state(1) == 0, "abort must drive the pin low")
    check(n.execution_bitmap() == 0, "bitmap should clear")

# --------------------------------------------------------------------------- #
# runner
# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-r", "--resource", help="VISA resource name (default: auto-discover)")
    ap.add_argument("-k", "--keyword", help="only run tests whose name contains this")
    ap.add_argument("--manual", action="store_true", help="also run the physical pin walk")
    ap.add_argument("--timeout", type=int, default=2000, help="VISA timeout in ms")
    args = ap.parse_args()

    resource = args.resource or discover_naboo_resource()
    selected = [t for t in TESTS if not args.keyword or args.keyword in t.__name__]
    results = []

    with NabooClient(resource, timeout_ms=args.timeout) as n:
        print(f"Connected to {n.idn()} on {resource}\n")
        for fn in selected:
            try:
                reset_device(n)
                fn(n)
                results.append((fn.__name__, True, ""))
                print(f"  PASS  {fn.__name__}")
            except Exception as e:  # noqa: BLE001
                results.append((fn.__name__, False, f"{type(e).__name__}: {e}"))
                print(f"  FAIL  {fn.__name__}: {e}")
                if not isinstance(e, AssertionError):
                    traceback.print_exc()
            finally:
                try:
                    reset_device(n)
                except Exception:  # noqa: BLE001
                    pass

        manual_failed = manual_pin_walk(n) if args.manual else []

    failed = [r for r in results if not r[1]]
    print(f"\n{len(results) - len(failed)}/{len(results)} automatic tests passed")
    if args.manual:
        print("Manual pin walk: " + ("all channels confirmed" if not manual_failed
                                     else f"channels not confirmed: {manual_failed}"))
    sys.exit(1 if failed or manual_failed else 0)


if __name__ == "__main__":
    main()