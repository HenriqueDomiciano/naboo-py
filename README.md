### Python Lib support of naboo SCPI device. 

Python client and hardware test suite for the [**Naboo**](https://github.com/HenriqueDomiciano/naboo/tree/main)
SCPI digital output controller, a 9-channel sequencer running Embassy firmware on an STM32 or RP2040.

You queue timed high/low steps on each channel, set a repeat count, and start the channels. The firmware drives the pins and times each step on the device, so timing does not depend on your serial link.

## Read the Docs 

[Documentation](https://henriquedomiciano.github.io/naboo-py)


## Contents

- [Installation](#installation)
- [Quick start](#quick-start)
- [How it works](#how-it-works)
- [API overview](#api-overview)
- [SCPI command reference](#scpi-command-reference)
- [Error handling](#error-handling)
- [Running the tests](#running-the-tests)
- [Troubleshooting](#troubleshooting)

## Installation

Requires Python 3.9 or newer.

```bash
pip install naboo-py
```

For development, install it editable:

```bash
pip install -e .
```

The client uses the pure-Python `pyvisa-py` backend over a serial port, so no vendor VISA library is needed. On Linux your user must be able to open the port, usually by being in the `dialout` group.

## Quick start

```python
from naboo import NabooClient, Step, discover_naboo_resource

with NabooClient(discover_naboo_resource()) as naboo:
    print(naboo.idn())

    naboo.run_and_wait(
        channel=1,
        steps=[Step(True, 100), Step(False, 100)],
        repeat=5,
    )
```

This loads a 100 ms high / 100 ms low sequence on channel 1, runs it 5 times and waits until the channel is idle.

### Several channels at once

```python
with NabooClient("ASRL/dev/ttyACM0::INSTR") as naboo:
    naboo.queue_pulse(1, high_ms=200, low_ms=200, count=3)
    naboo.queue_pulse(2, high_ms=500, low_ms=500)
    naboo.add_repeat(2, 4)

    naboo.execute()
    naboo.wait_until_idle(max_wait_s=10)
```

`execute()` starts every channel that has a non-empty queue with a single command.

### Run until aborted

```python
naboo.upload_sequence(3, [Step(True, 50), Step(False, 50)], repeat=0)
naboo.execute_channel(3)
...
naboo.abort_channel(3)
```

A repeat count of `0` means "run until aborted".

### Verifying that commands were accepted

The firmware does not reply to a command that fails, so errors are only visible in its error queue. Use `checked()` to turn them into exceptions:

```python
from naboo import NabooError

try:
    with naboo.checked():
        naboo.queue_on(1, 100)
        naboo.execute_channel(1)
except NabooError as e:
    print(e.errors)
```

### Logging serial traffic

```python
import logging
logging.basicConfig(level=logging.DEBUG)
```

Every line sent and received is logged at DEBUG level.

## How it works

- **Channels** are numbered 1 to 9.
- **A queue** holds up to 256 steps per channel. A step sets the pin high or low and holds it for a duration in milliseconds (0 to 2,147,483,647).
- **Executing** a channel copies its queue and runs the copy, repeating it `repeat` times. Editing or clearing the queue during a run does not change the run in progress.
- **Aborting** stops a run at once, even in the middle of a long step, and drives the pin low.
- **A run that ends normally** leaves the pin at the level of its last step.
- **Queues are kept** after a run, so `execute()` replays the same sequence.

## API overview

All methods are on `NabooClient`. Channels are 1-based.

| Area | Methods |
|---|---|
| Connection | `NabooClient(resource, timeout_ms, baud_rate, check_errors)`, `close()`, context manager, `discover_naboo_resource()` |
| Common commands | `idn()`, `reset()`, `clear_status()`, `operation_complete()` |
| Building queues | `queue_on()`, `queue_off()`, `queue_step()`, `queue_steps()`, `queue_pulse()` |
| Managing queues | `clear_queues()`, `reset_channel()`, `get_queue()`, `get_steps()`, `queue_length()`, `queue_free()` |
| Repeat | `add_repeat()` / `set_repeat()`, `get_repeat()` |
| Sequences | `upload_sequence()`, `run_and_wait()` |
| Execution | `execute()`, `execute_channel()`, `execute_channels()`, `abort_channel()`, `abort_all_channels()` |
| State | `execution_bitmap()`, `running_channels()`, `is_running()`, `pin_state()`, `pin_states()` |
| Waiting | `wait_until_idle()`, `wait_channel_idle()` |
| Errors | `system_error()`, `drain_errors()`, `raise_on_error()`, `checked()`, `NabooError` |
| Safety | `safe_state()` |

Every method has a docstring with arguments, return values and the exceptions it raises.

`Step(state, duration_ms)` is a frozen dataclass that checks the duration range when it is created.

## SCPI command reference

You can talk to the device from any terminal or VISA tool. Use `\n` as the line terminator and 115200 baud. Commands are case-insensitive, and the lowercase part of a keyword is optional (`DIG:EXEC:STAT?` is the same as `DIGital:EXECute:STATe?`).

| Command | Description |
|---|---|
| `*IDN?` | Manufacturer, model, serial number and firmware version |
| `*RST` | Abort all channels, clear all queues, reset repeats to 1 |
| `*CLS` | Clear the error queue |
| `*OPC?` | `1` when no channel is executing, `0` otherwise |
| `SYSTem:ERRor?` | Pop one error: `0,"No error"` or `-1,"Execution error"` |
| `DIGital:ON <ch>,<ms>` | Queue a high step |
| `DIGital:OFF <ch>,<ms>` | Queue a low step |
| `DIGital:STATe? <ch>` | Current pin level, `1` or `0` |
| `DIGital:QUEue? <ch>` | Queue as `state,ms,state,ms,...`, or `0` if empty |
| `DIGital:CLEar` | Clear every queue and reset every repeat to 1 |
| `DIGital:RESet <ch>` | Clear one queue and reset its repeat to 1 |
| `DIGital:REPeat <ch>,<n>` | Set the repeat count (`0` = until aborted) |
| `DIGital:REPeat? <ch>` | Read the repeat count |
| `DIGital:EXECute [<ch>]` | Start one channel, or every channel with a queue |
| `DIGital:EXECute:STATe?` | Bitmap of running channels, bit 0 is channel 1 |
| `DIGital:EXECute:ABORt [<ch>]` | Abort one channel, or all |

Example session:

```
DIG:ON 1,100
DIG:OFF 1,100
DIG:REP 1,3
DIG:EXEC 1
DIG:EXEC:STAT?
```

## Error handling

The firmware keeps up to 8 errors and drops any beyond that. Every failure is reported with the same code and text, `-1,"Execution error"`, so the queue tells you that something was rejected but not which command or why. Queries that fail send no reply, so on the host they appear as a timeout.

Failures include a channel outside 1 to 9, a duration above 2,147,483,647 ms, a full queue, and starting a channel that is already running.

String replies such as the error message arrive as SCPI blocks (for example `#215Execution error`). The client decodes them for you.

Pass `check_errors=True` to `NabooClient` to check the error queue after every write. This doubles serial traffic, so for most uses the `checked()` context manager is a better fit.

## Running the tests

`tests/device_acceptance_tests.py` is a hardware-in-the-loop suite. It needs a connected device and takes about two minutes.

```bash
python device_naboo.py                          # auto-discover the device
python device_acceptance_tests.py -r ASRL/dev/ttyACM0::INSTR
python device_acceptance_tests.py -k repeat -k abort       # only matching tests
python device_acceptance_tests.py --list                   # list test names
python device_acceptance_tests.py -x                       # stop at the first failure
python device_acceptance_tests.py --repeat 5               # repeat the run to look for flakiness
python device_acceptance_tests.py --tol 0.25               # widen the timing tolerance (seconds)
python device_acceptance_tests.py --log                    # log serial traffic
python device_acceptance_tests.py --manual                 # also walk the pins with an LED or meter
```

The suite resets the device before and after every test. It checks the pin level the firmware reports, which proves the worker went through each step, not the voltage on the pin. Use `--manual` for a physical check.

Timing assertions allow for polling over serial. If they fail on a slow link, raise `--tol`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `VisaIOError` timeout on a query | The command was rejected (bad channel or missing parameter), or the baud rate is wrong |
| No resources found | Check the cable and that the port is not open in another program |
| Permission denied on Linux | Add your user to the `dialout` group and log in again |
| Garbled or no replies | Baud rate mismatch; the default is 115200 and can be set with `baud_rate=` |
| A step is missing from a queue | The queue is full; call `get_queue()` and check `QUEUE_CAPACITY` |
| A command seems ignored | Read `drain_errors()` to see whether the firmware rejected it |

[Device FW and Specifications On ](https://github.com/HenriqueDomiciano/naboo/tree/main)
