import itertools
import logging
from unittest.mock import MagicMock, call

import pytest
from pyvisa.resources import SerialInstrument, USBInstrument

from naboo import client as client_module
from naboo.client import (
    LoggedVisaResource,
    NabooClient,
    NabooError,
    Step,
    discover_naboo_resource,
)

NO_ERROR = '0,"No error"'
EXEC_ERROR = '-1,"Execution error"'


# ---------- fixtures / helpers ----------


@pytest.fixture
def mock_rm(monkeypatch):
    """Replace pyvisa.ResourceManager with a mock; returns the mock manager."""
    rm = MagicMock(name="ResourceManager")
    monkeypatch.setattr(
        client_module.pyvisa, "ResourceManager", lambda *args, **kwargs: rm
    )
    return rm


@pytest.fixture
def inst(mock_rm):
    return mock_rm.open_resource.return_value


@pytest.fixture
def naboo(mock_rm, inst):
    return NabooClient("USB0::FAKE::INSTR")


@pytest.fixture
def no_sleep(monkeypatch):
    sleep = MagicMock(name="sleep")
    monkeypatch.setattr(client_module.time, "sleep", sleep)
    return sleep


@pytest.fixture
def fast_clock(monkeypatch):
    """A monotonic clock that advances 4 s on every call."""
    ticks = itertools.count(0.0, 4.0)
    monkeypatch.setattr(client_module.time, "monotonic", lambda: next(ticks))


def route_queries(inst, replies):
    """Answer queries by command prefix; fail on anything unexpected."""

    def _query(command, *args, **kwargs):
        for prefix, reply in replies.items():
            if command.startswith(prefix):
                return reply
        raise AssertionError(f"unexpected query: {command!r}")

    inst.query.side_effect = _query


def writes(inst):
    """Commands passed to inst.write, in order."""
    return [c.args[0] for c in inst.write.call_args_list]


# ---------- Step ----------


def test_step_stores_fields():
    s = Step(True, 100)
    assert s.state is True
    assert s.duration_ms == 100


@pytest.mark.parametrize("duration", [0, 1, Step.MAX_MS])
def test_step_accepts_boundary_durations(duration):
    assert Step(False, duration).duration_ms == duration


@pytest.mark.parametrize("duration", [-1, Step.MAX_MS + 1, 2**32])
def test_step_rejects_out_of_range_duration(duration):
    with pytest.raises(ValueError, match="duration_ms must be in 0"):
        Step(True, duration)


def test_step_is_frozen():
    s = Step(True, 10)
    with pytest.raises(Exception):  # dataclasses.FrozenInstanceError
        s.duration_ms = 20


def test_step_equality_and_hash():
    assert Step(True, 5) == Step(True, 5)
    assert Step(True, 5) != Step(False, 5)
    assert len({Step(True, 5), Step(True, 5)}) == 1


# ---------- NabooError ----------


def test_naboo_error_formats_message_with_context():
    err = NabooError([(-1, "Execution error"), (-2, "Other")], context="DIGital:ON 1,0")
    assert str(err) == "DIGital:ON 1,0: -1: Execution error; -2: Other"
    assert err.errors == [(-1, "Execution error"), (-2, "Other")]


def test_naboo_error_without_context_has_no_prefix():
    assert str(NabooError([(-1, "Execution error")])) == "-1: Execution error"


def test_naboo_error_is_runtime_error():
    assert issubclass(NabooError, RuntimeError)


def test_naboo_error_copies_errors_list():
    source = [(-1, "x")]
    err = NabooError(source)
    source.append((-2, "y"))
    assert err.errors == [(-1, "x")]


# ---------- LoggedVisaResource ----------


@pytest.fixture
def debug_logs(caplog):
    caplog.set_level(logging.DEBUG, logger=client_module.logger.name)
    return caplog


def test_logged_write_delegates_and_logs(debug_logs):
    res = MagicMock()
    res.write.return_value = 7
    wrapper = LoggedVisaResource(res)
    assert wrapper.write("HELLO") == 7
    res.write.assert_called_once_with("HELLO")
    assert "TX [ASCII]: 'HELLO'" in debug_logs.text


def test_logged_read_delegates_and_logs(debug_logs):
    res = MagicMock()
    res.read.return_value = "reply"
    assert LoggedVisaResource(res).read() == "reply"
    assert "RX [ASCII]: 'reply'" in debug_logs.text


def test_logged_query_delegates_and_logs_both_directions(debug_logs):
    res = MagicMock()
    res.query.return_value = "42"
    assert LoggedVisaResource(res).query("X?") == "42"
    res.query.assert_called_once_with("X?")
    assert "TX [QUERY]: 'X?'" in debug_logs.text
    assert "RX [QUERY]: '42'" in debug_logs.text


def test_logged_write_raw_logs_hex(debug_logs):
    res = MagicMock()
    res.write_raw.return_value = 3
    assert LoggedVisaResource(res).write_raw(b"\x01\x02\xff") == 3
    res.write_raw.assert_called_once_with(b"\x01\x02\xff")
    assert "TX [3 B]: 01 02 ff" in debug_logs.text


def test_logged_read_bytes_and_read_raw(debug_logs):
    res = MagicMock()
    res.read_bytes.return_value = b"\xab\xcd"
    res.read_raw.return_value = b"\x00"
    wrapper = LoggedVisaResource(res)
    assert wrapper.read_bytes(2) == b"\xab\xcd"
    assert wrapper.read_raw() == b"\x00"
    res.read_bytes.assert_called_once_with(2)
    assert "RX [2 B]: ab cd" in debug_logs.text
    assert "RX [1 B]: 00" in debug_logs.text


def test_logged_passes_extra_args_through():
    res = MagicMock()
    LoggedVisaResource(res).query("X?", delay=0.1)
    res.query.assert_called_once_with("X?", delay=0.1)


def test_logged_forwards_attribute_reads():
    res = MagicMock()
    res.timeout = 1234
    wrapper = LoggedVisaResource(res)
    assert wrapper.timeout == 1234
    wrapper.close()
    res.close.assert_called_once()


def test_logged_forwards_attribute_writes_to_resource():
    res = MagicMock()
    wrapper = LoggedVisaResource(res)
    wrapper.timeout = 300
    assert res.timeout == 300
    wrapper.write_termination = "\r"
    assert res.write_termination == "\r"


def test_logged_does_not_log_below_debug(caplog):
    caplog.set_level(logging.INFO, logger=client_module.logger.name)
    LoggedVisaResource(MagicMock()).write("QUIET")
    assert "QUIET" not in caplog.text


# ---------- construction / lifecycle ----------


def test_opens_resource_with_baud_rate_and_terminations(mock_rm, inst):
    inst = MagicMock(spec=SerialInstrument)
    mock_rm.open_resource.return_value = inst
    NabooClient("ASRL/dev/ttyACM0::INSTR", timeout_ms=750, baud_rate=9600)
    mock_rm.open_resource.assert_called_once_with("ASRL/dev/ttyACM0::INSTR")
    assert inst.baud_rate == 9600
    assert inst.timeout == 750
    assert inst.write_termination == "\n"
    assert inst.read_termination == "\n"


def test_opens_resource_non_serial(mock_rm, inst):
    inst = MagicMock(spec=USBInstrument)
    mock_rm.open_resource.return_value = inst
    NabooClient("ASRL/dev/ttyACM0::INSTR", timeout_ms=750)
    mock_rm.open_resource.assert_called_once_with("ASRL/dev/ttyACM0::INSTR")
    assert inst.timeout == 750
    assert inst.write_termination == "\n"
    assert inst.read_termination == "\n"


def test_default_settings_serial(mock_rm):
    inst = MagicMock(spec=SerialInstrument)
    mock_rm.open_resource.return_value = inst
    client = NabooClient("USB0::FAKE::INSTR")
    mock_rm.open_resource.assert_called_once_with("USB0::FAKE::INSTR")
    assert inst.baud_rate == 115200
    assert inst.timeout == 2000
    assert client.check_errors is False


def test_uses_pyvisa_py_backend(monkeypatch):
    factory = MagicMock(return_value=MagicMock())
    monkeypatch.setattr(client_module.pyvisa, "ResourceManager", factory)
    NabooClient("USB0::FAKE::INSTR")
    factory.assert_called_once_with("@py")


def test_inst_is_logging_wrapper_around_raw_resource(naboo, inst):
    assert isinstance(naboo.inst, LoggedVisaResource)
    assert naboo.raw_resource is inst
    naboo.inst.timeout = 300
    assert inst.timeout == 300


def test_close_closes_instrument_and_manager(naboo, mock_rm, inst):
    naboo.close()
    inst.close.assert_called_once()
    mock_rm.close.assert_called_once()


def test_context_manager_closes(mock_rm, inst):
    with NabooClient("USB0::FAKE::INSTR") as n:
        assert isinstance(n, NabooClient)
    inst.close.assert_called_once()
    mock_rm.close.assert_called_once()


def test_context_manager_closes_on_exception(mock_rm, inst):
    with pytest.raises(RuntimeError), NabooClient("USB0::FAKE::INSTR"):
        raise RuntimeError("boom")
    inst.close.assert_called_once()


# ---------- simple commands ----------


def test_idn_strips_whitespace(naboo, inst):
    inst.query.return_value = "  Acme,Naboo,001,1.0 \r\n"
    assert naboo.idn() == "Acme,Naboo,001,1.0"
    inst.query.assert_called_once_with("*IDN?")


def test_reset_sends_rst(naboo, inst):
    naboo.reset()
    inst.write.assert_called_once_with("*RST")


def test_clear_status_sends_cls(naboo, inst):
    naboo.clear_status()
    inst.write.assert_called_once_with("*CLS")


@pytest.mark.parametrize("reply, expected", [("1", True), ("1\n", True), ("0", False)])
def test_operation_complete(naboo, inst, reply, expected):
    inst.query.return_value = reply
    assert naboo.operation_complete() is expected
    inst.query.assert_called_once_with("*OPC?")


def test_queue_on_default_duration(naboo, inst):
    naboo.queue_on(3)
    inst.write.assert_called_once_with("DIGital:ON 3,0")


def test_queue_on_with_duration(naboo, inst):
    naboo.queue_on(3, 500)
    inst.write.assert_called_once_with("DIGital:ON 3,500")


def test_queue_off(naboo, inst):
    naboo.queue_off(9, 250)
    inst.write.assert_called_once_with("DIGital:OFF 9,250")


def test_clear_queues(naboo, inst):
    naboo.clear_queues()
    inst.write.assert_called_once_with("DIGital:CLEar")


def test_execute(naboo, inst):
    naboo.execute()
    inst.write.assert_called_once_with("DIGital:EXECute")


def test_execution_bitmap(naboo, inst):
    inst.query.return_value = "5\n"
    assert naboo.execution_bitmap() == 5
    inst.query.assert_called_once_with("DIGital:EXECute:STATe?")


def test_pin_state(naboo, inst):
    inst.query.return_value = "1"
    assert naboo.pin_state(2) == 1
    inst.query.assert_called_once_with("DIGital:STATe? 2")


def test_abort_channel(naboo, inst):
    naboo.abort_channel(1)
    inst.write.assert_called_once_with("DIGital:EXECute:ABORt 1")


def test_abort_all_channels(naboo, inst):
    naboo.abort_all_channels()
    inst.write.assert_called_once_with("DIGital:EXECute:ABORt")


def test_reset_channel(naboo, inst):
    naboo.reset_channel(1)
    inst.write.assert_called_once_with("DIGital:RESet 1")


def test_safe_state_aborts_then_clears(naboo, inst):
    naboo.safe_state()
    assert writes(inst) == ["DIGital:EXECute:ABORt", "DIGital:CLEar"]


# ---------- channel validation ----------


@pytest.mark.parametrize("bad", [-1, 0, 10, 100])
@pytest.mark.parametrize("method", ["queue_on", "queue_off", "pin_state", "get_queue"])
def test_invalid_channel_raises_and_sends_nothing(naboo, inst, method, bad):
    with pytest.raises(ValueError, match="Channel must be between 1 and 9"):
        getattr(naboo, method)(bad)
    inst.write.assert_not_called()
    inst.query.assert_not_called()


CHANNEL_CALLS = {
    "reset_channel": lambda n, ch: n.reset_channel(ch),
    "queue_step": lambda n, ch: n.queue_step(ch, Step(True, 1)),
    "queue_steps": lambda n, ch: n.queue_steps(ch, [Step(True, 1)]),
    "queue_pulse": lambda n, ch: n.queue_pulse(ch, 1),
    "get_steps": lambda n, ch: n.get_steps(ch),
    "queue_length": lambda n, ch: n.queue_length(ch),
    "queue_free": lambda n, ch: n.queue_free(ch),
    "add_repeat": lambda n, ch: n.add_repeat(ch, 1),
    "set_repeat": lambda n, ch: n.set_repeat(ch, 1),
    "get_repeat": lambda n, ch: n.get_repeat(ch),
    "upload_sequence": lambda n, ch: n.upload_sequence(ch, [Step(True, 1)]),
    "execute_channel": lambda n, ch: n.execute_channel(ch),
    "execute_channels": lambda n, ch: n.execute_channels([ch]),
    "abort_channel": lambda n, ch: n.abort_channel(ch),
    "is_running": lambda n, ch: n.is_running(ch),
    "wait_channel_idle": lambda n, ch: n.wait_channel_idle(ch),
    "run_and_wait": lambda n, ch: n.run_and_wait(ch, [Step(True, 1)]),
}


@pytest.mark.parametrize("bad", [0, 10])
@pytest.mark.parametrize("name", sorted(CHANNEL_CALLS))
def test_every_channel_method_validates_channel(naboo, inst, name, bad):
    with pytest.raises(ValueError, match="Channel must be between 1 and 9"):
        CHANNEL_CALLS[name](naboo, bad)
    inst.write.assert_not_called()
    inst.query.assert_not_called()


@pytest.mark.parametrize("ch", [1, 9])
def test_boundary_channels_are_valid(naboo, inst, ch):
    naboo.queue_on(ch)
    inst.write.assert_called_once()


# ---------- error queue ----------


@pytest.mark.parametrize(
    "raw, expected",
    [
        (NO_ERROR, (0, "No error")),
        (EXEC_ERROR + "\n", (-1, "Execution error")),
        ('-1,"Message, with comma"', (-1, "Message, with comma")),
        ("  -1 , Plain text  ", (-1, "Plain text")),
    ],
)
def test_system_error_parsing(naboo, inst, raw, expected):
    inst.query.return_value = raw
    assert naboo.system_error() == expected
    inst.query.assert_called_once_with("SYSTem:ERRor?")


def test_system_error_non_numeric_code_raises(naboo, inst):
    inst.query.return_value = "oops,whatever"
    with pytest.raises(ValueError):
        naboo.system_error()


def test_drain_errors_empty(naboo, inst):
    inst.query.return_value = NO_ERROR
    assert naboo.drain_errors() == []
    assert inst.query.call_count == 1


def test_drain_errors_collects_until_no_error(naboo, inst):
    inst.query.side_effect = [EXEC_ERROR, EXEC_ERROR, NO_ERROR]
    assert naboo.drain_errors() == [(-1, "Execution error")] * 2
    assert inst.query.call_count == 3


def test_drain_errors_is_bounded_by_default(naboo, inst):
    inst.query.return_value = EXEC_ERROR  # never empties
    assert len(naboo.drain_errors()) == 16
    assert inst.query.call_count == 16


def test_drain_errors_custom_bound(naboo, inst):
    inst.query.return_value = EXEC_ERROR
    assert len(naboo.drain_errors(max_errors=3)) == 3


def test_raise_on_error_clean(naboo, inst):
    inst.query.return_value = NO_ERROR
    naboo.raise_on_error("ctx")  # must not raise


def test_raise_on_error_raises_with_context(naboo, inst):
    inst.query.side_effect = [EXEC_ERROR, NO_ERROR]
    with pytest.raises(NabooError, match="ctx") as exc:
        naboo.raise_on_error("ctx")
    assert exc.value.errors == [(-1, "Execution error")]


# ---------- check_errors mode ----------


def test_check_errors_off_by_default_does_not_poll(naboo, inst):
    naboo.queue_on(1, 10)
    inst.query.assert_not_called()


def test_check_errors_on_polls_after_each_write(mock_rm, inst):
    n = NabooClient("USB0::FAKE::INSTR", check_errors=True)
    inst.query.return_value = NO_ERROR
    n.queue_on(1, 10)
    inst.write.assert_called_once_with("DIGital:ON 1,10")
    inst.query.assert_called_once_with("SYSTem:ERRor?")


def test_check_errors_on_raises_with_command_as_context(mock_rm, inst):
    n = NabooClient("USB0::FAKE::INSTR", check_errors=True)
    inst.query.side_effect = [EXEC_ERROR, NO_ERROR]
    with pytest.raises(NabooError, match=r"DIGital:EXECute 2") as exc:
        n.execute_channel(2)
    assert exc.value.errors == [(-1, "Execution error")]


# ---------- checked() ----------


def test_checked_clears_status_on_entry(naboo, inst):
    inst.query.return_value = NO_ERROR
    with naboo.checked() as c:
        assert c is naboo
        assert writes(inst) == ["*CLS"]


def test_checked_clean_exit_does_not_raise(naboo, inst):
    inst.query.return_value = NO_ERROR
    with naboo.checked():
        naboo.queue_on(1, 100)
    assert writes(inst) == ["*CLS", "DIGital:ON 1,100"]
    inst.query.assert_called_once_with("SYSTem:ERRor?")


def test_checked_raises_if_errors_queued(naboo, inst):
    inst.query.side_effect = [EXEC_ERROR, NO_ERROR]
    with pytest.raises(NabooError, match="checked block"), naboo.checked():
        naboo.execute_channel(1)


def test_checked_does_not_mask_body_exception_or_poll(naboo, inst):
    with pytest.raises(KeyError), naboo.checked():
        raise KeyError("body failed")
    inst.query.assert_not_called()


# ---------- queueing steps ----------


@pytest.mark.parametrize("bad", [-1, Step.MAX_MS + 1])
@pytest.mark.parametrize("method", ["queue_on", "queue_off"])
def test_invalid_duration_raises_and_sends_nothing(naboo, inst, method, bad):
    with pytest.raises(ValueError, match="duration_ms"):
        getattr(naboo, method)(1, bad)
    inst.write.assert_not_called()


def test_queue_on_accepts_max_duration(naboo, inst):
    naboo.queue_on(1, Step.MAX_MS)
    inst.write.assert_called_once_with(f"DIGital:ON 1,{Step.MAX_MS}")


def test_queue_step_uses_step_state(naboo, inst):
    naboo.queue_step(2, Step(True, 5))
    naboo.queue_step(2, Step(False, 6))
    assert writes(inst) == ["DIGital:ON 2,5", "DIGital:OFF 2,6"]


def test_queue_steps_preserves_order(naboo, inst):
    naboo.queue_steps(4, [Step(True, 1), Step(False, 2), Step(True, 3)])
    assert writes(inst) == ["DIGital:ON 4,1", "DIGital:OFF 4,2", "DIGital:ON 4,3"]


def test_queue_steps_empty_sends_nothing(naboo, inst):
    naboo.queue_steps(4, [])
    inst.write.assert_not_called()


def test_queue_steps_accepts_generator(naboo, inst):
    naboo.queue_steps(1, (Step(True, i) for i in range(3)))
    assert len(writes(inst)) == 3


def test_queue_pulse_single_default(naboo, inst):
    naboo.queue_pulse(2, 10)
    assert writes(inst) == ["DIGital:ON 2,10", "DIGital:OFF 2,0"]


def test_queue_pulse_multiple(naboo, inst):
    naboo.queue_pulse(2, 10, 20, count=2)
    assert writes(inst) == [
        "DIGital:ON 2,10",
        "DIGital:OFF 2,20",
        "DIGital:ON 2,10",
        "DIGital:OFF 2,20",
    ]


@pytest.mark.parametrize("count", [0, -3])
def test_queue_pulse_rejects_bad_count(naboo, inst, count):
    with pytest.raises(ValueError, match="count must be >= 1"):
        naboo.queue_pulse(1, 10, count=count)
    inst.write.assert_not_called()


# ---------- get_queue parsing ----------


@pytest.mark.parametrize("raw", ["0", "", "  \n"])
def test_get_queue_empty(naboo, inst, raw):
    inst.query.return_value = raw
    assert naboo.get_queue(1) == []


def test_get_queue_pairs(naboo, inst):
    inst.query.return_value = "1,100,0,200,1,0"
    assert naboo.get_queue(4) == [(1, 100), (0, 200), (1, 0)]
    inst.query.assert_called_once_with("DIGital:QUEue? 4")


def test_get_queue_tolerates_trailing_newline(naboo, inst):
    inst.query.return_value = "1,100\r\n"
    assert naboo.get_queue(1) == [(1, 100)]


def test_get_queue_odd_number_of_values_raises(naboo, inst):
    inst.query.return_value = "1,100,0"
    with pytest.raises(ValueError, match="Unexpected queue response"):
        naboo.get_queue(1)


def test_get_queue_non_numeric_raises(naboo, inst):
    inst.query.return_value = "a,b"
    with pytest.raises(ValueError):
        naboo.get_queue(1)


def test_get_steps_returns_step_objects(naboo, inst):
    inst.query.return_value = "1,100,0,200"
    assert naboo.get_steps(1) == [Step(True, 100), Step(False, 200)]


def test_get_steps_empty(naboo, inst):
    inst.query.return_value = "0"
    assert naboo.get_steps(1) == []


# ---------- queue length / free ----------


@pytest.mark.parametrize(
    "raw, length", [("0", 0), ("1,100", 1), ("1,100,0,100,1,5", 3)]
)
def test_queue_length(naboo, inst, raw, length):
    inst.query.return_value = raw
    assert naboo.queue_length(1) == length


def test_queue_free_uses_capacity(naboo, inst):
    inst.query.return_value = "1,100,0,100"
    assert naboo.queue_free(1) == NabooClient.QUEUE_CAPACITY - 2


def test_queue_free_empty_queue_is_full_capacity(naboo, inst):
    inst.query.return_value = "0"
    assert naboo.queue_free(1) == NabooClient.QUEUE_CAPACITY


# ---------- repeat ----------


def test_add_repeat_writes_command(naboo, inst):
    naboo.add_repeat(3, 5)
    inst.write.assert_called_once_with("DIGital:REPeat 3,5")


def test_set_repeat_is_alias(naboo, inst):
    naboo.set_repeat(3, 0)
    inst.write.assert_called_once_with("DIGital:REPeat 3,0")


def test_add_repeat_negative_raises_and_sends_nothing(naboo, inst):
    with pytest.raises(ValueError, match="repetition must be >= 0"):
        naboo.add_repeat(1, -1)
    inst.write.assert_not_called()


def test_get_repeat(naboo, inst):
    inst.query.return_value = "7\n"
    assert naboo.get_repeat(2) == 7
    inst.query.assert_called_once_with("DIGital:REPeat? 2")


# ---------- upload_sequence ----------


def test_upload_sequence_replace_resets_queues_and_sets_repeat(naboo, inst):
    inst.query.return_value = "0"
    naboo.upload_sequence(2, [Step(True, 10), Step(False, 20)], repeat=3)
    assert writes(inst) == [
        "DIGital:RESet 2",
        "DIGital:ON 2,10",
        "DIGital:OFF 2,20",
        "DIGital:REPeat 2,3",
    ]


def test_upload_sequence_default_repeat_is_one(naboo, inst):
    inst.query.return_value = "0"
    naboo.upload_sequence(1, [Step(True, 1)])
    assert writes(inst)[-1] == "DIGital:REPeat 1,1"


def test_upload_sequence_without_replace_keeps_queue(naboo, inst):
    inst.query.return_value = "0"
    naboo.upload_sequence(1, [Step(True, 1)], replace=False)
    assert "DIGital:RESet 1" not in writes(inst)


def test_upload_sequence_too_long_raises_before_sending_steps(naboo, inst):
    inst.query.return_value = "0"
    steps = [Step(True, 1)] * (NabooClient.QUEUE_CAPACITY + 1)
    with pytest.raises(ValueError, match="does not fit"):
        naboo.upload_sequence(1, steps)
    assert writes(inst) == ["DIGital:RESet 1"]  # only the reset, no steps


def test_upload_sequence_without_replace_accounts_for_existing_steps(naboo, inst):
    inst.query.return_value = "1,100,0,100"  # 2 steps already queued
    steps = [Step(True, 1)] * (NabooClient.QUEUE_CAPACITY - 1)
    with pytest.raises(ValueError, match="does not fit"):
        naboo.upload_sequence(1, steps, replace=False)
    inst.write.assert_not_called()


def test_upload_sequence_exactly_fills_queue(naboo, inst):
    inst.query.return_value = "0"
    steps = [Step(True, 1)] * NabooClient.QUEUE_CAPACITY
    naboo.upload_sequence(1, steps)
    # reset + steps + repeat
    assert len(writes(inst)) == NabooClient.QUEUE_CAPACITY + 2


# ---------- execute / abort ----------


def test_execute_channel(naboo, inst):
    naboo.execute_channel(4)
    inst.write.assert_called_once_with("DIGital:EXECute 4")


def test_execute_channels_sends_one_command_each(naboo, inst):
    naboo.execute_channels([1, 5, 9])
    assert writes(inst) == [
        "DIGital:EXECute 1",
        "DIGital:EXECute 5",
        "DIGital:EXECute 9",
    ]


def test_execute_channels_empty_sends_nothing(naboo, inst):
    naboo.execute_channels([])
    inst.write.assert_not_called()


# ---------- execution state ----------


@pytest.mark.parametrize(
    "bitmap, expected",
    [
        (0, []),
        (0b1, [1]),
        (0b101, [1, 3]),
        (1 << 8, [9]),
        (0b111111111, list(range(1, 10))),
    ],
)
def test_running_channels(naboo, inst, bitmap, expected):
    inst.query.return_value = str(bitmap)
    assert naboo.running_channels() == expected


def test_running_channels_ignores_bits_beyond_channel_count(naboo, inst):
    inst.query.return_value = str(1 << 9)
    assert naboo.running_channels() == []


@pytest.mark.parametrize(
    "bitmap, channel, expected",
    [(0b100, 3, True), (0b100, 2, False), (0, 1, False), (1 << 8, 9, True)],
)
def test_is_running(naboo, inst, bitmap, channel, expected):
    inst.query.return_value = str(bitmap)
    assert naboo.is_running(channel) is expected


def test_pin_states_queries_each_channel_in_order(naboo, inst):
    inst.query.side_effect = ["1", "0", "0", "1", "0", "0", "0", "0", "1"]
    assert naboo.pin_states() == [1, 0, 0, 1, 0, 0, 0, 0, 1]
    assert inst.query.call_args_list == [
        call(f"DIGital:STATe? {ch}") for ch in range(1, 10)
    ]


# ---------- wait_channel_idle ----------


def test_wait_channel_idle_returns_when_channel_stops(naboo, inst, no_sleep):
    inst.query.side_effect = ["1", "1", "0"]
    naboo.wait_channel_idle(1)
    assert inst.query.call_count == 3
    assert no_sleep.call_count == 2


def test_wait_channel_idle_ignores_other_channels(naboo, inst, no_sleep):
    inst.query.return_value = "2"  # only channel 2 running
    naboo.wait_channel_idle(1)
    no_sleep.assert_not_called()


def test_wait_channel_idle_sleeps_for_poll_interval(naboo, inst, no_sleep):
    inst.query.side_effect = ["1", "0"]
    naboo.wait_channel_idle(1, poll_interval_s=0.25)
    no_sleep.assert_called_once_with(0.25)


def test_wait_channel_idle_times_out(naboo, inst, no_sleep, fast_clock):
    inst.query.return_value = "1"
    with pytest.raises(TimeoutError, match="channel 1"):
        naboo.wait_channel_idle(1, max_wait_s=10.0)


def test_wait_until_idle_returns_when_bitmap_zero(naboo, inst, monkeypatch):
    monkeypatch.setattr(client_module.time, "sleep", lambda _: None)
    inst.query.side_effect = ["3", "1", "0"]
    naboo.wait_until_idle()
    assert inst.query.call_count == 3


def test_wait_until_idle_already_idle_does_not_sleep(naboo, inst, monkeypatch):
    sleep = MagicMock()
    monkeypatch.setattr(client_module.time, "sleep", sleep)
    inst.query.return_value = "0"
    naboo.wait_until_idle()
    sleep.assert_not_called()


def test_wait_until_idle_times_out(naboo, inst, monkeypatch):
    monkeypatch.setattr(client_module.time, "sleep", lambda _: None)
    # fake clock: starts at 0, then jumps past the deadline
    ticks = iter([0.0, 0.5, 11.0])
    monkeypatch.setattr(client_module.time, "monotonic", lambda: next(ticks))
    inst.query.return_value = "1"  # never idle
    with pytest.raises(TimeoutError):
        naboo.wait_until_idle(max_wait_s=10.0)


def test_wait_until_idle_uses_poll_interval(naboo, inst, no_sleep):
    inst.query.side_effect = ["1", "0"]
    naboo.wait_until_idle(poll_interval_s=0.2)
    no_sleep.assert_called_once_with(0.2)


# ---------- run_and_wait ----------


def test_run_and_wait_command_sequence(naboo, inst, no_sleep):
    route_queries(inst, {"DIGital:QUEue?": "0", "DIGital:EXECute:STATe?": "0"})
    naboo.run_and_wait(1, [Step(True, 100), Step(False, 100)], repeat=5)
    assert writes(inst) == [
        "DIGital:RESet 1",
        "DIGital:ON 1,100",
        "DIGital:OFF 1,100",
        "DIGital:REPeat 1,5",
        "DIGital:EXECute 1",
    ]


def test_run_and_wait_blocks_until_channel_idle(naboo, inst, no_sleep):
    state_replies = iter(["1", "1", "0"])

    def _query(command, *args, **kwargs):
        if command.startswith("DIGital:QUEue?"):
            return "0"
        return next(state_replies)

    inst.query.side_effect = _query
    naboo.run_and_wait(1, [Step(True, 1)])
    assert no_sleep.call_count == 2


def test_run_and_wait_repeat_zero_raises_and_sends_nothing(naboo, inst):
    with pytest.raises(ValueError, match="repeat=0"):
        naboo.run_and_wait(1, [Step(True, 1)], repeat=0)
    inst.write.assert_not_called()
    inst.query.assert_not_called()


def test_run_and_wait_times_out(naboo, inst, no_sleep, fast_clock):
    route_queries(inst, {"DIGital:QUEue?": "0", "DIGital:EXECute:STATe?": "1"})
    with pytest.raises(TimeoutError):
        naboo.run_and_wait(1, [Step(True, 1)], max_wait_s=1.0)


def test_run_and_wait_propagates_upload_overflow(naboo, inst):
    route_queries(inst, {"DIGital:QUEue?": "0"})
    steps = [Step(True, 1)] * (NabooClient.QUEUE_CAPACITY + 1)
    with pytest.raises(ValueError, match="does not fit"):
        naboo.run_and_wait(1, steps)
    assert "DIGital:EXECute 1" not in writes(inst)


# ---------- discover_naboo_resource ----------


def test_discover_prefers_usb(mock_rm):
    mock_rm.list_resources.return_value = (
        "ASRL1::INSTR",
        "USB0::0x1234::0x5678::SN::INSTR",
    )
    assert discover_naboo_resource() == "USB0::0x1234::0x5678::SN::INSTR"
    mock_rm.close.assert_called_once()


def test_discover_falls_back_to_first(mock_rm):
    mock_rm.list_resources.return_value = ("ASRL1::INSTR", "GPIB0::1::INSTR")
    assert discover_naboo_resource() == "ASRL1::INSTR"


def test_discover_raises_when_nothing_found_and_still_closes(mock_rm):
    mock_rm.list_resources.return_value = ()
    with pytest.raises(RuntimeError, match="No VISA resources"):
        discover_naboo_resource()
    mock_rm.close.assert_called_once()


def test_discover_match_is_case_insensitive(mock_rm):
    mock_rm.list_resources.return_value = ("ASRL1::INSTR", "usb0::something::INSTR")
    assert discover_naboo_resource() == "usb0::something::INSTR"


def test_discover_custom_prefer(mock_rm):
    mock_rm.list_resources.return_value = ("USB0::A::INSTR", "ASRL/dev/ttyACM0::INSTR")
    assert discover_naboo_resource(prefer="ttyACM") == "ASRL/dev/ttyACM0::INSTR"


@pytest.mark.parametrize("prefer", [None, ""])
def test_discover_without_preference_takes_first(mock_rm, prefer):
    mock_rm.list_resources.return_value = ("ASRL1::INSTR", "USB0::A::INSTR")
    assert discover_naboo_resource(prefer=prefer) == "ASRL1::INSTR"


def test_discover_returns_first_of_several_matches(mock_rm):
    mock_rm.list_resources.return_value = ("USB0::A::INSTR", "USB1::B::INSTR")
    assert discover_naboo_resource() == "USB0::A::INSTR"


def test_discover_closes_manager_when_listing_fails(mock_rm):
    mock_rm.list_resources.side_effect = OSError("bus error")
    with pytest.raises(OSError):
        discover_naboo_resource()
    mock_rm.close.assert_called_once()
