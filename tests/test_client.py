from unittest.mock import MagicMock

import pytest

from naboo import client as client_module
from naboo.client import NabooClient, discover_naboo_resource


@pytest.fixture
def mock_rm(monkeypatch):
    """Replace pyvisa.ResourceManager with a mock; returns the mock manager."""
    rm = MagicMock(name="ResourceManager")
    monkeypatch.setattr(client_module.pyvisa, "ResourceManager", lambda *args, **kwargs: rm)
    return rm


@pytest.fixture
def inst(mock_rm):
    return mock_rm.open_resource.return_value


@pytest.fixture
def naboo(mock_rm, inst):
    return NabooClient("USB0::FAKE::INSTR")


# ---------- construction / lifecycle ----------

def test_init_configures_instrument(mock_rm, inst):
    NabooClient("USB0::FAKE::INSTR", timeout_ms=1234)
    mock_rm.open_resource.assert_called_once_with("USB0::FAKE::INSTR",baud_rate = 115200)
    assert inst.timeout == 1234
    assert inst.write_termination == "\n"
    assert inst.read_termination == "\n"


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
    with pytest.raises(RuntimeError):
        with NabooClient("USB0::FAKE::INSTR"):
            raise RuntimeError("boom")
    inst.close.assert_called_once()


# ---------- simple commands ----------

def test_idn_strips_whitespace(naboo, inst):
    inst.query.return_value = "  Acme,Naboo,001,1.0 \r\n"
    assert naboo.idn() == "Acme,Naboo,001,1.0"
    inst.query.assert_called_once_with("*IDN?")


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

def test_abort_channel(naboo,inst):
    naboo.abort_channel(1)
    inst.write.assert_called_once_with("DIGital:EXECute:ABORt 1")        

def test_abort_all_channels(naboo, inst):
    naboo.abort_all_channels()
    inst.write.assert_called_once_with("DIGital:EXECute:ABORt")        

def test_reset_channel(naboo, inst):
    naboo.reset_channel(1)
    inst.write.assert_called_once_with("DIGital:RESet 1")        


# ---------- channel validation ----------

@pytest.mark.parametrize("bad", [-1, 0, 10, 100])
@pytest.mark.parametrize("method", ["queue_on", "queue_off", "pin_state", "get_queue"])
def test_invalid_channel_raises_and_sends_nothing(naboo, inst, method, bad):
    with pytest.raises(ValueError, match="Channel must be between 1 and 9"):
        getattr(naboo, method)(bad)
    inst.write.assert_not_called()
    inst.query.assert_not_called()


@pytest.mark.parametrize("ch", [1, 9])
def test_boundary_channels_are_valid(naboo, inst, ch):
    naboo.queue_on(ch)
    inst.write.assert_called_once()


# ---------- get_queue parsing ----------

@pytest.mark.parametrize("raw", ["0", "", "  \n"])
def test_get_queue_empty(naboo, inst, raw):
    inst.query.return_value = raw
    assert naboo.get_queue(1) == []


def test_get_queue_pairs(naboo, inst):
    inst.query.return_value = "1,100,0,200,1,0"
    assert naboo.get_queue(4) == [(1, 100), (0, 200), (1, 0)]
    inst.query.assert_called_once_with("DIGital:QUEue? 4")


def test_get_queue_odd_number_of_values_raises(naboo, inst):
    inst.query.return_value = "1,100,0"
    with pytest.raises(ValueError, match="Unexpected queue response"):
        naboo.get_queue(1)


def test_get_queue_non_numeric_raises(naboo, inst):
    inst.query.return_value = "a,b"
    with pytest.raises(ValueError):
        naboo.get_queue(1)


# ---------- wait_until_idle ----------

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