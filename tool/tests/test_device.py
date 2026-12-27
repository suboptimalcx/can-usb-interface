"""Checks for canlink.device without hardware: a FakeBoard stands in for the serial port."""

import contextlib
import threading
import time
from types import SimpleNamespace

import pytest
import serial

from canlink import device
from canlink.device import (
    CanDevice, CanLinkError, CommandError, ConnectionLost, DeviceNotFound, DeviceTimeout, TimeUnwrapper,
)
from canlink.protocol import BusStatus, Frame, GenStatus, Info, Stats
from fake_board import INFO_LINE, FakeBoard   # tests/fake_board.py


@pytest.fixture
def board():
    return FakeBoard()


@pytest.fixture
def dev(board):
    d = CanDevice(ser=board)
    board.written.clear()          # forget the 1C/2C sent on connect
    yield d
    d.close()


# --- connect / close ---------------------------------------------------------

def test_connect_closes_both_channels(board):
    with CanDevice(ser=board):
        assert board.written == ["1C", "2C"]


def test_connect_throws_away_old_events(board):
    board.feed("1t1231AA00000001\r\n" + INFO_LINE + "\r\n")    # left over / sent on DTR
    with CanDevice(ser=board) as d:
        assert d.drain() == []


def test_connect_with_unfinished_line_on_the_board(board):
    board.write(b"1t12")                           # left over from a killed program
    board.script["1t12"] = [["\aSYNTAX"]]
    with CanDevice(ser=board) as d:
        assert board.written == ["1t12", "1C", "2C"]
        assert d.version() == "0.1.0"


def test_probe_with_unfinished_line_on_the_board(board, monkeypatch):
    board.write(b"1t12")
    board.script["1t12"] = [["\aSYNTAX"]]
    monkeypatch.setattr(device.serial, "Serial", lambda *a, **k: contextlib.nullcontext(board))
    assert device._probe("COM4", 0.5) == Info("CAN-USB-Interface", "0.1.0", 2)


def test_close_closes_channels_and_port(board, dev):
    dev.close()
    assert board.written == ["1C", "2C"]
    assert board.closed
    with pytest.raises(CanLinkError):
        dev.version()


# --- commands ----------------------------------------------------------------

def test_version_and_info(dev):
    assert dev.version() == "0.1.0"
    assert dev.info() == Info("CAN-USB-Interface", "0.1.0", 2)


def test_settings_use_bitrates(board, dev):
    dev.set_bitrate(1, 500_000)
    dev.set_data_bitrate(2, 2_000_000)
    dev.set_silent(1, True)
    dev.set_auto_retx(2, False)
    dev.open_channel(1)
    assert board.written == ["1S6", "2Y2", "1M1", "2A0", "1O"]


def test_unknown_bitrate_sends_nothing(board, dev):
    with pytest.raises(ValueError):
        dev.set_bitrate(1, 123_456)
    with pytest.raises(ValueError):
        dev.set_data_bitrate(1, 3_000_000)
    assert board.written == []


def test_error_reply_raises(board, dev):
    board.script["1O"] = [["\aOPEN"]]
    with pytest.raises(CommandError) as e:
        dev.open_channel(1)
    assert e.value.reason == "OPEN"
    assert e.value.command == "1O"


def test_no_reply_times_out(board, dev):
    board.script["1O"] = [[]]                      # board says nothing
    with pytest.raises(DeviceTimeout):
        dev.command("1O", timeout=0.05)
    assert dev.version() == "0.1.0"                # still works afterwards


# --- send ------------------------------------------------------------------------

def test_send(board, dev):
    dev.send(Frame(ch=1, id=0x123, data=b"\xDE\xAD"))
    assert board.written == ["1t1232DEAD"]


def test_send_bad_frame_sends_nothing(board, dev):
    with pytest.raises(ValueError):
        dev.send(Frame(ch=1, id=0x800))
    assert board.written == []


def test_send_retries_on_tx_full(board, dev):
    board.script["1t1230"] = [["\aTX_FULL"], ["\aTX_FULL"]]
    dev.send(Frame(ch=1, id=0x123))
    assert board.written == ["1t1230"] * 3


def test_send_gives_up(board, dev):
    board.script["1t1230"] = [["\aTX_FULL"]] * 10_000
    with pytest.raises(CommandError) as e:
        dev.send(Frame(ch=1, id=0x123), retry_timeout=0.05)
    assert e.value.reason == "TX_FULL"


def test_send_other_error_no_retry(board, dev):
    board.script["1t1230"] = [["\aCLOSED"]]
    with pytest.raises(CommandError):
        dev.send(Frame(ch=1, id=0x123))
    assert board.written == ["1t1230"]


# --- events ----------------------------------------------------------------------

def test_frames_become_events(board, dev):
    board.feed("1t1231AA00000010\r\n2d123000000020\r\n")
    a, b = dev.collect(0.1)
    assert a == Frame(ch=1, id=0x123, data=b"\xAA", time_us=0x10)
    assert b == Frame(ch=2, id=0x123, fd=True, time_us=0x20)
    assert a.pc_time is not None


def test_line_split_across_chunks(board, dev):
    board.feed("1t1231A")
    time.sleep(0.05)                               # reader sees only half a line
    board.feed("A00000010\r\n")
    assert dev.recv(1.0) == Frame(ch=1, id=0x123, data=b"\xAA", time_us=0x10)


def test_status_lines_and_bad_lines_are_events(board, dev):
    board.feed("# BUS 1 state=PASSIVE tec=128 rec=0 lec=ACK\r\ngarbage\r\n")
    ev = dev.collect(0.1)
    assert ev[0] == BusStatus(1, "PASSIVE", 128, 0, "ACK")
    assert ev[1].why == "unknown line type"


def test_status_does_not_swallow_frames(board, dev):
    board.feed("1t1231AA00000010\r\n")
    bus, stats = dev.status(1)
    assert bus == BusStatus(1, "ACTIVE", 0, 0, "NONE")
    assert stats == Stats(1, 0, 0, 0)
    ev = dev.collect(0.1)
    assert ev[0] == Frame(ch=1, id=0x123, data=b"\xAA", time_us=0x10)
    assert ev[1:] == [bus, stats]                  # E's lines are still events too


def test_timestamp_wrap_in_frames(board, dev):
    board.feed("1t1230FFFFFFF0\r\n2t123000000010\r\n")
    a, b = dev.collect(0.1)
    assert b.time_us - a.time_us == 0x20


def test_full_event_queue_counts_drops(board):
    with CanDevice(ser=board, event_queue_size=2) as d:
        board.feed("1t123000000001\r\n" * 5)
        time.sleep(0.1)
        assert len(d.drain()) == 2
        assert d.events_dropped == 3


def test_connection_lost(board, dev):
    board.fail_read = True
    board.feed("")                                 # wake the reader
    time.sleep(0.05)
    with pytest.raises(ConnectionLost):
        dev.version()
    with pytest.raises(ConnectionLost):
        dev.recv(0.2)
    dev.close()                                    # must not hang or raise


def test_write_errors_are_canlink_errors(board, dev):
    board.fail_write = serial.SerialTimeoutException("Write timeout")      # board hangs
    with pytest.raises(DeviceTimeout):
        dev.version()
    board.fail_write = serial.SerialException("WriteFile failed")          # cable pulled
    with pytest.raises(ConnectionLost):
        dev.version()


@pytest.mark.parametrize("error", [serial.SerialTimeoutException("Write timeout"),
                                   serial.SerialException("WriteFile failed"),
                                   RuntimeError("anything else")])
def test_close_always_frees_the_port(board, dev, error):
    board.fail_write = error
    with contextlib.suppress(RuntimeError):        # serial errors are ignored, a real bug is not hidden
        dev.close()
    assert board.closed
    assert not dev._thread.is_alive()


# --- timestamp unwrapping -----------------------------------------------------

def test_unwrapper():
    u = TimeUnwrapper()
    assert u.unwrap(0xFFFFFFF0) == 0xFFFFFFF0
    assert u.unwrap(0x00000010) == 0x100000010     # wrapped: +0x20
    assert u.unwrap(0xFFFFFFFF) == 0xFFFFFFFF      # slightly older frame (other channel)
    assert u.unwrap(0x00000020) == 0x100000020     # back to newest
    assert u.unwrap(0x70000000) == 0x170000000     # long quiet gap, still forward
    assert u.unwrap(0xE0000000) == 0x1E0000000
    assert u.unwrap(0x10000000) == 0x210000000     # second wrap


MIN = 60 * 1_000_000                               # µs


@pytest.mark.parametrize("quiet_min", [1, 34, 36, 40, 71, 72, 100, 143, 600])
def test_unwrapper_after_a_quiet_time(quiet_min):
    """The PC time tells how many wraps happened while no frame arrived."""
    u = TimeUnwrapper()
    assert u.unwrap(1000, 50.0) == 1000
    t = 1000 + quiet_min * MIN
    pc = 50.0 + quiet_min * 60 * 1.0001 + 0.3      # PC clock a bit off, frame delivered late
    assert u.unwrap(t & 0xFFFFFFFF, pc) == t
    assert u.unwrap((t - 200) & 0xFFFFFFFF, pc) == t - 200              # other channel, a bit older
    assert u.unwrap((t + MIN) & 0xFFFFFFFF, pc + 60) == t + MIN


def test_quiet_time_in_frames(dev):
    """Same through CanDevice: 40 quiet minutes between two frames."""
    dev._handle_line("1t1230000003E8", 100.0)
    dev._handle_line(f"1t1230{1000 + 40 * MIN:08X}", 100.0 + 40 * 60)
    a, b = dev.drain()
    assert b.time_us - a.time_us == 40 * MIN


# --- traffic generator ----------------------------------------------------------

G10 = "1Gt12380000000A000003E8"                    # t, ID 123, 8 bytes, 10 frames, 1000/s
DONE10 = "# GEN 1 state=DONE sent=10 t_start=100 t_end=9400"
OLD = "# GEN 1 state=DONE sent=99 t_start=1 t_end=2"
BUS_NO_ACK = "# BUS 1 state=PASSIVE tec=128 rec=0 lec=ACK"
STAT = "# STAT 1 hw_lost=0 ring_drop=0 tx_full=0"


def generate10(dev, **kwargs):
    return dev.generate(1, "t", 0x123, dlc=8, count=10, rate=1000, **kwargs)


def test_generate_waits_for_done(board, dev):
    threading.Timer(0.1, board.feed, [DONE10 + "\r\n"]).start()
    assert generate10(dev) == GenStatus(1, "DONE", 10, 100, 9400)
    assert board.written == [G10]


def test_generate_done_right_after_ok(board, dev):
    """A very short generation: OK and # GEN arrive together."""
    board.script[G10] = [["", DONE10]]
    assert generate10(dev, timeout=0.5).sent == 10


def test_generate_ignores_older_result(board, dev):
    """# GEN of an earlier generation, still on its way when the new one starts."""
    board.script[G10] = [[OLD, "", DONE10]]
    assert generate10(dev).sent == 10
    board.script[G10] = [[OLD, ""]]
    threading.Timer(0.1, board.feed, [DONE10 + "\r\n"]).start()
    assert generate10(dev).sent == 10


def test_generate_ignores_running_and_other_channel(board, dev):
    board.script[G10] = [["", "# GEN 1 state=RUNNING sent=3 t_start=100 t_end=0",
                          "# GEN 2 state=DONE sent=7 t_start=1 t_end=2", DONE10]]
    assert generate10(dev).sent == 10


def test_generate_without_wait(board, dev):
    assert dev.generate(1, "t", 0x123, 8, count=0, rate=10, wait=False) is None
    assert board.written == ["1Gt1238000000000000000A"]


def test_generate_endless_needs_no_wait(board, dev):
    with pytest.raises(ValueError):
        dev.generate(1, "t", 0x123, 8, count=0, rate=10)
    assert board.written == []


def test_generate_busy(board, dev):
    board.script[G10] = [["\aBUSY"]]
    with pytest.raises(CommandError) as e:
        generate10(dev)
    assert e.value.reason == "BUSY"


def test_generate_timeout_stops_the_generator(board, dev):
    stopped = "# GEN 1 state=STOPPED sent=0 t_start=100 t_end=900"
    board.script["1E"] = [[BUS_NO_ACK, STAT, "# GEN 1 state=RUNNING sent=0 t_start=100 t_end=0"],
                          [BUS_NO_ACK, STAT, stopped]]
    board.script["1G"] = [["", stopped]]
    with pytest.raises(DeviceTimeout, match="0 of 10 frames sent, bus state PASSIVE, last error ACK"):
        generate10(dev, timeout=0.05)
    assert board.written == [G10, "1E", "1G", "1E"]


def test_gen_stop_returns_the_result(board, dev):
    stopped = "# GEN 1 state=STOPPED sent=42 t_start=9000000 t_end=13150000"
    board.script["1G"] = [["", stopped]]
    board.script["1E"] = [[BUS_NO_ACK, STAT, stopped]]
    assert dev.gen_stop(1) == GenStatus(1, "STOPPED", 42, 9_000_000, 13_150_000)


def test_gen_lines_are_events(board, dev):
    board.feed(DONE10 + "\r\n")
    assert dev.collect(0.1) == [GenStatus(1, "DONE", 10, 100, 9400)]


def test_generation_time_estimate():
    """The default timeout must be longer than the slowest measured rates at 500k."""
    assert device._gen_seconds(8, 10_000, 1000) == 10
    assert device._gen_seconds(8, 3514, 0) > 1          # extended, 8 bytes: 3514 frames/s
    assert device._gen_seconds(15, 829, 0) > 1          # FD 64 bytes: 829 frames/s
    assert device._gen_seconds(15, 829, 5000) > 1       # the bus cannot keep up with the rate


# --- finding the boards -----------------------------------------------------------

@pytest.fixture
def ports(monkeypatch):
    """Three COM ports: the generator, another Nucleo, the reader board."""
    names = {"COM3": "Something-Else", "COM4": "CAN-Generator", "COM5": "CAN-USB-Interface"}
    pids = {"COM3": 0x374E, "COM4": 0x374E, "COM5": 0x5740}
    monkeypatch.setattr(device.list_ports, "comports", lambda: [
        SimpleNamespace(device=d, vid=0x0483, pid=pid, serial_number="SN" + d) for d, pid in pids.items()])
    monkeypatch.setattr(device, "_probe", lambda port, timeout: Info(names[port], "0.1.0", 2))
    monkeypatch.setattr(CanDevice, "__init__", lambda self, port, **kwargs: setattr(self, "port", port))
    return names


def test_find_picks_the_right_board(ports):
    assert CanDevice.find().port == "COM5"
    assert CanDevice.find_generator().port == "COM4"
    assert [d.port for d in CanDevice.list_devices()] == ["COM5"]


def test_find_generator_not_there(ports):
    ports["COM4"] = "Something-Else"
    with pytest.raises(DeviceNotFound):
        CanDevice.find_generator()
