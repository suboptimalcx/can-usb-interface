"""Checks for canlink.device without hardware: a FakeBoard stands in for the serial port."""

import threading
import time

import pytest
import serial

from canlink.device import (
    CanDevice, CanLinkError, CommandError, ConnectionLost, DeviceTimeout, TimeUnwrapper,
)
from canlink.protocol import BusStatus, Frame, Info, Stats

INFO_LINE = "# INFO name=CAN-USB-Interface fw=0.1.0 ch=2"


class FakeBoard:
    """Behaves like an open serial.Serial connected to the board.

    write() records each command line and puts the board's answer into the read
    buffer. Default answers: V -> version, I -> # INFO, <ch>E -> # BUS + # STAT,
    anything else -> OK. `script[line]` overrides that: a list of answers (each a list
    of lines), used one per call; when used up, the default answer is back.
    """

    def __init__(self):
        self.written = []
        self.script = {}
        self.fail_read = False
        self.closed = False
        self._rx = bytearray()
        self._cond = threading.Condition()

    # --- serial.Serial interface used by CanDevice ---
    @property
    def in_waiting(self):
        return len(self._rx)

    def read(self, n):
        with self._cond:
            if self.fail_read:
                raise serial.SerialException("cable pulled")
            if not self._rx:
                self._cond.wait(0.01)
            data = bytes(self._rx[:n])
            del self._rx[:n]
            return data

    def write(self, data):
        for line in data.decode("ascii").split("\r"):
            if line:
                self.written.append(line)
                for answer in self._answer(line):
                    self.feed(answer + "\r\n")

    def reset_input_buffer(self):
        with self._cond:
            self._rx.clear()

    def close(self):
        self.closed = True

    # --- test helpers ---
    def feed(self, text):
        """Bytes the board 'sends' to the PC."""
        with self._cond:
            self._rx += text.encode("ascii")
            self._cond.notify_all()

    def _answer(self, line):
        if self.script.get(line):
            return self.script[line].pop(0)
        if line == "V":
            return ["V0.1.0"]
        if line == "I":
            return [INFO_LINE]
        if line in ("1E", "2E"):
            ch = line[0]
            return [f"# BUS {ch} state=ACTIVE tec=0 rec=0 lec=NONE",
                    f"# STAT {ch} hw_lost=0 ring_drop=0 tx_full=0"]
        return [""]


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
