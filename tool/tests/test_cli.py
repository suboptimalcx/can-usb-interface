"""Checks for canlink.cli without hardware (FakeBoard stands in for the board)."""

import argparse
import csv
import signal

import pytest

from canlink import cli
from canlink.device import CanDevice, DeviceNotFound
from canlink.protocol import BusStatus, Frame, Stats
from fake_board import FakeBoard   # tests/fake_board.py


# --- small parsers -------------------------------------------------------------

@pytest.mark.parametrize("text, value", [
    ("500k", 500_000), ("500K", 500_000), ("2M", 2_000_000), ("1m", 1_000_000),
    ("125000", 125_000), ("1.5k", 1_500),
])
def test_parse_bitrate(text, value):
    assert cli.parse_bitrate(text) == value


@pytest.mark.parametrize("text", ["", "fast", "0", "-500k", "0.5"])
def test_parse_bitrate_bad(text):
    with pytest.raises(argparse.ArgumentTypeError):
        cli.parse_bitrate(text)


def test_parse_channels():
    assert cli.parse_channels("1,2") == [1, 2]
    assert cli.parse_channels("2") == [2]
    assert cli.parse_channels("2,1,2") == [1, 2]
    for bad in ("3", "1,3", "x", ""):
        with pytest.raises(argparse.ArgumentTypeError):
            cli.parse_channels(bad)


# --- cansend syntax --------------------------------------------------------------

@pytest.mark.parametrize("text, frame", [
    ("123#DEADBEEF", Frame(2, 0x123, bytes.fromhex("DEADBEEF"))),
    ("123#", Frame(2, 0x123)),
    ("123#de.ad.be.ef", Frame(2, 0x123, bytes.fromhex("DEADBEEF"))),
    ("18FF50E5#1122", Frame(2, 0x18FF50E5, b"\x11\x22", ext=True)),
    ("00000005#", Frame(2, 0x5, ext=True)),
    ("123#R", Frame(2, 0x123, rtr=True, dlc=0)),
    ("123#R5", Frame(2, 0x123, rtr=True, dlc=5)),
    ("18FF50E5#R8", Frame(2, 0x18FF50E5, ext=True, rtr=True, dlc=8)),
    ("123##1DEADBEEF", Frame(2, 0x123, bytes.fromhex("DEADBEEF"), fd=True, brs=True)),
    ("123##0", Frame(2, 0x123, fd=True)),
    ("123##5AA", Frame(2, 0x123, b"\xAA", fd=True, brs=True)),       # 4 = FDF flag, allowed
    ("123##1" + "00" * 64, Frame(2, 0x123, bytes(64), fd=True, brs=True)),
])
def test_parse_cansend(text, frame):
    assert cli.parse_cansend(2, text) == frame


@pytest.mark.parametrize("text", [
    "123",                  # no '#'
    "12#00",                # ID length 2
    "1234#00",              # ID length 4
    "12G#00",               # bad hex in ID
    "800#00",               # standard ID too big
    "20000000#00",          # extended ID too big
    "123#ABC",              # odd number of hex digits
    "123#XY",               # not hex
    "123#000102030405060708",   # 9 bytes classic
    "123#R9",               # remote DLC > 8
    "123#R12",              # two digits
    "123##",                # FD without flags
    "123##2AA",             # ESI flag
    "123##8AA",             # unknown flag
    "123##1" + "00" * 13,   # no FD DLC for 13 bytes
])
def test_parse_cansend_bad(text):
    with pytest.raises(ValueError):
        cli.parse_cansend(1, text)


# --- output formatting ------------------------------------------------------------

def test_format_frame_classic():
    f = Frame(2, 0x123, bytes.fromhex("DEADBEEF00112233"), time_us=1_500_000)
    assert cli.format_frame(f, 1_000_000) == "    0.500000  CAN2  123       [8]  DE AD BE EF 00 11 22 33"


def test_format_frame_fd_ext():
    f = Frame(1, 0x18FF50E5, bytes(12), ext=True, fd=True, brs=True, esi=True, time_us=10)
    assert cli.format_frame(f, 10) == (
        "    0.000000  CAN1  18FF50E5  [12] 00 00 00 00 00 00 00 00 00 00 00 00   FD BRS ESI")


def test_format_frame_remote():
    f = Frame(2, 0x7FF, rtr=True, dlc=6, time_us=0)
    assert cli.format_frame(f, 0) == "    0.000000  CAN2  7FF       [6]  remote request"


def test_format_status():
    assert cli.format_status(BusStatus(1, "PASSIVE", 128, 0, "ACK")) == \
        "#  CAN1  PASSIVE  tec=128 rec=0  last error: ACK"
    assert "ring_drop=12" in cli.format_status(Stats(2, 0, 12, 0))


def test_csv_row():
    f = Frame(2, 0x18FF50E5, b"\x01\x02", ext=True, fd=True, brs=True, time_us=1234, pc_time=5.5)
    assert cli.csv_row(f) == [1234, "5.500000", 2, "18FF50E5", 1, 0, 1, 1, 0, 2, "0102"]
    r = Frame(1, 0x123, rtr=True, dlc=8, time_us=1)
    assert cli.csv_row(r)[9:] == [8, ""]


# --- whole commands against the FakeBoard -------------------------------------------

@pytest.fixture
def board(monkeypatch):
    b = FakeBoard()
    monkeypatch.setattr(cli, "open_device", lambda args: CanDevice(ser=b))
    monkeypatch.setattr(cli, "SEND_SETTLE", 0)
    return b


def test_send(board, capsys):
    assert cli.main(["send", "2", "123#DEADBEEF"]) == 0
    w = board.written
    assert w.index("2O") < w.index("2t1234DEADBEEF") < w.index("2E")
    assert w[-2:] == ["1C", "2C"]                       # closed on exit
    assert "sent 1 frame(s) on CAN2" in capsys.readouterr().out


def test_send_settings_and_repeat(board):
    assert cli.main(["send", "1", "123##1AA", "-n", "3", "-b", "500k", "-d", "2M"]) == 0
    w = board.written
    assert w.index("1S6") < w.index("1Y2") < w.index("1O")
    assert w.count("1b1231AA") == 3


def test_send_interval(board):
    import time
    t = time.perf_counter()
    assert cli.main(["send", "1", "123#", "-n", "4", "-i", "20"]) == 0
    assert time.perf_counter() - t >= 0.06              # 3 gaps of 20 ms


def test_send_bad_frame_never_connects(board, capsys):
    assert cli.main(["send", "1", "123#XYZ"]) == 1
    assert board.written == []
    assert "error:" in capsys.readouterr().err


def test_send_no_ack_warning(board, capsys):
    board.script["2E"] = [["# BUS 2 state=PASSIVE tec=128 rec=0 lec=ACK",
                           "# STAT 2 hw_lost=0 ring_drop=0 tx_full=0"]]
    assert cli.main(["send", "2", "123#"]) == 0
    out = capsys.readouterr()
    assert "PASSIVE" in out.out
    assert "no ACK" in out.err


def test_send_clean_prints_no_status(board, capsys):
    assert cli.main(["send", "2", "123#"]) == 0
    assert "#  CAN2" not in capsys.readouterr().out


def test_send_shows_bus_events_during_sending(board, capsys):
    # bus-off + recovery while sending: the final status alone looks clean (tec 0)
    board.script["2t1230"] = [["# BUS 2 state=BUSOFF tec=248 rec=0 lec=BIT0",
                               "# BUS 2 state=ACTIVE tec=0 rec=0 lec=NONE", ""]]
    assert cli.main(["send", "2", "123#"]) == 0
    out = capsys.readouterr().out
    assert "BUSOFF" in out and "(during sending)" in out
    assert "(now)" in out


def test_send_shows_nonzero_tec(board, capsys):
    # one failed try, then delivered by retransmission: ACTIVE, lec NONE, but tec 7
    board.script["2E"] = [["# BUS 2 state=ACTIVE tec=7 rec=0 lec=NONE",
                           "# STAT 2 hw_lost=0 ring_drop=0 tx_full=0"]]
    assert cli.main(["send", "2", "123#"]) == 0
    assert "tec=7" in capsys.readouterr().out


def test_board_error_gives_exit_1(board, capsys):
    board.script["1O"] = [["\aHW_FAIL"]]
    assert cli.main(["send", "1", "123#"]) == 1
    assert "HW_FAIL" in capsys.readouterr().err


def test_bad_repeat(board):
    assert cli.main(["send", "1", "123#", "-n", "0"]) == 2


def test_status(board, capsys):
    assert cli.main(["status"]) == 0
    out = capsys.readouterr().out
    assert "fw=0.1.0" in out
    assert "#  CAN1  ACTIVE" in out and "#  CAN2  ACTIVE" in out


def test_list_none(monkeypatch, capsys):
    monkeypatch.setattr(CanDevice, "list_devices", staticmethod(lambda: []))
    assert cli.main(["list"]) == 1
    assert "no board found" in capsys.readouterr().err


def test_read_prints_and_logs(board, capsys, tmp_path):
    # When CAN2 is opened, the fake board answers OK and then "receives" two frames.
    board.script["2O"] = [["", "2t1231AA00000010", "2b123000000020"]]
    log = tmp_path / "x.csv"
    assert cli.main(["read", "-c", "2", "--silent", "--log", str(log), "-t", "0.3"]) == 0
    assert "2M1" in board.written                      # --silent
    out = capsys.readouterr()
    lines = out.out.splitlines()
    assert lines[0] == "    0.000000  CAN2  123       [1]  AA"
    assert lines[1] == "    0.000016  CAN2  123       [0]     FD BRS"
    assert "CAN2: 2 frames" in out.err
    rows = list(csv.reader(log.open()))
    assert rows[0] == cli.CSV_HEADER
    assert rows[1][2:] == ["2", "123", "0", "0", "0", "0", "0", "1", "AA"]
    assert len(rows) == 3


def test_read_summary_mode(board, capsys):
    board.script["1O"] = [["", "1t1231AA00000010"]]
    assert cli.main(["read", "-c", "1", "--summary", "-t", "1.2"]) == 0
    out = capsys.readouterr()
    assert "CAN1" in out.out and "fr/s" in out.out
    assert "[1]" not in out.out                         # no frame lines


def test_read_losses_are_differences(board, capsys):
    # Board totals 5 at the start and 8 at the end -> 3 lost during this run.
    board.script["1E"] = [["# BUS 1 state=ACTIVE tec=0 rec=0 lec=NONE", "# STAT 1 hw_lost=1 ring_drop=5 tx_full=0"],
                          ["# BUS 1 state=ACTIVE tec=0 rec=0 lec=NONE", "# STAT 1 hw_lost=1 ring_drop=8 tx_full=0"]]
    assert cli.main(["read", "-c", "1", "-t", "0.1"]) == 0
    assert "ring_drop=3  hw FIFO overflows=0" in capsys.readouterr().err


def test_read_skips_printing_when_console_too_slow(board, capsys, monkeypatch):
    monkeypatch.setattr(cli, "MAX_SHOWN_PER_BATCH", 2)
    board.script["1O"] = [["", *[f"1t1230{i:08X}" for i in range(1, 6)]]]
    assert cli.main(["read", "-c", "1", "-t", "0.3"]) == 0
    out = capsys.readouterr()
    assert "3 frames not shown" in out.out
    assert "CAN1: 5 frames" in out.err                  # still all counted


# --- silent mode is remembered by the board ---------------------------------------------

def test_send_switches_silent_off(board):
    assert cli.main(["send", "1", "123#"]) == 0
    w = board.written
    assert w.index("1M0") < w.index("1O")


@pytest.mark.parametrize("command", ["read", "monitor"])
def test_silent_is_switched_off_at_the_end(board, command):
    if command == "monitor":
        pytest.importorskip("rich")
    assert cli.main([command, "-c", "1", "--silent", "-t", "0.1"]) == 0
    w = board.written[2:]                               # without the 1C/2C of connecting
    assert w.index("1M1") < w.index("1O") < w.index("1C") < w.index("1M0")


# --- stopping must not lose frames ------------------------------------------------------

def test_read_keeps_frames_that_arrive_while_closing(board, capsys, tmp_path):
    # The board still sends what is in its ring buffer after it answered the close command.
    board.script["1C"] = [[""], ["1t1231AA00000010", "", "1t1231BB00000020"]]    # [0] = connecting
    log = tmp_path / "x.csv"
    assert cli.main(["read", "-c", "1", "--log", str(log), "-t", "0.1"]) == 0
    assert "CAN1: 2 frames" in capsys.readouterr().err
    assert [r[-1] for r in csv.reader(log.open())][1:] == ["AA", "BB"]


def test_read_ctrl_c_keeps_waiting_frames(board, capsys, tmp_path, monkeypatch):
    # Ctrl+C while a batch is being handled, with more frames already waiting behind it.
    board.script["1O"] = [["", *[f"1t1231{i:02X}{i:08X}" for i in range(50)]]]
    real, calls = cli.format_frame, []

    def slow_format(f, t0):
        calls.append(f)
        if len(calls) == 1:
            board.feed("".join(f"1t1231{i:02X}{i:08X}\r\n" for i in range(50, 100)))
            signal.raise_signal(signal.SIGINT)
        return real(f, t0)

    monkeypatch.setattr(cli, "format_frame", slow_format)
    log = tmp_path / "x.csv"
    assert cli.main(["read", "-c", "1", "--log", str(log), "-t", "5"]) == 0
    assert "CAN1: 100 frames" in capsys.readouterr().err
    assert [int(r[-1], 16) for r in csv.reader(log.open()) if r[0] != "time_us"] == list(range(100))
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler       # Ctrl+C is back to normal


def test_monitor_counts_frames_that_arrive_while_closing(board, capsys):
    pytest.importorskip("rich")
    board.script["1C"] = [[""], ["1t1231AA00000010", "", "1t1231BB00000020"]]
    assert cli.main(["monitor", "-c", "1", "-t", "0.1"]) == 0
    assert "CAN1: 2 frames" in capsys.readouterr().err


# --- an old log must survive a failed start ---------------------------------------------

def test_read_keeps_old_log_without_board(monkeypatch, tmp_path):
    def no_board(args):
        raise DeviceNotFound("no CAN-USB board found")
    monkeypatch.setattr(cli, "open_device", no_board)
    log = tmp_path / "x.csv"
    log.write_text("old capture")
    assert cli.main(["read", "--log", str(log)]) == 1
    assert log.read_text() == "old capture"


def test_read_keeps_old_log_if_channel_does_not_open(board, tmp_path):
    board.script["1O"] = [["\aHW_FAIL"]]
    log = tmp_path / "x.csv"
    log.write_text("old capture")
    assert cli.main(["read", "-c", "1", "--log", str(log)]) == 1
    assert log.read_text() == "old capture"
