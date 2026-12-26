"""Checks for canlink.protocol. No hardware needed. Examples from docs/protocol.md."""

import pytest

from canlink.protocol import (
    BusStatus, Error, Frame, GenStatus, Info, Ok, ParseError, Stats, Version,
    cmd_auto_retx, cmd_bitrate, cmd_close, cmd_data_bitrate, cmd_gen, cmd_gen_stop, cmd_info, cmd_open,
    cmd_silent, cmd_status, cmd_version, dlc_to_len, frame_to_command, len_to_dlc,
    parse_line,
)

DATA64 = bytes(range(64))
HEX64 = DATA64.hex().upper()


# --- DLC table --------------------------------------------------------------

def test_dlc_table():
    assert [dlc_to_len(d) for d in range(16)] == [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
    assert len_to_dlc(8) == 8
    assert len_to_dlc(12) == 9
    assert len_to_dlc(64) == 15
    with pytest.raises(ValueError):
        len_to_dlc(13)


# --- Parsing frames (examples from protocol.md section 3) -------------------

def test_parse_classic():
    assert parse_line("1t1238DEADBEEF001122330012D687") == Frame(
        ch=1, id=0x123, data=bytes.fromhex("DEADBEEF00112233"), time_us=0x0012D687)


def test_parse_extended():
    assert parse_line("2T18FF50E5401020304000F4240") == Frame(
        ch=2, id=0x18FF50E5, data=b"\x01\x02\x03\x04", ext=True, time_us=0x000F4240)


def test_parse_remote_keeps_dlc():
    f = parse_line("1r12380012D700")
    assert f == Frame(ch=1, id=0x123, rtr=True, dlc=8, time_us=0x0012D700)
    assert f.data == b""
    assert f.get_dlc() == 8


def test_parse_fd_brs_64():
    assert parse_line("2b123F" + HEX64 + "0012E001") == Frame(
        ch=2, id=0x123, data=DATA64, fd=True, brs=True, time_us=0x0012E001)


def test_parse_fd_esi():
    f = parse_line("2b123F" + HEX64 + "0012E3A0E")
    assert f.esi is True
    assert f.time_us == 0x0012E3A0


def test_parse_fd_no_brs_12_bytes():
    f = parse_line("1d1239" + "AA" * 12 + "00000001")
    assert f == Frame(ch=1, id=0x123, data=b"\xAA" * 12, fd=True, time_us=1)


def test_parse_classic_dlc_over_8_means_8_bytes():
    f = parse_line("1t123F" + "11" * 8 + "00000000")
    assert f.data == b"\x11" * 8
    assert f.get_dlc() == 8


def test_parse_lowercase_hex_and_line_ending():
    f = parse_line("1t1232beef0000abcd\r\n")
    assert f == Frame(ch=1, id=0x123, data=b"\xBE\xEF", time_us=0xABCD)


def test_parse_empty_classic():
    assert parse_line("1t123000000010") == Frame(ch=1, id=0x123, time_us=0x10)


@pytest.mark.parametrize("line", [
    "1",                                   # too short
    "1x1238DEADBEEF001122330012D687",      # unknown type letter
    "1t12G8DEADBEEF001122330012D687",      # bad hex in id
    "1t1238DEADBEEF0011223",               # data cut short, no timestamp
    "1t1238DEADBEEF00112233",              # no timestamp (command format)
    "1t1238DEADBEEF001122330012D6",        # timestamp too short
    "1t1238DEADBEEF001122330012D687X",     # junk after timestamp
    "1t1238DEADBEEF001122330012D687EE",    # two E
    "1t8001AA00000000",                    # standard id > 7FF
    "1T200000001AA00000000",               # extended id > 1FFFFFFF
    "1t1232B_EF00000000",                  # '_' is not hex (int() would accept it)
    "1t123200x100000000",                  # '0x' is not hex
])
def test_parse_bad_frames(line):
    assert isinstance(parse_line(line), ParseError)


# --- Replies and status lines -----------------------------------------------

def test_parse_ok():
    assert parse_line("") == Ok()
    assert parse_line("\r\n") == Ok()


def test_parse_error():
    assert parse_line("\aTX_FULL") == Error("TX_FULL")
    assert isinstance(parse_line("\a"), ParseError)


def test_parse_version():
    assert parse_line("V0.1.0") == Version("0.1.0")


def test_parse_info():
    assert parse_line("# INFO name=CAN-USB-Interface fw=0.1.0 ch=2") == Info("CAN-USB-Interface", "0.1.0", 2)


def test_parse_bus():
    assert parse_line("# BUS 1 state=BUSOFF tec=255 rec=0 lec=ACK") == BusStatus(1, "BUSOFF", 255, 0, "ACK")


def test_parse_stat():
    assert parse_line("# STAT 2 hw_lost=0 ring_drop=12 tx_full=3") == Stats(2, 0, 12, 3)


def test_parse_status_extra_key_ignored():
    assert parse_line("# STAT 1 hw_lost=1 ring_drop=2 tx_full=3 new=9") == Stats(1, 1, 2, 3)


@pytest.mark.parametrize("line", [
    "hello",                                  # unknown first character
    "3t1238DEADBEEF001122330012D687",         # channel 3 -> unknown line type
    "# FOO 1 a=1",                            # unknown status type
    "# BUS 1 state=ACTIVE",                   # missing keys
    "# BUS 3 state=ACTIVE tec=0 rec=0 lec=NONE",  # bad channel
    "# STAT 1 hw_lost=x ring_drop=0 tx_full=0",   # not a number
    "# INFO name",                            # not key=value
    "#",                                      # nothing
])
def test_parse_bad_lines(line):
    assert isinstance(parse_line(line), ParseError)


# --- Building send commands -------------------------------------------------

def test_cmd_classic():
    f = Frame(ch=1, id=0x123, data=bytes.fromhex("DEADBEEF00112233"))
    assert frame_to_command(f) == "1t1238DEADBEEF00112233"


def test_cmd_extended():
    f = Frame(ch=2, id=0x18FF50E5, data=b"\x01\x02\x03\x04", ext=True)
    assert frame_to_command(f) == "2T18FF50E5401020304"


def test_cmd_extended_small_id_is_padded():
    assert frame_to_command(Frame(ch=1, id=0x5, ext=True)) == "1T000000050"


def test_cmd_remote():
    assert frame_to_command(Frame(ch=1, id=0x123, rtr=True, dlc=8)) == "1r1238"
    assert frame_to_command(Frame(ch=1, id=0x123, rtr=True)) == "1r1230"   # dlc None -> 0


def test_cmd_fd():
    assert frame_to_command(Frame(ch=2, id=0x123, data=DATA64, fd=True, brs=True)) == "2b123F" + HEX64
    assert frame_to_command(Frame(ch=2, id=0x123, data=b"\x00" * 12, fd=True)) == "2d1239" + "00" * 12


def test_cmd_ignores_time_and_esi():
    f = Frame(ch=1, id=0x1, data=b"\x01", esi=True, time_us=1234)
    assert frame_to_command(f) == "1t001101"


@pytest.mark.parametrize("frame", [
    Frame(ch=3, id=0x123),                                    # bad channel
    Frame(ch=1, id=0x800),                                    # std id too big
    Frame(ch=1, id=0x20000000, ext=True),                     # ext id too big
    Frame(ch=1, id=-1),                                       # negative id
    Frame(ch=1, id=0x123, data=bytes(9)),                     # classic > 8 bytes
    Frame(ch=1, id=0x123, data=bytes(13), fd=True),           # no FD DLC for 13
    Frame(ch=1, id=0x123, data=bytes(65), fd=True),           # too long
    Frame(ch=1, id=0x123, rtr=True, fd=True),                 # FD remote
    Frame(ch=1, id=0x123, data=b"\x01", rtr=True),            # remote with data
    Frame(ch=1, id=0x123, rtr=True, dlc=9),                   # remote dlc > 8
    Frame(ch=1, id=0x123, data=b"\x01", brs=True),            # BRS without FD
    Frame(ch=1, id=0x123, data=b"\x01\x02", dlc=3),           # dlc does not match data
])
def test_cmd_bad_frames(frame):
    with pytest.raises(ValueError):
        frame_to_command(frame)


# --- Round trip: frame -> command -> (+ timestamp, as the board would send) -> frame

@pytest.mark.parametrize("frame", [
    Frame(ch=1, id=0x123, data=bytes.fromhex("DEADBEEF00112233")),
    Frame(ch=2, id=0x1FFFFFFF, data=b"\xFF", ext=True),
    Frame(ch=1, id=0x000),
    Frame(ch=1, id=0x7FF, rtr=True, dlc=4),
    Frame(ch=2, id=0x18FF50E5, rtr=True, ext=True, dlc=0),
    Frame(ch=1, id=0x456, data=bytes(20), fd=True),
    Frame(ch=2, id=0x123, data=DATA64, fd=True, brs=True),
])
def test_round_trip(frame):
    line = frame_to_command(frame) + "DEADBEEF"
    frame.time_us = 0xDEADBEEF
    assert parse_line(line) == frame


# --- Other commands ---------------------------------------------------------

def test_simple_commands():
    assert cmd_open(1) == "1O"
    assert cmd_close(2) == "2C"
    assert cmd_status(1) == "1E"
    assert cmd_bitrate(1, 6) == "1S6"
    assert cmd_data_bitrate(2, 2) == "2Y2"
    assert cmd_silent(1, True) == "1M1"
    assert cmd_silent(1, False) == "1M0"
    assert cmd_auto_retx(2, False) == "2A0"
    assert cmd_auto_retx(2, True) == "2A1"
    assert cmd_version() == "V"
    assert cmd_info() == "I"


def test_bitrate_tables():
    from canlink.protocol import DATA_BITRATE_CODES, NOMINAL_BITRATE_CODES
    assert cmd_bitrate(1, NOMINAL_BITRATE_CODES[500_000]) == "1S6"
    assert cmd_data_bitrate(1, DATA_BITRATE_CODES[2_000_000]) == "1Y2"
    assert cmd_data_bitrate(1, DATA_BITRATE_CODES[5_000_000]) == "1Y5"


def test_commands_check_values():
    with pytest.raises(ValueError):
        cmd_open(0)
    with pytest.raises(ValueError):
        cmd_bitrate(1, 9)
    with pytest.raises(ValueError):
        cmd_data_bitrate(1, 10)


# --- Generator (protocol.md section 9) --------------------------------------

def test_parse_gen():
    st = parse_line("# GEN 1 state=DONE sent=100000 t_start=5000000 t_end=105000280")
    assert st == GenStatus(1, "DONE", 100_000, 5_000_000, 105_000_280)
    assert st.duration_us == 100_000_280


def test_gen_duration():
    assert GenStatus(1, "STOPPED", 5, 0xFFFFFFF0, 0x10).duration_us == 0x20    # clock wrapped
    assert GenStatus(1, "RUNNING", 5, 1000, 0).duration_us is None
    assert GenStatus(1, "IDLE", 0, 0, 0).duration_us is None


@pytest.mark.parametrize("line", [
    "# GEN state=DONE sent=1 t_start=0 t_end=1",       # no channel
    "# GEN 1 state=DONE sent=1 t_start=0",             # t_end missing
    "# GEN 1 state=DONE sent=x t_start=0 t_end=1",     # not a number
])
def test_parse_bad_gen(line):
    assert isinstance(parse_line(line), ParseError)


def test_cmd_gen():
    assert cmd_gen(1, "d", 0x123, 15, 100_000, 1000) == "1Gd123F000186A0000003E8"   # spec example
    assert cmd_gen(1, "t", 0x123, 8, 10, 10) == "1Gt12380000000A0000000A"           # spec example
    assert cmd_gen(2, "T", 0x123, 4, 0, 0) == "2GT0000012340000000000000000"
    assert cmd_gen_stop(1) == "1G"


@pytest.mark.parametrize("args", [
    (3, "t", 0x123, 8, 1, 1),             # channel
    (1, "r", 0x123, 8, 1, 1),             # remote frames cannot carry a sequence number
    (1, "", 0x123, 8, 1, 1),
    (1, "tT", 0x123, 8, 1, 1),
    (1, "t", 0x800, 8, 1, 1),             # standard ID too big
    (1, "T", 0x20000000, 8, 1, 1),        # extended ID too big
    (1, "t", 0x123, 3, 1, 1),             # no room for the sequence number
    (1, "t", 0x123, 9, 1, 1),             # classic: at most 8
    (1, "d", 0x123, 16, 1, 1),
    (1, "t", 0x123, 8, -1, 1),
    (1, "t", 0x123, 8, 1, 2**32),
])
def test_cmd_gen_bad_values(args):
    with pytest.raises(ValueError):
        cmd_gen(*args)
