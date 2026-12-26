"""Text protocol of the CAN-USB interface, PC side (spec: docs/protocol.md).

PURE: no serial port here. This module only converts ONE text line <-> Python
objects. It mirrors the firmware's protocol.c.

    parse_line("1t1238DEADBEEF001122330012D687")  -> Frame(...)
    frame_to_command(Frame(1, 0x123, b"..."))     -> "1t1238..."
"""

from __future__ import annotations

from dataclasses import dataclass, field

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

CHANNELS = (1, 2)
MAX_STD_ID = 0x7FF
MAX_EXT_ID = 0x1FFFFFFF

# DLC code 0..15 -> number of data bytes (same table as frame.h / FDCAN hardware).
DLC_TO_LEN = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)

# Nominal bit rate (bit/s) -> S code. The board currently supports only S6.
NOMINAL_BITRATE_CODES = {
    10_000: 0, 20_000: 1, 50_000: 2, 100_000: 3, 125_000: 4,
    250_000: 5, 500_000: 6, 750_000: 7, 1_000_000: 8,
}

# FD data bit rate (bit/s) -> Y code (CANable 2.0 style: the digit is the Mbit/s).
# The board currently supports only Y2.
DATA_BITRATE_CODES = {2_000_000: 2, 5_000_000: 5}

_HEX_CHARS = "0123456789ABCDEFabcdef"


# ---------------------------------------------------------------------------
# DLC helpers
# ---------------------------------------------------------------------------

def dlc_to_len(dlc: int) -> int:
    """DLC code 0..15 -> number of data bytes."""
    return DLC_TO_LEN[dlc]


def len_to_dlc(n: int) -> int:
    """Number of data bytes -> DLC code. ValueError if no DLC has that length (e.g. 13)."""
    try:
        return DLC_TO_LEN.index(n)
    except ValueError:
        raise ValueError(f"no DLC for {n} data bytes") from None


# ---------------------------------------------------------------------------
# Objects that parse_line() returns
# ---------------------------------------------------------------------------

@dataclass(slots=True)
class Frame:
    """One CAN / CAN FD frame (received from the board, or to be sent).

    dlc is only needed for REMOTE frames (they carry a DLC but no data).
    For data frames leave it None: the DLC follows from len(data).
    time_us = board timestamp (µs, 32-bit, wraps). pc_time = PC clock when the
    line arrived (set by device.py; ignored when comparing frames).
    """
    ch: int
    id: int
    data: bytes = b""
    ext: bool = False
    rtr: bool = False
    fd: bool = False
    brs: bool = False
    esi: bool = False
    dlc: int | None = None
    time_us: int | None = None
    pc_time: float | None = field(default=None, compare=False)

    def get_dlc(self) -> int:
        """The DLC code that goes on the wire."""
        if self.rtr:
            return 0 if self.dlc is None else self.dlc
        return len_to_dlc(len(self.data))


@dataclass(slots=True)
class Ok:
    """Empty line: the command worked."""


@dataclass(slots=True)
class Error:
    """'\\a<REASON>' line, e.g. reason='TX_FULL'."""
    reason: str


@dataclass(slots=True)
class Version:
    """'V0.1.0' line -> text='0.1.0'."""
    text: str


@dataclass(slots=True)
class Info:
    """'# INFO name=... fw=... ch=2' line."""
    name: str
    fw: str
    ch: int


@dataclass(slots=True)
class BusStatus:
    """'# BUS <ch> state=... tec=... rec=... lec=...' line.
    state: ACTIVE WARNING PASSIVE BUSOFF CLOSED. lec: NONE STUFF FORM ACK BIT0 BIT1 CRC."""
    ch: int
    state: str
    tec: int
    rec: int
    lec: str


@dataclass(slots=True)
class Stats:
    """'# STAT <ch> hw_lost=... ring_drop=... tx_full=...' line. Totals since power-up."""
    ch: int
    hw_lost: int
    ring_drop: int
    tx_full: int


@dataclass(slots=True)
class GenStatus:
    """'# GEN <ch> state=... sent=... t_start=... t_end=...' line (Nucleo generator only).
    state: IDLE RUNNING DONE STOPPED. Times: µs of the Nucleo's own clock, not
    comparable with the reader board's timestamps. t_end is 0 while running."""
    ch: int
    state: str
    sent: int
    t_start: int
    t_end: int

    @property
    def duration_us(self) -> int | None:
        """Length of the finished generation in µs, None if there is none.
        Right even if the 32-bit clock wrapped once, so for runs up to ~71 min."""
        if self.state not in ("DONE", "STOPPED"):
            return None
        return (self.t_end - self.t_start) & 0xFFFFFFFF


@dataclass(slots=True)
class ParseError:
    """Returned (NOT raised) for a line we could not understand.
    Returned instead of raised so one bad line can never stop the reader thread."""
    line: str
    why: str


Message = Frame | Ok | Error | Version | Info | BusStatus | Stats | GenStatus | ParseError


# ---------------------------------------------------------------------------
# Parsing: one line from the board -> object
# ---------------------------------------------------------------------------

def parse_line(line: str) -> Message:
    """Turn one line from the board (with or without the trailing \\r\\n) into an object."""
    line = line.rstrip("\r\n")
    if not line:
        return Ok()
    first = line[0]
    if first == "1" or first == "2":
        return _parse_frame(line)
    if first == "#":
        return _parse_status(line)
    if first == "\a":
        if len(line) == 1:
            return ParseError(line, "error reply without reason")
        return Error(line[1:])
    if first == "V":
        return Version(line[1:])
    return ParseError(line, "unknown line type")


def _is_hex(s: str) -> bool:
    """True if s is non-empty and only hex digits. (int(s, 16) alone would also
    accept '0x1F', ' 1F' or '1_F'.)"""
    return s != "" and not s.strip(_HEX_CHARS)


def _parse_frame(line: str) -> Frame | ParseError:
    """'<ch><type><id><dlc><data><time 8 hex>[E]' -> Frame."""
    if len(line) < 2:
        return ParseError(line, "frame too short")
    letter = line[1]
    kind = letter.lower()
    if kind not in "trdb":
        return ParseError(line, f"unknown frame type {letter!r}")
    ext = letter.isupper()
    rtr = kind == "r"
    fd = kind in "db"

    # ID and DLC
    id_end = 2 + (8 if ext else 3)
    id_hex = line[2:id_end]
    dlc_hex = line[id_end:id_end + 1]
    if len(id_hex) != id_end - 2 or not _is_hex(id_hex) or not _is_hex(dlc_hex):
        return ParseError(line, "bad id or dlc")
    can_id = int(id_hex, 16)
    if can_id > (MAX_EXT_ID if ext else MAX_STD_ID):
        return ParseError(line, "id out of range")
    dlc = int(dlc_hex, 16)

    # Data: none for remote frames; a classic DLC 9..15 means 8 bytes.
    if rtr:
        n_bytes = 0
    elif fd:
        n_bytes = DLC_TO_LEN[dlc]
    else:
        n_bytes = min(dlc, 8)
    data_start = id_end + 1
    data_end = data_start + 2 * n_bytes
    data_hex = line[data_start:data_end]
    if n_bytes and (len(data_hex) != 2 * n_bytes or not _is_hex(data_hex)):
        return ParseError(line, "bad data")

    # Timestamp (8 hex) + optional 'E' (ESI)
    rest = line[data_end:]
    esi = False
    if len(rest) == 9 and rest[8] == "E":
        esi = True
        rest = rest[:8]
    if len(rest) != 8 or not _is_hex(rest):
        return ParseError(line, "bad or missing timestamp")

    return Frame(
        ch=int(line[0]),
        id=can_id,
        data=bytes.fromhex(data_hex),
        ext=ext,
        rtr=rtr,
        fd=fd,
        brs=kind == "b",
        esi=esi,
        dlc=dlc if rtr else None,
        time_us=int(rest, 16),
    )


def _parse_status(line: str) -> Info | BusStatus | Stats | GenStatus | ParseError:
    """'# <TYPE> [<ch>] key=value ...' -> Info / BusStatus / Stats / GenStatus."""
    parts = line.split(" ")
    if len(parts) < 2 or parts[0] != "#":
        return ParseError(line, "bad status line")
    kind = parts[1]

    # BUS, STAT and GEN carry the channel number before the key=value pairs.
    ch = None
    pairs = parts[2:]
    if kind in ("BUS", "STAT", "GEN"):
        if not pairs or pairs[0] not in ("1", "2"):
            return ParseError(line, "bad channel")
        ch = int(pairs[0])
        pairs = pairs[1:]

    values = {}
    for p in pairs:
        key, sep, value = p.partition("=")
        if not sep:
            return ParseError(line, f"not key=value: {p!r}")
        values[key] = value

    # Unknown extra keys are ignored (newer firmware may add some).
    try:
        if kind == "INFO":
            return Info(values["name"], values["fw"], int(values["ch"]))
        if kind == "BUS":
            return BusStatus(ch, values["state"], int(values["tec"]),
                             int(values["rec"]), values["lec"])
        if kind == "STAT":
            return Stats(ch, int(values["hw_lost"]), int(values["ring_drop"]),
                         int(values["tx_full"]))
        if kind == "GEN":
            return GenStatus(ch, values["state"], int(values["sent"]),
                             int(values["t_start"]), int(values["t_end"]))
    except KeyError as e:
        return ParseError(line, f"missing key {e.args[0]}")
    except ValueError:
        return ParseError(line, "bad number")
    return ParseError(line, f"unknown status type {kind!r}")


# ---------------------------------------------------------------------------
# Building commands: object -> line for the board (without the ending \r)
# ---------------------------------------------------------------------------

def check_frame(f: Frame) -> None:
    """Raise ValueError if the frame cannot be sent (same checks as the firmware).
    esi and time_us are ignored: they only exist on received frames."""
    _check_ch(f.ch)
    if f.id < 0 or f.id > (MAX_EXT_ID if f.ext else MAX_STD_ID):
        raise ValueError(f"id 0x{f.id:X} out of range for {'extended' if f.ext else 'standard'} id")
    if f.brs and not f.fd:
        raise ValueError("BRS needs an FD frame")
    if f.rtr:
        if f.fd:
            raise ValueError("CAN FD has no remote frames")
        if f.data:
            raise ValueError("remote frame cannot carry data")
        if f.dlc is not None and not 0 <= f.dlc <= 8:
            raise ValueError("remote frame DLC must be 0..8")
        return
    n = len(f.data)
    if not f.fd and n > 8:
        raise ValueError(f"classic frame has at most 8 data bytes, got {n}")
    dlc = len_to_dlc(n)  # raises for FD lengths like 13
    if f.dlc is not None and f.dlc != dlc:
        raise ValueError(f"dlc {f.dlc} does not match {n} data bytes")


def frame_to_command(f: Frame) -> str:
    """Frame -> send command, e.g. '1t1238DEADBEEF00112233' (no timestamp)."""
    check_frame(f)
    if f.fd:
        letter = "b" if f.brs else "d"
    else:
        letter = "r" if f.rtr else "t"
    if f.ext:
        letter = letter.upper()
        id_hex = f"{f.id:08X}"
    else:
        id_hex = f"{f.id:03X}"
    return f"{f.ch}{letter}{id_hex}{f.get_dlc():X}{bytes(f.data).hex().upper()}"


def _check_ch(ch: int) -> None:
    if ch not in CHANNELS:
        raise ValueError(f"channel must be 1 or 2, got {ch}")


def cmd_open(ch: int) -> str:
    """Open the channel (join the bus)."""
    _check_ch(ch)
    return f"{ch}O"


def cmd_close(ch: int) -> str:
    """Close the channel (leave the bus)."""
    _check_ch(ch)
    return f"{ch}C"


def cmd_status(ch: int) -> str:
    """Ask for '# BUS' + '# STAT' of the channel."""
    _check_ch(ch)
    return f"{ch}E"


def cmd_bitrate(ch: int, code: int) -> str:
    """Nominal bit rate, S code 0..8 (see NOMINAL_BITRATE_CODES). Channel must be closed.
    Takes the CODE because these functions build exactly what goes over USB;
    CanDevice.set_bitrate() takes bit/s."""
    _check_ch(ch)
    if not 0 <= code <= 8:
        raise ValueError("S code must be 0..8")
    return f"{ch}S{code}"


def cmd_data_bitrate(ch: int, code: int) -> str:
    """FD data bit rate, Y code 0..9 (see DATA_BITRATE_CODES). Channel must be closed."""
    _check_ch(ch)
    if not 0 <= code <= 9:
        raise ValueError("Y code must be 0..9")
    return f"{ch}Y{code}"


def cmd_silent(ch: int, on: bool) -> str:
    """Silent (listen-only) mode on/off. Channel must be closed."""
    _check_ch(ch)
    return f"{ch}M{1 if on else 0}"


def cmd_auto_retx(ch: int, on: bool) -> str:
    """Automatic retransmission on/off. Channel must be closed."""
    _check_ch(ch)
    return f"{ch}A{1 if on else 0}"


def cmd_gen(ch: int, frame_type: str, id: int, dlc: int, count: int, rate: int) -> str:
    """Start the Nucleo generator, e.g. cmd_gen(1, "t", 0x123, 8, 10, 1000)
    -> '1Gt12380000000A000003E8' (spec section 9).
    frame_type: t T (classic), d D (FD), b B (FD+BRS), uppercase = extended ID.
    dlc: DLC code, at least 4 (the first 4 data bytes are the sequence number).
    count: number of frames, 0 = endless. rate: frames/s, 0 = as fast as possible."""
    _check_ch(ch)
    if len(frame_type) != 1 or frame_type not in "tTdDbB":
        raise ValueError(f"generator frame type must be one of t T d D b B, got {frame_type!r}")
    ext = frame_type.isupper()
    if not 0 <= id <= (MAX_EXT_ID if ext else MAX_STD_ID):
        raise ValueError(f"id 0x{id:X} out of range for {'extended' if ext else 'standard'} id")
    max_dlc = 8 if frame_type in "tT" else 15
    if not 4 <= dlc <= max_dlc:
        raise ValueError(f"generator DLC must be 4..{max_dlc} for type {frame_type!r}, got {dlc}")
    for name, value in (("count", count), ("rate", rate)):
        if not 0 <= value <= 0xFFFFFFFF:
            raise ValueError(f"{name} must be 0..4294967295, got {value}")
    id_hex = f"{id:08X}" if ext else f"{id:03X}"
    return f"{ch}G{frame_type}{id_hex}{dlc:X}{count:08X}{rate:08X}"


def cmd_gen_stop(ch: int) -> str:
    """Stop the Nucleo generator (OK also if nothing is running)."""
    _check_ch(ch)
    return f"{ch}G"


def cmd_version() -> str:
    return "V"


def cmd_info() -> str:
    return "I"
