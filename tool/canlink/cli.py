"""canlink command-line tool. A thin layer over CanDevice.

    canlink list                         boards found
    canlink status                       version, info, # BUS + # STAT of both channels
    canlink send 2 123#DEADBEEF          send a frame (can-utils cansend syntax)
    canlink read [-c 1,2] [--log x.csv]  print frames until Ctrl+C (like candump)
    canlink monitor [-c 1,2]             live table, one row per ID (like cansniffer; needs rich)

Run `canlink <command> -h` for the options.
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import signal
import sys
import threading
import time

from . import protocol as p
from .device import CanDevice, CanLinkError
from .protocol import BusStatus, Frame, Info, ParseError, Stats

SEND_SETTLE = 0.1           # s to wait after the last send, so the frames leave the board before closing
CLOSE_SETTLE = 0.1          # s to wait after closing: the board still sends the frames in its ring buffer
MAX_SHOWN_PER_BATCH = 2000  # frames printed per batch; more = console too slow -> the rest is only counted/logged

CSV_HEADER = ["time_us", "pc_time", "ch", "id", "ext", "rtr", "fd", "brs", "esi", "dlc", "data"]


# ---------------------------------------------------------------------------
# Pure helpers (tested in tests/test_cli.py)
# ---------------------------------------------------------------------------

def parse_bitrate(text: str) -> int:
    """'500k' -> 500000, '2M' -> 2000000, '125000' -> 125000."""
    t = text.strip().lower()
    scale = 1
    if t.endswith("k"):
        scale, t = 1_000, t[:-1]
    elif t.endswith("m"):
        scale, t = 1_000_000, t[:-1]
    try:
        value = float(t) * scale
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a bit rate: {text!r} (examples: 500k, 2M)") from None
    if value <= 0 or value != int(value):
        raise argparse.ArgumentTypeError(f"not a bit rate: {text!r}")
    return int(value)


def parse_channels(text: str) -> list[int]:
    """'1,2' -> [1, 2]."""
    try:
        chans = sorted({int(c) for c in text.split(",")})
    except ValueError:
        raise argparse.ArgumentTypeError(f"channels must look like 1 or 2 or 1,2, got {text!r}") from None
    if not chans or any(c not in p.CHANNELS for c in chans):
        raise argparse.ArgumentTypeError(f"channels must be 1 and/or 2, got {text!r}")
    return chans


def _hex_bytes(text: str) -> bytes:
    """'DE.AD.BEEF' -> b'\\xde\\xad\\xbe\\xef' (dots are allowed, like in cansend)."""
    text = text.replace(".", "")
    if len(text) % 2 or (text and not p._is_hex(text)):
        raise ValueError(f"data must be pairs of hex digits, got {text!r}")
    return bytes.fromhex(text)


def parse_cansend(ch: int, text: str) -> Frame:
    """can-utils cansend syntax -> Frame (ValueError if wrong).
        123#DEADBEEF       classic, standard ID (3 hex digits)
        18FF50E5#11.22     classic, extended ID (8 hex digits)
        123#R  / 123#R5    remote frame (DLC 0 / 5)
        123##1DEADBEEF     CAN FD, flags digit after '##': 1 = BRS, 0 = no BRS
    """
    id_text, sep, rest = text.partition("#")
    if not sep:
        raise ValueError(f"missing '#' in {text!r} (example: 123#DEADBEEF)")
    if len(id_text) not in (3, 8) or not p._is_hex(id_text):
        raise ValueError(f"ID must be 3 hex digits (standard) or 8 (extended), got {id_text!r}")
    ext = len(id_text) == 8
    can_id = int(id_text, 16)

    if rest.startswith("#"):                         # CAN FD: ##<flags><data>
        body = rest[1:]
        if not body or not p._is_hex(body[0]):
            raise ValueError("CAN FD needs a flags digit after '##' (0 = no BRS, 1 = BRS)")
        flags = int(body[0], 16)
        if flags & 0x2:
            raise ValueError("the ESI flag (2) is set by the hardware, it cannot be sent")
        if flags & ~0x5:                             # allowed: 1 = BRS, 4 = FDF (FD anyway)
            raise ValueError(f"unknown FD flags {body[0]!r} (0 = no BRS, 1 = BRS)")
        frame = Frame(ch, can_id, _hex_bytes(body[1:]), ext=ext, fd=True, brs=bool(flags & 0x1))
    elif rest[:1] in ("R", "r"):                     # remote: R or R<dlc>
        dlc_text = rest[1:]
        if dlc_text and not (len(dlc_text) == 1 and dlc_text.isdigit()):
            raise ValueError(f"remote frame DLC must be one digit 0..8, got {dlc_text!r}")
        frame = Frame(ch, can_id, ext=ext, rtr=True, dlc=int(dlc_text) if dlc_text else 0)
    else:
        frame = Frame(ch, can_id, _hex_bytes(rest), ext=ext)
    p.check_frame(frame)                             # ID range, lengths, ... (same rules as the board)
    return frame


def format_frame(f: Frame, t0_us: int) -> str:
    """One frame as a console line; time in s since t0_us (the first frame)."""
    t = (f.time_us - t0_us) / 1e6
    id_text = f"{f.id:08X}" if f.ext else f"{f.id:03X}"
    if f.rtr:
        body = f"[{f.get_dlc()}]  remote request"
    else:
        body = f"{'[' + str(len(f.data)) + ']':<4} {f.data.hex(' ').upper()}"
    flags = " FD" * f.fd + " BRS" * f.brs + " ESI" * f.esi
    if flags:
        body += "  " + flags
    return f"{t:12.6f}  CAN{f.ch}  {id_text:<8}  {body}"


def format_status(ev) -> str:
    """# BUS / # STAT / # INFO / unreadable line as a console line."""
    if isinstance(ev, BusStatus):
        return f"#  CAN{ev.ch}  {ev.state:<8} tec={ev.tec} rec={ev.rec}  last error: {ev.lec}"
    if isinstance(ev, Stats):
        return (f"#  CAN{ev.ch}  totals since power-up: hw_lost={ev.hw_lost} "
                f"ring_drop={ev.ring_drop} tx_full={ev.tx_full}")
    if isinstance(ev, Info):
        return f"#  board {ev.name}  fw={ev.fw}  channels={ev.ch}"
    if isinstance(ev, ParseError):
        return f"#  unreadable line from the board: {ev.line!r} ({ev.why})"
    return f"#  {ev!r}"


def csv_row(f: Frame) -> list:
    """One frame as a CSV row (columns = CSV_HEADER). ID and data in hex."""
    return [f.time_us, f"{f.pc_time:.6f}" if f.pc_time is not None else "", f.ch, f"{f.id:X}",
            int(f.ext), int(f.rtr), int(f.fd), int(f.brs), int(f.esi), f.get_dlc(), f.data.hex().upper()]


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------

def open_device(args) -> CanDevice:
    """--port given -> that port, else search."""
    return CanDevice(args.port) if args.port else CanDevice.find()


def apply_settings(dev: CanDevice, args, channels) -> None:
    """Bit rates from -b / -d (only if given; otherwise the board keeps its own)."""
    for ch in channels:
        if args.bitrate:
            dev.set_bitrate(ch, args.bitrate)
        if args.data_bitrate:
            dev.set_data_bitrate(ch, args.data_bitrate)


@contextlib.contextmanager
def ctrl_c_sets(stop: threading.Event):
    """Inside this block the first Ctrl+C only sets `stop`, so the loop finishes the frames it
    is working on (none get lost). A second Ctrl+C interrupts at once, as usual."""
    def handler(signum, frame):
        if stop.is_set():
            raise KeyboardInterrupt
        stop.set()

    old = signal.signal(signal.SIGINT, handler)
    try:
        yield
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, old)


def finish_reading(dev: CanDevice, channels, silent: bool, handle) -> None:
    """End of read/monitor: close the channels, switch silent off again (the board remembers it),
    then give handle() everything that was still waiting, also if closing failed."""
    try:
        for ch in channels:
            dev.close_channel(ch)
            if silent:
                dev.set_silent(ch, False)
    finally:
        time.sleep(CLOSE_SETTLE)
        handle(dev.drain())


def cmd_list(args) -> int:
    devices = CanDevice.list_devices()
    if not devices:
        print("no board found (plugged in? port used by another program?)", file=sys.stderr)
        return 1
    for d in devices:
        print(f"{d.port:<8} {d.name}  fw={d.fw}  channels={d.channels}  serial={d.serial_number}")
    return 0


def cmd_status(args) -> int:
    with open_device(args) as dev:
        info = dev.info()
        print(f"board {info.name}  fw={dev.version()}  channels={info.ch}")
        for ch in p.CHANNELS:
            bus, stats = dev.status(ch)
            print(format_status(bus))
            print(format_status(stats))
    print("(state is CLOSED because connecting closes the channels; tec/rec and totals are kept)")
    return 0


def cmd_send(args) -> int:
    frame = parse_cansend(args.ch, args.frame)       # a typo fails here, before connecting
    with open_device(args) as dev:
        apply_settings(dev, args, [args.ch])
        dev.set_silent(args.ch, False)               # may still be on from an earlier program
        dev.open_channel(args.ch)
        dev.drain()                                  # old events; from here on only this run's
        next_time = time.perf_counter()
        for i in range(args.repeat):
            if i:                                    # fixed schedule, so the interval doesn't drift
                next_time += args.interval / 1000
                delay = next_time - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
            dev.send(frame)
        time.sleep(SEND_SETTLE)
        # automatic "# BUS" lines the board sent while we were sending (e.g. BUSOFF, then
        # ACTIVE after recovery): the final status alone would hide them
        during = [e for e in dev.drain() if isinstance(e, BusStatus) and e.ch == args.ch]
        bus, _ = dev.status(args.ch)
    print(f"sent {args.repeat} frame(s) on CAN{args.ch}: {args.frame}")
    for ev in during:
        print(format_status(ev) + "   (during sending)")
    if during or bus.state != "ACTIVE" or bus.lec != "NONE" or bus.tec > 0:
        print(format_status(bus) + "   (now)")
    if bus.lec == "ACK" or any(ev.lec == "ACK" for ev in during):
        print("warning: no ACK - is another node online?", file=sys.stderr)
    return 0


def cmd_read(args) -> int:
    channels = args.channels
    with open_device(args) as dev:
        apply_settings(dev, args, channels)
        for ch in channels:
            dev.set_silent(ch, args.silent)
        start = {ch: dev.status(ch)[1] for ch in channels}       # board totals at the start
        dev.drain()                                              # (the status lines just asked for)
        for ch in channels:
            dev.open_channel(ch)
        # Only now, because "w" erases an existing file: a failed start must not cost an old log.
        # Frames that arrive meanwhile wait in the event queue.
        with (open(args.log, "w", newline="") if args.log else contextlib.nullcontext()) as log_file:
            writer = csv.writer(log_file) if log_file else None
            if writer:
                writer.writerow(CSV_HEADER)
            names = ", ".join(f"CAN{ch}" for ch in channels)
            print(f"reading {names}{' (silent)' if args.silent else ''} - Ctrl+C to stop", file=sys.stderr)

            r = _Reader(dev, args, writer)
            stop = threading.Event()
            with ctrl_c_sets(stop):
                r.run(stop)
            seconds = time.monotonic() - r.started
            finish_reading(dev, channels, args.silent, r.show)
            end = {ch: dev.status(ch)[1] for ch in channels}
            _print_summary(seconds, r.counts, channels, start, end, dev.events_dropped, r.not_shown)
    return 0


def cmd_monitor(args) -> int:
    from . import monitor
    if not monitor.rich_available():
        print('error: canlink monitor needs the "rich" package: pip install -e "tool[monitor]" '
              '(or: pip install rich)', file=sys.stderr)
        return 1
    channels = args.channels
    with open_device(args) as dev:
        apply_settings(dev, args, channels)
        for ch in channels:
            dev.set_silent(ch, args.silent)
        start = {ch: dev.status(ch)[1] for ch in channels}       # board totals at the start
        dev.drain()
        for ch in channels:
            dev.open_channel(ch)
        table = monitor.MonitorTable(channels, start)
        for ch in channels:
            table.add(dev.status(ch)[0])                          # bus state after opening
        names = ", ".join(f"CAN{ch}" for ch in channels)
        started = time.monotonic()
        stop = threading.Event()
        with ctrl_c_sets(stop):
            monitor.run(dev, table, args.time, f"canlink monitor - {names}{' (silent)' if args.silent else ''}", stop)
        seconds = time.monotonic() - started
        finish_reading(dev, channels, args.silent, table.add_all)
        end = {ch: dev.status(ch)[1] for ch in channels}
        _print_summary(seconds, table.counts, channels, start, end, dev.events_dropped)
    return 0


class _Reader:
    """The loop of `canlink read`: take everything waiting, print it in ONE write."""

    def __init__(self, dev: CanDevice, args, writer):
        self.dev = dev
        self.args = args
        self.writer = writer
        self.t0_us = None                            # board time of the first frame
        self.counts = {ch: 0 for ch in p.CHANNELS}
        self.not_shown = 0
        self.started = time.monotonic()

    def run(self, stop: threading.Event) -> None:
        """Until `stop` is set (Ctrl+C) or the -t time is over."""
        end = None if self.args.time is None else self.started + self.args.time
        next_summary = self.started + 1.0
        last_counts = dict(self.counts)
        while not stop.is_set() and (end is None or time.monotonic() < end):
            first = self.dev.recv(0.1)
            batch = ([first] if first is not None else []) + self.dev.drain()
            lines = self._handle(batch)
            if self.args.summary and time.monotonic() >= next_summary:
                lines.append(self._summary_line(last_counts))
                last_counts = dict(self.counts)
                next_summary += 1.0
            self._print(lines)

    def show(self, batch) -> None:
        """Count, log and print these events (used for the last ones, after run())."""
        self._print(self._handle(batch))

    @staticmethod
    def _print(lines: list[str]) -> None:
        if lines:
            sys.stdout.write("\n".join(lines) + "\n")
            sys.stdout.flush()

    def _handle(self, batch) -> list[str]:
        lines = []
        shown = 0
        hidden = 0
        for ev in batch:
            if isinstance(ev, Frame):
                self.counts[ev.ch] += 1
                if self.writer:
                    self.writer.writerow(csv_row(ev))
                if self.args.summary:
                    continue
                if self.t0_us is None:
                    self.t0_us = ev.time_us
                if shown < MAX_SHOWN_PER_BATCH:
                    lines.append(format_frame(ev, self.t0_us))
                    shown += 1
                else:
                    hidden += 1
            elif isinstance(ev, Stats) and self.args.summary:
                continue                             # summary mode: losses are in the 1 s line
            else:
                lines.append(format_status(ev))      # status lines are always shown
        if hidden:
            self.not_shown += hidden
            lines.append(f"[... {hidden} frames not shown, console too slow (still counted"
                         f"{' and logged' if self.writer else ''}) ...]")
        return lines

    def _summary_line(self, last_counts) -> str:
        elapsed = time.monotonic() - self.started
        parts = [f"CAN{ch} {self.counts[ch] - last_counts[ch]:6d} fr/s" for ch in self.args.channels]
        return f"{elapsed:8.1f} s   " + "   ".join(parts) + f"   total {sum(self.counts.values())}"


def _print_summary(seconds, counts, channels, start, end, pc_dropped, not_shown=0) -> None:
    """End-of-run summary of read/monitor: frames per channel, losses (end - start totals)."""
    seconds = max(seconds, 1e-9)
    out = [f"--- {seconds:.1f} s"]
    for ch in channels:
        n = counts[ch]
        hw = end[ch].hw_lost - start[ch].hw_lost
        ring = end[ch].ring_drop - start[ch].ring_drop
        out.append(f"CAN{ch}: {n} frames ({n / seconds:.1f}/s)   lost on the board: "
                   f"ring_drop={ring}  hw FIFO overflows={hw}")
    out.append(f"lost on the PC (queue full): {pc_dropped}")
    if not_shown:
        out.append(f"not shown on the console (too slow, but counted): {not_shown}")
    print("\n".join(out), file=sys.stderr)


# ---------------------------------------------------------------------------
# Arguments
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    # Options every board command understands (given after the command name).
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", help="COM port, e.g. COM5 (default: search for the board)")
    common.add_argument("-b", "--bitrate", type=parse_bitrate,
                        help="nominal bit rate, e.g. 500k (default: keep the board's setting)")
    common.add_argument("-d", "--data-bitrate", type=parse_bitrate,
                        help="CAN FD data bit rate, e.g. 2M (default: keep the board's setting)")

    parser = argparse.ArgumentParser(prog="canlink", description="CAN/CAN FD to USB interface tool")
    sub = parser.add_subparsers(dest="command", required=True)

    s = sub.add_parser("list", help="list connected boards")
    s.set_defaults(func=cmd_list)

    s = sub.add_parser("status", parents=[common], help="version, bus state and counters")
    s.set_defaults(func=cmd_status)

    s = sub.add_parser("send", parents=[common], help="send a frame (cansend syntax)",
                       formatter_class=argparse.RawDescriptionHelpFormatter,
                       description=parse_cansend.__doc__.split("\n", 1)[1])
    s.add_argument("ch", type=int, choices=p.CHANNELS, help="channel: 1 or 2")
    s.add_argument("frame", help="e.g. 123#DEADBEEF, 18FF50E5#11.22, 123#R, 123##1DEADBEEF")
    s.add_argument("-n", "--repeat", type=int, default=1, help="send it N times (default 1)")
    s.add_argument("-i", "--interval", type=float, default=0.0,
                   help="ms between repeats (default 0 = as fast as possible)")
    s.set_defaults(func=cmd_send)

    s = sub.add_parser("read", parents=[common], help="print received frames until Ctrl+C")
    s.add_argument("-c", "--channels", type=parse_channels, default=[1, 2], help="e.g. 1, 2 or 1,2 (default 1,2)")
    s.add_argument("--silent", action="store_true", help="listen only (no ACK, never sends)")
    s.add_argument("--log", metavar="FILE", help="also write every frame to a CSV file")
    s.add_argument("--summary", action="store_true", help="no frame lines, one line per second instead")
    s.add_argument("-t", "--time", type=float, metavar="SECONDS", help="stop after this many seconds")
    s.set_defaults(func=cmd_read)

    s = sub.add_parser("monitor", parents=[common], help="live table, one row per CAN ID (needs rich)")
    s.add_argument("-c", "--channels", type=parse_channels, default=[1, 2], help="e.g. 1, 2 or 1,2 (default 1,2)")
    s.add_argument("--silent", action="store_true", help="listen only (no ACK, never sends)")
    s.add_argument("-t", "--time", type=float, metavar="SECONDS", help="stop after this many seconds")
    s.set_defaults(func=cmd_monitor)
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if getattr(args, "repeat", 1) < 1:
        print("error: --repeat must be at least 1", file=sys.stderr)
        return 2
    if getattr(args, "interval", 0) < 0:
        print("error: --interval cannot be negative", file=sys.stderr)
        return 2
    try:
        return args.func(args)
    except (CanLinkError, ValueError, OSError) as e:   # OSError includes serial.SerialException
        print(f"error: {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("stopped", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
