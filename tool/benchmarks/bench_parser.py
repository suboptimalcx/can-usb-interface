"""PC-side processing speed benchmark (no hardware needed).

Two measurements, each for classic 8-byte and FD 64-byte frame lines:
  1. parse_line() alone: text line -> Frame object.
  2. The full Python path: a fake serial port hands out chunks of board output, CanDevice's
     reader thread splits them into lines, parses, unwraps the timestamps and queues the
     frames, while the main thread takes them out of the queue (like `canlink read`).
Results are compared with the most the board can send.

Scope: only Python's own work. The fake port costs almost nothing, so the time Windows and
the USB driver need to deliver the data is NOT included. This shows Python's processing is
not the bottleneck; it does not prove the whole chain end to end (that needs a real
full-load test: generator -> board -> PC, counting lost frames).

Run:  python tool/benchmarks/bench_parser.py [-n LINES] [--repeat R] [--csv FILE]
"""

import argparse
import csv
import platform
import sys
import threading
import time
from collections import deque

from canlink import CanDevice, Frame, parse_line
from canlink.protocol import frame_to_command

# Most lines/s the board can send (both channels at 100 % bus load, 500k / 2M; see CLAUDE.md).
BOARD_MAX = {"classic 8 B": 8_800, "FD 64 B BRS": 5_800}


def make_lines(kind: str, n: int) -> list[str]:
    """n board output lines (without line end), channels 1/2 alternating, time +100 us each."""
    lines = []
    for i in range(n):
        ch = 1 + i % 2
        if kind == "classic 8 B":
            f = Frame(ch=ch, id=0x123, data=bytes(range(8)))
        else:
            f = Frame(ch=ch, id=0x12345678, ext=True, fd=True, brs=True, data=bytes(range(64)))
        t = (i * 100) & 0xFFFFFFFF
        lines.append(frame_to_command(f) + f"{t:08X}")
    return lines


# --- 1. parse_line alone -----------------------------------------------------------

def bench_parse(lines: list[str], repeat: int) -> float:
    """Best time (s) to parse all lines; the line end '\r' stays on, like in the reader."""
    texts = [s + "\r" for s in lines]
    best = float("inf")
    for _ in range(repeat):
        t0 = time.perf_counter()
        for s in texts:
            parse_line(s)
        best = min(best, time.perf_counter() - t0)
    return best


# --- 2. whole PC path ----------------------------------------------------------------

class ChunkSerial:
    """Fake serial port: answers each command with OK, and hands out prepared chunks."""

    def __init__(self):
        self._chunks = deque()
        self._ready = threading.Event()

    @property
    def in_waiting(self):
        return len(self._chunks[0]) if self._chunks else 0

    def read(self, n):
        if self._chunks:
            return self._chunks.popleft()
        self._ready.wait(0.01)
        self._ready.clear()
        return b""

    def write(self, data):
        for line in data.split(b"\r"):
            if line:
                self.load([b"\r\n"])      # OK reply

    def load(self, chunks):
        self._chunks.extend(chunks)
        self._ready.set()

    def reset_input_buffer(self):
        self._chunks.clear()

    def close(self):
        pass


def bench_path(lines: list[str], chunk_size: int, repeat: int) -> float:
    """Best time (s) from 'data arrived' until the main thread has taken out every frame."""
    data = "".join(s + "\r\n" for s in lines).encode("ascii")
    chunks = [data[i:i + chunk_size] for i in range(0, len(data), chunk_size)]
    best = float("inf")
    for _ in range(repeat):
        ser = ChunkSerial()
        with CanDevice(ser=ser) as dev:
            got = 0
            t0 = time.perf_counter()
            ser.load(chunks)
            while got < len(lines):
                ev = dev.recv(1.0)                # wait for the next one...
                if ev is None:
                    raise RuntimeError("frames missing")
                got += 1 + len(dev.drain())       # ...then take all that are waiting
            best = min(best, time.perf_counter() - t0)
            if dev.events_dropped:
                raise RuntimeError("events dropped")
    return best


# --- main ----------------------------------------------------------------------------

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-n", type=int, default=200_000, help="lines per case (default 200000)")
    ap.add_argument("--repeat", type=int, default=5, help="runs per case, best is kept (default 5)")
    ap.add_argument("--csv", help="also write the results to this CSV file")
    args = ap.parse_args(argv)

    print(f"Python {platform.python_version()} ({platform.python_implementation()}), "
          f"{platform.platform()}, {platform.processor() or platform.machine()}")
    print(f"{args.n} lines per case, best of {args.repeat} runs\n")
    head = f"{'case':<14} {'measurement':<26} {'lines/s':>10} {'us/line':>8} {'MB/s':>6} {'x board max':>11}"
    print(head)
    print("-" * len(head))

    rows = []
    for kind, board_max in BOARD_MAX.items():
        lines = make_lines(kind, args.n)
        nbytes = sum(len(s) + 2 for s in lines)
        tests = [("parse_line only", lambda: bench_parse(lines, args.repeat))]
        for size in (64, 4096):
            tests.append((f"Python path, {size} B chunks",
                          lambda size=size: bench_path(lines, size, args.repeat)))
        for name, run in tests:
            secs = run()
            rate = args.n / secs
            row = {"case": kind, "measurement": name, "lines_per_s": round(rate),
                   "us_per_line": round(secs / args.n * 1e6, 2),
                   "mb_per_s": round(nbytes / secs / 1e6, 1),
                   "board_max_lines_per_s": board_max, "headroom": round(rate / board_max, 1)}
            rows.append(row)
            print(f"{kind:<14} {name:<26} {row['lines_per_s']:>10,} {row['us_per_line']:>8} "
                  f"{row['mb_per_s']:>6} {row['headroom']:>10}x")
        print()

    print("Board max = both channels at 100 % bus load (classic 500k; FD 500k/2M). "
          "USB full speed itself tops out at ~1.2 MB/s.")
    print("64 B chunks = one USB packet per read (worst case); real reads usually get more at once.")
    print("PC-side processing only: fake serial port, so Windows/USB driver time is NOT included (not end to end).")

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f"results written to {args.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
