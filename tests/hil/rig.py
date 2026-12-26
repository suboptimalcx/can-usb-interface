"""rig.py: the test bench for the hardware tests (Nucleo generates, PCB reads).

    with Rig.open() as rig:
        for r in rig.run("t", 0x123, dlc=8, count=1000, rate=0):    # rate 0 = maximum
            print(r.ch, r.ok, r.received, r.problems)

- Checker: checks the numbered frames of ONE channel. No hardware needed (test_checker.py).
- Result:  the outcome of one run on one channel = one CSV row.
- Rig:     opens both boards and does one run: start the generator, read, compare.

Quick try on the real boards:   python tests/hil/rig.py
"""

from __future__ import annotations

import contextlib
import csv
import sys
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path

from canlink import (
    BusStatus, CanDevice, CanLinkError, Frame, GenStatus, ParseError, dlc_to_len,
)

GEN_CH = 1              # the Nucleo's CAN2 has no transceiver: never open it
BITRATE = 500_000
DATA_BITRATE = 2_000_000
QUIET_STEP = 0.05       # s, how long one recv() waits for the next frame
QUIET_STEPS = 4         # this many empty waits in a row (200 ms) = nothing more is coming
STALL_TIME = 2.0        # s without any frame while the generator runs = something is wrong
MAX_EXAMPLES = 5        # how many examples a problem text shows


class RigError(Exception):
    """The test cannot start because the bench is not in a clean state."""


# ---------------------------------------------------------------------------
# Checker
# ---------------------------------------------------------------------------

class Checker:
    """Checks the generator's frames on one channel (content: docs/protocol.md section 9).

    feed() every received frame, then ask lost(sent) and problems(sent). `sent` is the
    number the Nucleo reports: without it nobody could know that the LAST frames are missing.

    Memory: one byte per frame number, so a long run (20 million frames) needs only 20 MB.
    """

    def __init__(self, ch: int, frame_type: str, id: int, dlc: int, count: int):
        if count < 1:
            raise ValueError("the Checker needs to know the number of frames (count >= 1)")
        kind = frame_type.lower()
        length = dlc_to_len(dlc)
        self.ch = ch
        self.count = count
        self.received = 0          # every frame that arrived, good or bad
        self.damaged = 0           # wrong ID, type, length, bytes, or impossible number
        self.doubled = 0           # number had already arrived
        self.wrong_order = 0       # number arrived after a higher one
        self.time_errors = 0       # PCB time not later than that of the frame before
        self.first_us = None       # PCB time of the first and last frame
        self.last_us = None
        self._header = (id, frame_type.isupper(), False, kind in "db", kind == "b", length)
        self._tail = bytes(range(4, length))    # bytes 4... = their own position
        self._seen = bytearray(count)           # _seen[number] = 1 once it has arrived
        self._highest = -1
        self._damaged_examples: list[str] = []
        self._doubled_examples: list[str] = []
        self._order_examples: list[str] = []
        self._time_examples: list[str] = []

    def feed(self, f: Frame) -> None:
        """Check one received frame."""
        self.received += 1
        if self.first_us is None:
            self.first_us = f.time_us
        elif f.time_us <= self.last_us:        # equal is wrong too: a frame takes over 50 us
            self.time_errors += 1
            _add_example(self._time_examples, f"{f.time_us} us after {self.last_us} us")
        self.last_us = f.time_us

        # Not the frame we asked for: its number means nothing, so it is not marked as arrived.
        if (f.id, f.ext, f.rtr, f.fd, f.brs, len(f.data)) != self._header:
            self._damage(f"id={f.id:X} ext={f.ext:d} rtr={f.rtr:d} fd={f.fd:d} brs={f.brs:d} "
                         f"{len(f.data)} bytes")
            return
        number = int.from_bytes(f.data[:4], "big")
        if number >= self.count:
            self._damage(f"impossible number {number}")
            return

        # Wrong bytes: damaged, but the frame did arrive, so it is not lost as well.
        if f.data[4:] != self._tail:
            self._damage(f"frame {number}: bytes 4+ are {f.data[4:].hex(' ')}")
        if self._seen[number]:
            self.doubled += 1
            _add_example(self._doubled_examples, str(number))
            return
        self._seen[number] = 1
        if number < self._highest:
            self.wrong_order += 1
            _add_example(self._order_examples, f"{number} after {self._highest}")
        else:
            self._highest = number

    def lost(self, sent: int) -> int:
        """How many of the frames 0 ... sent-1 never arrived."""
        return self._seen.count(0, 0, sent)

    def problems(self, sent: int) -> list[str]:
        """One text per kind of problem. Empty list = everything arrived correctly."""
        out = []
        lost = self.lost(sent)
        if lost:
            out.append(f"{lost} lost: {self._lost_numbers(sent)}")
        if self.damaged:
            out.append(f"{self.damaged} damaged: {'; '.join(self._damaged_examples)}")
        if self.doubled:
            # Legal in CAN (error in the very last bit -> sent again), but a firmware bug
            # would look the same, so it has to be looked at.
            out.append(f"{self.doubled} received twice: {', '.join(self._doubled_examples)}")
        if self.wrong_order:
            out.append(f"{self.wrong_order} in wrong order: {', '.join(self._order_examples)}")
        if self.time_errors:
            out.append(f"{self.time_errors} time errors: {', '.join(self._time_examples)}")
        return out

    def rate(self) -> float | None:
        """Frames per second, from the PCB timestamps."""
        if self.received < 2 or self.last_us <= self.first_us:
            return None
        return (self.received - 1) * 1e6 / (self.last_us - self.first_us)

    def _damage(self, text: str) -> None:
        self.damaged += 1
        _add_example(self._damaged_examples, text)

    def _lost_numbers(self, sent: int) -> str:
        """The first gaps as text, e.g. '41, 100-105, ...'."""
        parts = []
        start = self._seen.find(0, 0, sent)
        while start >= 0 and len(parts) < MAX_EXAMPLES:
            end = self._seen.find(1, start, sent)       # first number that is there again
            if end < 0:
                end = sent
            parts.append(str(start) if end - start == 1 else f"{start}-{end - 1}")
            start = self._seen.find(0, end, sent)
        if start >= 0:
            parts.append("...")
        return ", ".join(parts)


def _add_example(examples: list[str], text: str) -> None:
    if len(examples) < MAX_EXAMPLES:
        examples.append(text)


# ---------------------------------------------------------------------------
# Result + CSV
# ---------------------------------------------------------------------------

@dataclass
class Result:
    """One run on one channel. The fields are the CSV columns."""
    date: str
    pcb_fw: str
    gen_fw: str
    build: str               # as typed by the user, the boards cannot report it
    channels: str            # all channels that took part, e.g. "1+2"
    ch: int
    frame_type: str
    id: int
    dlc: int
    count: int               # ordered frames
    rate: int                # ordered frames/s, 0 = maximum
    sent: int                # really sent, reported by the Nucleo
    received: int
    lost: int
    damaged: int
    doubled: int
    wrong_order: int
    time_errors: int         # PCB time did not grow from one frame to the next
    hw_lost: int             # PCB counters: how much they grew during the run
    ring_drop: int
    parse_errors: int        # lines the PC could not read (both channels together)
    events_dropped: int      # PC queue was full (both channels together)
    gen_rate: float | None   # frames/s by the Nucleo's clock (wrong for runs over ~71 min)
    pcb_rate: float | None   # frames/s by the PCB's timestamps
    problems: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.problems


def save_csv(path: str | Path, results: list[Result]) -> None:
    """Add one row per Result. A new file gets the header line first."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    is_new = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as file:
        for r in results:
            row = asdict(r)
            row["problems"] = " | ".join(r.problems)
            writer = csv.DictWriter(file, fieldnames=list(row))
            if is_new:
                writer.writeheader()
                is_new = False
            writer.writerow(row)


# ---------------------------------------------------------------------------
# Rig
# ---------------------------------------------------------------------------

class Rig:
    """Both boards. Use as a context manager (or call close())."""

    def __init__(self, pcb: CanDevice, gen: CanDevice, build: str = "Release"):
        self.pcb = pcb
        self.gen = gen
        self.build = build
        self.pcb_fw = pcb.version()
        self.gen_fw = gen.version()

    @classmethod
    def open(cls, build: str = "Release") -> Rig:
        """Find and open both boards. DeviceNotFound says which one is missing."""
        boards = []
        try:
            boards.append(CanDevice.find())
            boards.append(CanDevice.find_generator())
            return cls(*boards, build)
        except BaseException:
            for board in boards:
                board.close()
            raise

    def close(self) -> None:
        self.gen.close()
        self.pcb.close()

    def __enter__(self) -> Rig:
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ----- one run ------------------------------------------------------------

    def run(self, frame_type: str, id: int, dlc: int, count: int, rate: int,
            channels: tuple[int, ...] = (1, 2), silent: tuple[int, ...] = (),
            on_frame: Callable[[Frame], None] | None = None) -> list[Result]:
        """Generate `count` frames and read them on these PCB channels. One Result per channel.
        silent: which of the channels only listen. At least one must not, it has to ACK.
        on_frame: called with every received frame, for scripts that need more than the counts.
        A problem on the bus does not raise: it is listed in Result.problems."""
        checkers = {ch: Checker(ch, frame_type, id, dlc, count) for ch in channels}
        date = datetime.now().isoformat(timespec="seconds")
        try:
            self._open_channels(channels, silent)
            before = {ch: self._active_status("PCB", self.pcb, ch) for ch in channels}
            self._active_status("Nucleo", self.gen, GEN_CH)
            dropped_before = self.pcb.events_dropped

            # Asking the Nucleo for its status also makes it repeat its LAST result
            # ("# GEN ... DONE"), which would look like the end of the new run. Replies come
            # in order: once version() has its answer, that old line is in the queue -> drain.
            self.gen.version()
            self.gen.drain()
            self.pcb.drain()

            self.gen.generate(GEN_CH, frame_type, id, dlc, count, rate, wait=False)
            end, parse_errors, bad_lines, shared, bus = self._read(checkers, rate, on_frame)
            after = {ch: self.pcb.status(ch) for ch in channels}
        finally:
            self._close_channels()

        events_dropped = self.pcb.events_dropped - dropped_before
        if end.state != "DONE" or end.sent != count:
            shared.append(f"generator: {end.state} after {end.sent} of {count} frames")
        if parse_errors:
            shared.append(f"{parse_errors} unreadable lines from the PCB: {'; '.join(bad_lines)}")
        if events_dropped:
            shared.append(f"{events_dropped} events dropped, the PC was too slow")

        results = []
        for ch, checker in checkers.items():
            state, stats = after[ch]
            hw_lost = stats.hw_lost - before[ch].hw_lost
            ring_drop = stats.ring_drop - before[ch].ring_drop
            problems = checker.problems(end.sent) + bus[ch]
            if state.state != "ACTIVE":
                problems.append(f"PCB CAN{ch} is {state.state} at the end")
            if hw_lost:
                problems.append(f"hw_lost +{hw_lost} (hardware FIFO overflows, not frames)")
            if ring_drop:
                problems.append(f"ring_drop +{ring_drop} (frames, ring buffer full)")
            results.append(Result(
                date=date, pcb_fw=self.pcb_fw, gen_fw=self.gen_fw,
                build=self.build, channels="+".join(map(str, channels)), ch=ch,
                frame_type=frame_type, id=id, dlc=dlc, count=count, rate=rate,
                sent=end.sent, received=checker.received, lost=checker.lost(end.sent),
                damaged=checker.damaged, doubled=checker.doubled, wrong_order=checker.wrong_order,
                time_errors=checker.time_errors,
                hw_lost=hw_lost, ring_drop=ring_drop,
                parse_errors=parse_errors, events_dropped=events_dropped,
                gen_rate=end.sent * 1e6 / end.duration_us if end.duration_us else None,
                pcb_rate=checker.rate(), problems=problems + shared))
        return results

    def _open_channels(self, channels: tuple[int, ...], silent: tuple[int, ...] = ()) -> None:
        """Same settings before every run, whatever an earlier test left behind.
        The PCB opens first: somebody has to ACK the Nucleo's first frame."""
        for dev, ch in ((self.pcb, 1), (self.pcb, 2), (self.gen, GEN_CH)):
            dev.close_channel(ch)              # settings can only be changed while closed
            dev.set_bitrate(ch, BITRATE)
            dev.set_data_bitrate(ch, DATA_BITRATE)
            dev.set_silent(ch, dev is self.pcb and ch in silent)
            dev.set_auto_retx(ch, True)
        for ch in channels:
            self.pcb.open_channel(ch)
        self.gen.open_channel(GEN_CH)

    def _close_channels(self) -> None:
        """Nucleo first: closing also stops a generation that still runs (Ctrl+C, error).
        Silent is switched off again, because the board would remember it."""
        for dev, ch in ((self.gen, GEN_CH), (self.pcb, 1), (self.pcb, 2)):
            with contextlib.suppress(CanLinkError):    # do not hide the error that got us here
                dev.close_channel(ch)
                dev.set_silent(ch, False)

    @staticmethod
    def _active_status(name: str, dev: CanDevice, ch: int):
        """The channel's counters. RigError if old errors would spoil the new result."""
        bus, stats = dev.status(ch)
        if bus.state != "ACTIVE":
            raise RigError(f"{name} CAN{ch} is {bus.state} before the test "
                           f"(tec={bus.tec} rec={bus.rec} lec={bus.lec}): errors from earlier. "
                           "Check the wiring, press the board's reset and start again.")
        return stats

    def _read(self, checkers: dict[int, Checker], rate: int,
              on_frame: Callable[[Frame], None] | None = None):
        """Feed the PCB's frames to the checkers until the generation is over and nothing more
        comes. Returns (last GenStatus, number of unreadable lines, examples of them,
        problems of the whole run, bus problems per channel)."""
        end: GenStatus | None = None
        parse_errors = 0
        bad_lines: list[str] = []
        shared: list[str] = []
        bus: dict[int, list[str]] = {ch: [] for ch in checkers}
        quiet = 0                                      # empty waits in a row
        stall_time = max(STALL_TIME, 3 / rate if rate else 0.0)
        last_frame = next_gen_check = time.monotonic()

        while end is None or quiet < QUIET_STEPS:
            ev = self.pcb.recv(timeout=QUIET_STEP)
            now = time.monotonic()
            if isinstance(ev, Frame):
                quiet = 0
                last_frame = now
                if ev.ch in checkers:
                    checkers[ev.ch].feed(ev)
                    if on_frame:
                        on_frame(ev)
                else:
                    _add_example(shared, f"frame from the closed channel CAN{ev.ch}")
            elif ev is None:
                quiet += 1
            elif isinstance(ev, ParseError):
                parse_errors += 1
                _add_example(bad_lines, f"{ev.line[:40]!r} ({ev.why})")
            elif isinstance(ev, BusStatus) and ev.state != "ACTIVE" and ev.ch in bus:
                _add_example(bus[ev.ch], f"PCB {_bus_text(ev)}")

            # Look at the Nucleo now and then, not for every frame (that would be slow).
            if end is None and now >= next_gen_check:
                next_gen_check = now + QUIET_STEP
                for gen_ev in self.gen.drain():
                    if isinstance(gen_ev, GenStatus) and gen_ev.state in ("DONE", "STOPPED"):
                        end = gen_ev
                    elif isinstance(gen_ev, BusStatus) and gen_ev.state != "ACTIVE":
                        _add_example(shared, f"Nucleo {_bus_text(gen_ev)}")
                if end is None and now - last_frame > stall_time:
                    # No ACK, a broken wire, ... Also right if only the "DONE" line got
                    # damaged: then this returns the finished result.
                    end = self.gen.gen_stop(GEN_CH)
                    if end.state != "DONE":
                        shared.append(f"no frame arrived for {stall_time:.0f} s, generator stopped")
                if end is not None:
                    quiet = 0                          # the last frames may still be on their way
        return end, parse_errors, bad_lines, shared, bus


def _bus_text(b: BusStatus) -> str:
    return f"CAN{b.ch} went {b.state} (tec={b.tec} rec={b.rec} lec={b.lec})"


# ---------------------------------------------------------------------------
# Quick try on the real boards
# ---------------------------------------------------------------------------

QUICK_RUNS = (("classic 8 B", "t", 8), ("FD 64 B", "d", 15), ("FD+BRS 64 B", "b", 15))


def main() -> int:
    """1,000 frames of each type at maximum rate, read on both channels."""
    all_ok = True
    try:
        with Rig.open() as rig:
            print(f"PCB firmware {rig.pcb_fw}, Nucleo firmware {rig.gen_fw}\n")
            print(f"{'frames':<12} {'ch':>4} {'sent':>6} {'received':>9} {'lost':>5} {'rate/s':>9}")
            for name, frame_type, dlc in QUICK_RUNS:
                for r in rig.run(frame_type, 0x123, dlc, count=1000, rate=0):
                    rate = "-" if r.pcb_rate is None else f"{r.pcb_rate:.1f}"
                    print(f"{name:<12} CAN{r.ch} {r.sent:>6} {r.received:>9} {r.lost:>5} {rate:>9}"
                          f"  {'OK' if r.ok else 'FAIL'}")
                    for problem in r.problems:
                        print(f"{'':<12}   - {problem}")
                    all_ok = all_ok and r.ok
    except (CanLinkError, RigError) as e:
        print(f"error: {e}")
        return 1
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
