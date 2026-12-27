"""canlink monitor: live table, one row per CAN ID (like cansniffer).

MonitorTable keeps the numbers (plain Python, tested without rich).
render() and run() draw it with `rich` (optional: pip install -e "tool[monitor]").

Times come from the board's hardware timestamps (time_us, start of frame):
  CYCLE = time between the last two frames of an ID (exact).
  RATE  = frames of an ID in the last second (counted, so bursts don't make it jump).
  AGE   = how long ago the ID was last seen. Needs "board time now", estimated as
          newest frame's time_us + (PC time now - PC time that frame arrived),
          because board time seems to stop when the bus is quiet.
"""

from __future__ import annotations

import importlib.util
import sys
import time
from collections import deque
from dataclasses import dataclass, field

from .protocol import BusStatus, Frame, Stats

RATE_WINDOW_US = 1_000_000   # RATE counts frames in this window
HIGHLIGHT_US = 1_000_000     # a changed byte stays highlighted this long
BYTES_PER_LINE = 16          # FD data wraps after this many bytes
REFRESH_S = 0.1              # redraw 10x per second
FILE_WIDTH = 160             # characters per line when the output goes to a file (no screen size there)


def rich_available() -> bool:
    return importlib.util.find_spec("rich") is not None


@dataclass
class _IdState:
    """Everything kept per (channel, ext, id)."""
    last: Frame
    count: int = 0
    cycle_us: int | None = None
    recent: deque = field(default_factory=deque)       # time_us of frames inside the rate window
    changed_at: list = field(default_factory=list)     # per byte: time_us it last changed (None = never)


@dataclass
class RowView:
    """One table row, ready to draw."""
    ch: int
    id: int
    ext: bool
    kind: str            # "CAN", "CAN RTR", "FD", "FD BRS", ... (+ " ESI")
    length: int          # data bytes (remote frames: their DLC)
    data: bytes
    changed: list        # per byte: highlight it?
    remote: bool
    count: int
    rate: int            # frames in the last second
    cycle_ms: float | None
    age_s: float


class MonitorTable:
    def __init__(self, channels, start_stats: dict | None = None):
        self.channels = list(channels)
        self.ids: dict[tuple, _IdState] = {}
        self.counts = {ch: 0 for ch in self.channels}
        self.bus: dict[int, BusStatus] = {}
        self.start_stats = dict(start_stats or {})     # board totals when the monitor started
        self.stats = dict(self.start_stats)
        self._ref_us = None                            # newest board time seen ...
        self._ref_pc = None                            # ... and the PC time it arrived

    # --- input --------------------------------------------------------------------
    def add(self, ev) -> None:
        if isinstance(ev, Frame):
            self._add_frame(ev)
        elif isinstance(ev, BusStatus):
            self.bus[ev.ch] = ev
        elif isinstance(ev, Stats):
            self.stats[ev.ch] = ev

    def add_all(self, events) -> None:
        for ev in events:
            self.add(ev)

    def _add_frame(self, f: Frame) -> None:
        t = f.time_us
        key = (f.ch, f.ext, f.id)
        st = self.ids.get(key)
        if st is None:
            st = self.ids[key] = _IdState(last=f, changed_at=[None] * len(f.data))
        else:
            st.cycle_us = t - st.last.time_us
            old = st.last.data
            if f.data != old:                          # mark the bytes that differ
                ch_at = st.changed_at[:len(f.data)] + [None] * (len(f.data) - len(st.changed_at))
                for i, b in enumerate(f.data):
                    if i >= len(old) or old[i] != b:
                        ch_at[i] = t
                st.changed_at = ch_at
            st.last = f
        st.count += 1
        st.recent.append(t)
        self.counts[f.ch] = self.counts.get(f.ch, 0) + 1
        if self._ref_us is None or t >= self._ref_us:
            self._ref_us = t
            self._ref_pc = f.pc_time if f.pc_time is not None else time.perf_counter()

    # --- output -------------------------------------------------------------------
    def board_now(self, pc_now: float) -> float | None:
        """Estimated board time (us) at PC time pc_now."""
        if self._ref_us is None:
            return None
        return self._ref_us + (pc_now - self._ref_pc) * 1e6

    def lost(self) -> int:
        """Frames/overflows lost on the board since the monitor started (both counters)."""
        total = 0
        for ch, s in self.stats.items():
            s0 = self.start_stats.get(ch)
            if s0 is not None:
                total += (s.hw_lost - s0.hw_lost) + (s.ring_drop - s0.ring_drop)
        return total

    def rows(self, pc_now: float) -> list[RowView]:
        now = self.board_now(pc_now)
        out = []
        for (ch, ext, id_), st in sorted(self.ids.items()):
            while st.recent and st.recent[0] <= now - RATE_WINDOW_US:
                st.recent.popleft()
            f = st.last
            kind = ("FD" if f.fd else "CAN") + " BRS" * f.brs + " RTR" * f.rtr + " ESI" * f.esi
            out.append(RowView(
                ch=ch, id=id_, ext=ext, kind=kind,
                length=f.get_dlc() if f.rtr else len(f.data),
                data=f.data,
                changed=[c is not None and now - c < HIGHLIGHT_US for c in st.changed_at],
                remote=f.rtr, count=st.count, rate=len(st.recent),
                cycle_ms=None if st.cycle_us is None else st.cycle_us / 1000,
                age_s=max(0.0, (now - f.time_us) / 1e6)))
        return out


# --- what fits on the screen (pure, tested) -------------------------------------------

def row_height(r: RowView, compact: bool) -> int:
    """Screen lines one row needs: FD data wraps every BYTES_PER_LINE bytes (compact: always 1)."""
    if compact or r.remote or not r.data:
        return 1
    return (len(r.data) + BYTES_PER_LINE - 1) // BYTES_PER_LINE


def max_offset(heights: list[int], budget: int) -> int:
    """Smallest first row that still fills the screen down to the last row (= 'End')."""
    used = 0
    for i in range(len(heights) - 1, -1, -1):
        used += heights[i]
        if used > budget:
            return min(i + 1, len(heights) - 1)
    return 0


def fit(heights: list[int], budget: int, offset: int) -> tuple[int, int]:
    """Rows [start, end) to show, starting at `offset` (clamped), filling at most `budget` lines.
    At least one row is shown, even if it is taller than the screen."""
    if not heights:
        return 0, 0
    start = max(0, min(offset, max_offset(heights, budget)))
    end, used = start, 0
    while end < len(heights) and (end == start or used + heights[end] <= budget):
        used += heights[end]
        end += 1
    return start, end


class View:
    """Scroll position + compact mode, changed by keys."""

    def __init__(self):
        self.offset = 0
        self.compact = False
        self.shown = (0, 0)        # rows [start, end) on screen after the last draw
        self.total = 0

    def key(self, k: str) -> bool:
        """Apply one key. Returns False for 'quit'."""
        page = max(1, self.shown[1] - self.shown[0])
        if k == "q":
            return False
        if k == "c":
            self.compact = not self.compact
        elif k == "up":
            self.offset = max(0, self.offset - 1)
        elif k == "down":
            self.offset += 1               # fit() clamps it at the end
        elif k == "pgup":
            self.offset = max(0, self.offset - page)
        elif k == "pgdn":
            self.offset += page
        elif k == "home":
            self.offset = 0
        elif k == "end":
            self.offset = 1 << 30
        return True


# --- keys (Windows console; elsewhere no keys, the table still fits the screen) --------

_ARROWS = {"H": "up", "P": "down", "I": "pgup", "Q": "pgdn", "G": "home", "O": "end"}


def read_keys() -> list[str]:
    """Keys pressed since the last call, without waiting."""
    try:
        import msvcrt
    except ImportError:
        return []
    keys = []
    while msvcrt.kbhit():
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):         # arrow/page keys come as two characters
            keys.append(_ARROWS.get(msvcrt.getwch(), ""))
        elif ch in ("q", "Q", "\x03"):
            keys.append("q")
        elif ch in ("c", "C"):
            keys.append("c")
    return keys


# --- drawing (needs rich) ------------------------------------------------------------

_STATE_STYLE = {"ACTIVE": "green", "WARNING": "yellow", "PASSIVE": "red", "BUSOFF": "bold red"}
CHROME_LINES = 5   # title + column header + separator line + 2 footer lines


def _data_text(r: RowView, compact: bool):
    from rich.text import Text
    if r.remote:
        return Text("remote request", style="dim")
    t = Text()
    shown = r.data[:BYTES_PER_LINE] if compact else r.data
    for i, b in enumerate(shown):
        if i:
            t.append("\n" if i % BYTES_PER_LINE == 0 else " ")
        t.append(f"{b:02X}", style="bold black on yellow" if r.changed[i] else None)
    if compact and len(r.data) > BYTES_PER_LINE:
        t.append(" …", style="dim")
    return t


def render(table: MonitorTable, pc_now: float, elapsed_s: float, title: str = "",
           view: View | None = None, height: int | None = None, show_keys: bool = True):
    """The whole screen: the ID table (only the rows that fit in `height` lines) + 2 footer lines.
    show_keys=False leaves out the key help (output to a file)."""
    from rich import box
    from rich.console import Group
    from rich.table import Table
    from rich.text import Text

    view = view or View()
    rows = table.rows(pc_now)
    heights = [row_height(r, view.compact) for r in rows]
    budget = 1 << 30 if height is None else max(1, height - CHROME_LINES)
    start, end = fit(heights, budget, view.offset)
    view.offset, view.shown, view.total = start, (start, end), len(rows)

    t = Table(title=title or None, box=box.SIMPLE_HEAD, show_edge=False, title_justify="left")
    for name, right in (("CH", True), ("ID", False), ("TYPE", False), ("LEN", True), ("DATA", False),
                        ("COUNT", True), ("RATE/s", True), ("CYCLE ms", True), ("AGE s", True)):
        t.add_column(name, justify="right" if right else "left", no_wrap=True)
    for r in rows[start:end]:
        stale = r.age_s > 2.0                          # not seen for a while -> grey
        t.add_row(str(r.ch), f"{r.id:08X}" if r.ext else f"{r.id:03X}", r.kind, str(r.length),
                  _data_text(r, view.compact), f"{r.count:,}", str(r.rate),
                  "-" if r.cycle_ms is None else f"{r.cycle_ms:.2f}", f"{r.age_s:.1f}",
                  style="dim" if stale else None)

    status = Text(no_wrap=True, overflow="ellipsis")
    for ch in table.channels:
        b = table.bus.get(ch)
        status.append(f"CAN{ch} ")
        if b is None:
            status.append("?", style="dim")
        else:
            status.append(b.state, style=_STATE_STYLE.get(b.state))
            status.append(f" tec={b.tec} rec={b.rec}" + (f" last error: {b.lec}" if b.lec != "NONE" else ""))
        status.append("   |   ")
    lost = table.lost()
    status.append(f"{sum(table.counts.values()):,} frames   lost: ")
    status.append(str(lost), style="bold red" if lost else None)
    status.append(f"   {elapsed_s:.1f} s")

    keys = Text(no_wrap=True, overflow="ellipsis", style="dim")
    shown = f"rows {start + 1}-{end} of {len(rows)}" if rows else "no frames yet"
    keys.append(shown)
    if show_keys:
        keys.append(f"   ↑↓ PgUp PgDn Home End scroll   c {'full' if view.compact else 'compact'}   q quit")
    return Group(t, status, keys)


def run(dev, table: MonitorTable, seconds: float | None = None, title: str = "", stop=None) -> None:
    """Full-screen table, fed with events and redrawn until q (or `seconds`, or the
    threading.Event `stop` is set)."""
    from rich.console import Console
    from rich.live import Live

    console = Console()
    if not console.is_terminal:
        console = Console(width=FILE_WIDTH)
        if hasattr(sys.stdout, "reconfigure"):
            # A file on Windows is not UTF-8: write '?' for a character it cannot store, don't crash.
            sys.stdout.reconfigure(errors="replace")
    view = View()
    started = time.monotonic()
    end = None if seconds is None else started + seconds

    def draw():
        return render(table, time.perf_counter(), time.monotonic() - started, title,
                      view, console.size.height if console.is_terminal else None,   # file: all rows
                      show_keys=console.is_terminal)

    # In a terminal: own full screen (like top/cansniffer) -> no scrolling, no flicker;
    # the normal terminal comes back on exit. Output to a file/pipe: the last table is printed.
    with Live(draw(), console=console, screen=console.is_terminal, auto_refresh=False) as live:
        next_draw = 0.0
        while not (stop and stop.is_set()) and (end is None or time.monotonic() < end):
            first = dev.recv(0.05)
            table.add_all(([first] if first is not None else []) + dev.drain())
            keys = read_keys()
            if not all(view.key(k) for k in keys):
                break
            if keys or time.monotonic() >= next_draw:   # keys -> redraw at once
                live.update(draw(), refresh=True)
                next_draw = time.monotonic() + REFRESH_S
