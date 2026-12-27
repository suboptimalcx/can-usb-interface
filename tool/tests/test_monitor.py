"""Tests for canlink monitor: the table logic (no rich needed) and the whole command."""

import io
import sys

import pytest

from canlink import cli, monitor
from canlink.device import CanDevice
from canlink.monitor import MonitorTable
from canlink.protocol import BusStatus, Frame, Stats
from fake_board import FakeBoard   # tests/fake_board.py


def fr(t_us, data=b"\x01\x02\x03", ch=1, id=0x123, pc=None, **kw):
    """A received frame at board time t_us; by default it 'arrived' at the same PC time."""
    return Frame(ch=ch, id=id, data=data, time_us=t_us, pc_time=t_us / 1e6 if pc is None else pc, **kw)


def only_row(table, pc_now):
    rows = table.rows(pc_now)
    assert len(rows) == 1
    return rows[0]


# --- table logic ----------------------------------------------------------------------

def test_cycle_is_gap_of_last_two_frames():
    t = MonitorTable([1])
    for us in (0, 10_000, 30_000):
        t.add(fr(us))
    r = only_row(t, 0.03)
    assert r.cycle_ms == 20.0
    assert r.count == 3


def test_first_frame_has_no_cycle():
    t = MonitorTable([1])
    t.add(fr(5_000))
    assert only_row(t, 0.005).cycle_ms is None


def test_rate_counts_frames_of_the_last_second():
    t = MonitorTable([1])
    for i in range(300):                              # every 10 ms for 3 s
        t.add(fr(i * 10_000))
    assert only_row(t, 2.99).rate == 100
    assert only_row(t, 3.5).rate == 49                # stopped: the window empties
    assert only_row(t, 5.0).rate == 0


def test_rate_is_not_fooled_by_bursts():
    t = MonitorTable([1])
    for burst in range(10):                           # 5 frames back-to-back every 100 ms
        for k in range(5):
            t.add(fr(burst * 100_000 + k * 200))
    assert only_row(t, 0.95).rate == 50


def test_age_uses_estimated_board_time():
    t = MonitorTable([1])
    t.add(fr(2_000_000, pc=100.0))                    # board 2 s, arrived at PC 100 s
    assert only_row(t, 100.0).age_s == 0.0
    assert only_row(t, 103.5).age_s == pytest.approx(3.5)


def test_age_of_quiet_id_grows_while_others_talk():
    t = MonitorTable([1])
    t.add(fr(0, id=0x100))
    t.add(fr(4_000_000, id=0x200))
    rows = {r.id: r for r in t.rows(4.0)}
    assert rows[0x100].age_s == pytest.approx(4.0)
    assert rows[0x200].age_s == 0.0


def test_changed_bytes_are_highlighted_for_a_second():
    t = MonitorTable([1])
    t.add(fr(0, b"\x01\x02\x03"))
    assert only_row(t, 0.0).changed == [False, False, False]   # first frame: nothing "changed"
    t.add(fr(100_000, b"\x01\xFF\x03"))
    assert only_row(t, 0.1).changed == [False, True, False]
    t.add(fr(200_000, b"\x01\xFF\x03"))                        # same data: stays lit...
    assert only_row(t, 0.2).changed == [False, True, False]
    assert only_row(t, 1.2).changed == [False, False, False]   # ...until 1 s has passed


def test_longer_data_marks_new_bytes():
    t = MonitorTable([1])
    t.add(fr(0, b"\x01"))
    t.add(fr(1_000, b"\x01\x02\x03"))
    assert only_row(t, 0.001).changed == [False, True, True]
    t.add(fr(2_000, b"\x01"))
    assert only_row(t, 0.002).changed == [False]


def test_rows_per_channel_and_id_sorted():
    t = MonitorTable([1, 2])
    t.add(fr(0, ch=2, id=0x100))
    t.add(fr(1, ch=1, id=0x200))
    t.add(fr(2, ch=1, id=0x100))
    t.add(fr(3, ch=1, id=0x100, ext=True))
    keys = [(r.ch, r.ext, r.id) for r in t.rows(0.0)]
    assert keys == [(1, False, 0x100), (1, False, 0x200), (1, True, 0x100), (2, False, 0x100)]
    assert t.counts == {1: 3, 2: 1}


def test_kind_and_length():
    t = MonitorTable([1])
    t.add(fr(0, data=bytes(12), id=1, fd=True, brs=True))
    t.add(fr(0, data=b"", id=2, rtr=True, dlc=5))
    rows = {r.id: r for r in t.rows(0.0)}
    assert (rows[1].kind, rows[1].length) == ("FD BRS", 12)
    assert (rows[2].kind, rows[2].length, rows[2].remote) == ("CAN RTR", 5, True)


def test_bus_state_and_losses():
    start = {1: Stats(1, hw_lost=2, ring_drop=10, tx_full=0)}
    t = MonitorTable([1], start)
    assert t.lost() == 0
    t.add(BusStatus(1, "PASSIVE", 128, 0, "ACK"))
    t.add(Stats(1, hw_lost=3, ring_drop=14, tx_full=5))
    assert t.bus[1].state == "PASSIVE"
    assert t.lost() == 5                              # tx_full is not a loss


# --- what fits on the screen -------------------------------------------------------------

def view_row(n_bytes, remote=False):
    return monitor.RowView(ch=1, id=1, ext=False, kind="FD", length=n_bytes, data=bytes(n_bytes),
                           changed=[False] * n_bytes, remote=remote, count=1, rate=0,
                           cycle_ms=None, age_s=0.0)


def test_row_height():
    assert monitor.row_height(view_row(8), False) == 1
    assert monitor.row_height(view_row(16), False) == 1
    assert monitor.row_height(view_row(20), False) == 2
    assert monitor.row_height(view_row(64), False) == 4
    assert monitor.row_height(view_row(64), True) == 1          # compact
    assert monitor.row_height(view_row(0), False) == 1
    assert monitor.row_height(view_row(0, remote=True), False) == 1


def test_fit_fills_the_budget():
    h = [1, 4, 4, 1, 1]
    assert monitor.fit(h, 10, 0) == (0, 4)          # 1+4+4+1 = 10
    assert monitor.fit(h, 5, 0) == (0, 2)
    assert monitor.fit(h, 100, 0) == (0, 5)
    assert monitor.fit([], 10, 0) == (0, 0)


def test_fit_clamps_offset_at_the_end():
    h = [1] * 10
    assert monitor.fit(h, 4, 3) == (3, 7)
    assert monitor.fit(h, 4, 99) == (6, 10)         # 'End': the last 4 rows, screen stays full
    assert monitor.fit([1, 1], 10, 5) == (0, 2)     # everything fits -> no scrolling


def test_fit_shows_one_row_even_if_too_tall():
    assert monitor.fit([4, 4], 2, 0) == (0, 1)
    assert monitor.fit([4, 4], 2, 9) == (1, 2)


def test_view_keys():
    v = monitor.View()
    v.shown = (0, 5)
    v.key("down"); v.key("down")
    assert v.offset == 2
    v.key("up")
    assert v.offset == 1
    v.key("pgdn")
    assert v.offset == 6                            # one page = rows on screen
    v.key("pgup"); v.key("pgup")
    assert v.offset == 0                            # never below 0
    v.key("end")
    assert v.offset > 1000                          # fit() clamps it
    v.key("home")
    assert v.offset == 0
    v.key("c")
    assert v.compact
    assert v.key("q") is False


# --- drawing ---------------------------------------------------------------------------

def _many_ids(n, data=bytes(64)):
    t = MonitorTable([1])
    for i in range(n):
        t.add(fr(0, data=data, id=i, fd=True))
    return t


def test_render_fits_height():
    pytest.importorskip("rich")
    from rich.console import Console
    t = _many_ids(30)                                    # 30 rows x 4 lines
    v = monitor.View()
    con = Console(record=True, width=160)
    con.print(monitor.render(t, 0.0, 1.0, "title", v, height=25))
    out = con.export_text()
    assert v.shown == (0, 5)                             # 20 lines / 4 per row
    assert len(out.splitlines()) <= 25
    assert "rows 1-5 of 30" in out


def test_render_compact_and_scrolled():
    pytest.importorskip("rich")
    from rich.console import Console
    t = _many_ids(30)
    v = monitor.View()
    v.compact = True
    v.offset = 99                                        # 'End'
    con = Console(record=True, width=160)
    con.print(monitor.render(t, 0.0, 1.0, "title", v, height=25))
    out = con.export_text()
    assert v.shown == (10, 30)                           # 20 rows of 1 line, the last ones
    assert "rows 11-30 of 30" in out and "…" in out
    assert len(out.splitlines()) <= 25


def test_render_shows_rows_and_status():
    pytest.importorskip("rich")
    from rich.console import Console
    t = MonitorTable([1, 2])
    t.add(fr(0, data=bytes(range(20)), id=0x12345678, ext=True, fd=True, brs=True))
    t.add(BusStatus(1, "ACTIVE", 0, 0, "NONE"))
    con = Console(record=True, width=140)
    con.print(monitor.render(t, 0.0, 1.0, "title"))
    out = con.export_text()
    assert "12345678" in out and "FD BRS" in out
    assert "00 01 02" in out and "\n" in out.split("0F")[1]   # wraps after 16 bytes
    assert "CAN1 ACTIVE" in out and "CAN2 ?" in out


# --- whole command ---------------------------------------------------------------------

@pytest.fixture
def board(monkeypatch):
    b = FakeBoard()
    monkeypatch.setattr(cli, "open_device", lambda args: CanDevice(ser=b))
    return b


def test_monitor_command(board, capsys):
    pytest.importorskip("rich")
    board.script["2O"] = [["", "2t1232AABB00000064", "2t1232AACC00002774"]]
    assert cli.main(["monitor", "-c", "2", "-t", "0.3"]) == 0
    out = capsys.readouterr()
    assert "123" in out.out and "AA CC" in out.out
    assert "CAN2: 2 frames" in out.err
    w = board.written
    assert w.index("2M0") < w.index("2O")


@pytest.mark.parametrize("encoding", ["cp1250", "ascii"])
def test_monitor_output_to_a_file(board, monkeypatch, capsys, encoding):
    """Redirected output on Windows is not UTF-8: no arrows, no crash, and the summary still comes."""
    pytest.importorskip("rich")
    board.script["1O"] = [["", *[f"1b{i:03X}F" + "AB" * 64 + "00000064" for i in range(0x100, 0x124)]]]
    file = io.TextIOWrapper(io.BytesIO(), encoding=encoding)
    monkeypatch.setattr(sys, "stdout", file)
    assert cli.main(["monitor", "-c", "1", "-t", "0.2"]) == 0
    file.flush()
    text = file.buffer.getvalue().decode(encoding)
    assert "100" in text and "123" in text and "rows 1-36 of 36" in text      # not cut to a screen size
    assert "scroll" not in text                       # key help is useless in a file
    assert "CAN1: 36 frames" in capsys.readouterr().err


def test_monitor_without_rich(board, capsys, monkeypatch):
    monkeypatch.setattr(monitor, "rich_available", lambda: False)
    assert cli.main(["monitor"]) == 1
    assert "pip install" in capsys.readouterr().err
    assert board.written == []                        # didn't even connect
