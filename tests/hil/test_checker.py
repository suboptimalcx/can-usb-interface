"""Tests the Checker itself with fake frames: it must notice every kind of error.
No hardware needed:   python -m pytest tests/hil/test_checker.py"""

import csv
from dataclasses import replace

import pytest

from canlink import Frame, dlc_to_len, parse_line
from rig import Checker, Result, save_csv

COUNT = 100


def good_frame(number, frame_type="t", dlc=8, id=0x123):
    """Frame `number` exactly as the Nucleo sends it, one every 1000 us."""
    kind = frame_type.lower()
    data = number.to_bytes(4, "big") + bytes(range(4, dlc_to_len(dlc)))
    return Frame(ch=1, id=id, data=data, ext=frame_type.isupper(), fd=kind in "db", brs=kind == "b",
                 time_us=5000 + 1000 * number)


def good_frames():
    return [good_frame(n) for n in range(COUNT)]


def check(frames, count=COUNT, frame_type="t", dlc=8, id=0x123):
    checker = Checker(1, frame_type, id, dlc, count)
    for f in frames:
        checker.feed(f)
    return checker


def counts(c, sent=COUNT):
    return {"lost": c.lost(sent), "damaged": c.damaged, "doubled": c.doubled, "wrong_order": c.wrong_order,
            "time_errors": c.time_errors}


NO_ERRORS = {"lost": 0, "damaged": 0, "doubled": 0, "wrong_order": 0, "time_errors": 0}


def doubled_frame(number):
    """Frame `number` sent a second time: same content, a little later."""
    f = good_frame(number)
    return replace(f, time_us=f.time_us + 500)


def swap_numbers(frames, a, b):
    """Swap the content of two frames. Their times stay as they are, so only the order is wrong."""
    frames[a].data, frames[b].data = frames[b].data, frames[a].data


# --- nothing wrong -> no complaint --------------------------------------------

@pytest.mark.parametrize("frame_type, dlc, id", [
    ("t", 8, 0x123), ("t", 4, 0x000), ("T", 8, 0x1FFFFFFF),
    ("d", 15, 0x7FF), ("D", 9, 0x123), ("b", 15, 0x123), ("B", 8, 0x18FF50E5),
])
def test_perfect_run(frame_type, dlc, id):
    c = check([good_frame(n, frame_type, dlc, id) for n in range(COUNT)],
              frame_type=frame_type, dlc=dlc, id=id)
    assert c.problems(COUNT) == []
    assert counts(c) == NO_ERRORS
    assert c.received == COUNT


def test_example_line_from_the_spec():
    """Real text line, third frame with 8 bytes (docs/protocol.md section 9)."""
    lines = ["1t12380000000004050607000003E8", "1t12380000000104050607000007D0", "1t1238000000020405060700000BB8"]
    c = check([parse_line(line) for line in lines], count=3)
    assert c.problems(3) == []


def test_rate_from_timestamps():
    assert check(good_frames()).rate() == pytest.approx(1000)
    assert check([]).rate() is None
    assert check([good_frame(0)]).rate() is None


# --- the five basic errors ----------------------------------------------------

def test_one_missing():
    frames = good_frames()
    del frames[41]
    c = check(frames)
    assert counts(c) == {**NO_ERRORS, "lost": 1}
    assert c.problems(COUNT) == ["1 lost: 41"]


def test_one_damaged():
    frames = good_frames()
    frames[41].data = bytes.fromhex("00000029 04 05 FF 07")
    c = check(frames)
    assert counts(c) == {**NO_ERRORS, "damaged": 1}         # it did arrive: damaged, not lost
    assert c.problems(COUNT) == ["1 damaged: frame 41: bytes 4+ are 04 05 ff 07"]


def test_one_doubled():
    frames = good_frames()
    frames.insert(42, doubled_frame(41))
    c = check(frames)
    assert counts(c) == {**NO_ERRORS, "doubled": 1}         # not lost, not wrong order
    assert c.problems(COUNT) == ["1 received twice: 41"]


def test_wrong_order():
    frames = good_frames()
    swap_numbers(frames, 41, 42)
    c = check(frames)
    assert counts(c) == {**NO_ERRORS, "wrong_order": 1}     # all arrived, so nothing is lost
    assert c.problems(COUNT) == ["1 in wrong order: 41 after 42"]


def test_last_ones_missing():
    c = check(good_frames()[:-3])
    assert counts(c) == {**NO_ERRORS, "lost": 3}
    assert c.problems(COUNT) == ["3 lost: 97-99"]


# --- time stamps ----------------------------------------------------------------

def test_time_goes_back():
    frames = good_frames()                                   # frame 40 has time 45000
    frames[41].time_us = 44_999
    c = check(frames)
    assert counts(c) == {**NO_ERRORS, "time_errors": 1}
    assert c.problems(COUNT) == ["1 time errors: 44999 us after 45000 us"]


def test_time_stands_still():
    frames = good_frames()
    for f in frames:
        f.time_us = 5000
    assert counts(check(frames)) == {**NO_ERRORS, "time_errors": COUNT - 1}


# --- more ways to go wrong ------------------------------------------------------

def test_first_ones_missing():
    assert check(good_frames()[2:]).problems(COUNT) == ["2 lost: 0-1"]


def test_nothing_arrived():
    c = check([])
    assert counts(c) == {**NO_ERRORS, "lost": COUNT}
    assert c.problems(COUNT) == ["100 lost: 0-99"]


def test_long_list_of_gaps_is_cut():
    c = check(good_frames()[::2])                            # every second frame missing
    assert c.problems(COUNT) == ["50 lost: 1, 3, 5, 7, 9, ..."]


@pytest.mark.parametrize("change", [
    {"id": 0x124},
    {"ext": True},
    {"rtr": True},
    {"fd": True},
    {"fd": True, "brs": True},
    {"data": good_frame(41).data[:7]},
    {"data": b""},
])
def test_wrong_id_type_or_length(change):
    frames = good_frames()
    frames[41] = replace(frames[41], **change)
    c = check(frames)
    # Not the frame we asked for, so frame 41 itself never arrived.
    assert counts(c) == {**NO_ERRORS, "damaged": 1, "lost": 1}


def test_damaged_number_too_big():
    frames = good_frames()
    frames[41].data = b"\xFF" + frames[41].data[1:]
    assert counts(check(frames)) == {**NO_ERRORS, "damaged": 1, "lost": 1}


def test_damaged_number_that_looks_real():
    """Frame 41 claims to be 43: seen as '41 lost' and '43 twice'. Still a complaint."""
    frames = good_frames()
    frames[41].data = good_frame(43).data
    c = check(frames)
    assert c.lost(COUNT) == 1
    assert c.doubled == 1


def test_several_errors_at_once():
    frames = good_frames()
    frames[70].data = frames[70].data[:4] + bytes(4)         # damaged
    swap_numbers(frames, 50, 51)                             # wrong order
    frames[60].time_us = 0                                   # time went back
    frames.insert(31, doubled_frame(30))                     # doubled
    del frames[10:12]                                        # lost
    c = check(frames[:-1])                                   # last one lost
    assert counts(c) == {"lost": 3, "damaged": 1, "doubled": 1, "wrong_order": 1, "time_errors": 1}
    assert len(c.problems(COUNT)) == 5


def test_generator_stopped_early():
    """Only 60 of 100 were really sent: the other 40 are not lost."""
    assert check(good_frames()[:60]).problems(sent=60) == []


def test_count_is_needed():
    with pytest.raises(ValueError):
        Checker(1, "t", 0x123, 8, count=0)


# --- CSV ----------------------------------------------------------------------

def test_save_csv(tmp_path):
    r = Result(date="2026-12-26T12:00:00", pcb_fw="0.1.0", gen_fw="0.1.0",
               build="Release", channels="1+2", ch=1, frame_type="t", id=0x123, dlc=8, count=100, rate=0,
               sent=100, received=99, lost=1, damaged=0, doubled=0, wrong_order=0, time_errors=0,
               hw_lost=0, ring_drop=1, parse_errors=0, events_dropped=0, gen_rate=4170.0, pcb_rate=4170.1,
               problems=["1 lost: 41", "ring_drop +1"])
    path = tmp_path / "results" / "test.csv"                 # the folder does not exist yet
    save_csv(path, [r])
    save_csv(path, [replace(r, ch=2, problems=[])])          # added to the same file

    with path.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))                    # fails if the header came twice
    assert [row["ch"] for row in rows] == ["1", "2"]
    assert rows[0]["lost"] == "1"
    assert rows[0]["problems"] == "1 lost: 41 | ring_drop +1"
    assert rows[1]["problems"] == ""
    assert not r.ok
