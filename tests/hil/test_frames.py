"""Hardware tests 1 + 2: every kind of frame arrives correctly, and silent mode receives.

    python -m pytest tests/hil/test_frames.py

Wiring: Nucleo -> PCB CAN1 and CAN2 on one bus, so both channels see every frame.
"""

from dataclasses import replace

import pytest

from canlink import Frame, dlc_to_len
from rig import GEN_CH

DATA_TYPES = "tTdDbB"               # t classic, d FD, b FD+BRS, capital letter = extended ID
ALL_TYPES = DATA_TYPES + "rR"       # r = remote frame: has a length, but no data


def max_dlc(frame_type):
    return 15 if frame_type in "dDbB" else 8


def mixed_bytes(n):
    """n bytes that are all different, so swapped or shifted bytes are noticed."""
    return bytes((11 + 37 * i) % 256 for i in range(n))


def make_frame(frame_type, dlc, id=0x123, data=None):
    kind = frame_type.lower()
    f = Frame(ch=GEN_CH, id=id, ext=frame_type.isupper(), rtr=kind == "r", fd=kind in "db", brs=kind == "b")
    if f.rtr:
        f.dlc = dlc
    else:
        f.data = mixed_bytes(dlc_to_len(dlc)) if data is None else data
    return f


@pytest.fixture
def open_rig(rig):
    """Both PCB channels and the Nucleo's channel open. Fresh for every test, so one failed
    test cannot spoil the next one."""
    try:
        rig._open_channels((1, 2))
        rig.pcb.drain()
        yield rig
    finally:
        rig._close_channels()


def send_and_check(rig, frame):
    """The Nucleo sends one frame. CAN1 and CAN2 must each report exactly this frame, once."""
    rig.gen.send(frame)
    got = []
    while len(got) < 2 and (event := rig.pcb.recv(timeout=0.5)) is not None:
        got.append(event)
    got += rig.pcb.collect(0.02)                     # nothing more may come

    # Compare every field except the time, which cannot be known in advance.
    got = [replace(e, time_us=None) if isinstance(e, Frame) else e for e in got]
    assert replace(frame, ch=1) in got
    assert replace(frame, ch=2) in got
    assert len(got) == 2


# --- test 1: correctness ---------------------------------------------------------

@pytest.mark.parametrize("frame_type, dlc", [(t, dlc) for t in ALL_TYPES for dlc in range(max_dlc(t) + 1)])
def test_every_type_and_length(open_rig, frame_type, dlc):
    send_and_check(open_rig, make_frame(frame_type, dlc))


@pytest.mark.parametrize("which", ["lowest", "highest"])
@pytest.mark.parametrize("frame_type", ALL_TYPES)
def test_edge_ids(open_rig, frame_type, which):
    highest = 0x1FFFFFFF if frame_type.isupper() else 0x7FF
    send_and_check(open_rig, make_frame(frame_type, dlc=8, id=0 if which == "lowest" else highest))


@pytest.mark.parametrize("byte", [0x00, 0xFF, 0x55, 0xAA], ids=lambda b: f"{b:02X}")
@pytest.mark.parametrize("frame_type", DATA_TYPES)
def test_data_patterns(open_rig, frame_type, byte):
    """Longest frame of the type, filled with one value (mixed data: test_every_type_and_length)."""
    dlc = max_dlc(frame_type)
    send_and_check(open_rig, make_frame(frame_type, dlc, data=bytes([byte]) * dlc_to_len(dlc)))


# --- test 2: silent mode ---------------------------------------------------------

def test_silent_channel_receives(rig):
    """CAN1 only listens, CAN2 is normal and sends the ACK: both must receive all frames."""
    results = rig.run("t", 0x123, dlc=8, count=100, rate=1000, channels=(1, 2), silent=(1,))
    assert {r.ch: r.problems for r in results} == {1: [], 2: []}
    assert {r.ch: r.received for r in results} == {1: 100, 2: 100}
