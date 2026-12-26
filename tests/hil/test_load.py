"""Hardware test 3: full load. 100,000 frames per type as fast as the bus allows, none may be lost.

    python -m pytest tests/hil/test_load.py -v        (about 12 minutes)

Every result, good or bad, is added to results/test_load.csv.

Wiring: Nucleo -> PCB CAN1 and CAN2 on one bus. A closed channel takes no part.
FD+BRS: the Nucleo's transceiver works above its rating (1 Mbit/s), on a short bench cable.
"""

from pathlib import Path

import pytest

from rig import save_csv

COUNT = 100_000
CSV_FILE = Path(__file__).parent / "results" / "test_load.csv"

STD_ID = 0x123
EXT_ID = 0x12345678


@pytest.mark.parametrize("channels", [(1,), (2,), (1, 2)], ids=["CAN1", "CAN2", "both"])
@pytest.mark.parametrize("frame_type, id, dlc", [
    pytest.param("t", STD_ID, 8, id="classic-8B"),
    pytest.param("T", EXT_ID, 8, id="classic-extended-8B"),
    pytest.param("t", STD_ID, 4, id="classic-4B"),          # shortest frames: most per second in classic CAN
    pytest.param("d", STD_ID, 15, id="FD-64B"),
    pytest.param("b", STD_ID, 8, id="FD+BRS-8B"),           # most frames per second of all
    pytest.param("b", STD_ID, 15, id="FD+BRS-64B"),         # most data over USB
])
def test_no_losses_at_full_load(rig, frame_type, id, dlc, channels):
    results = rig.run(frame_type, id, dlc, COUNT, rate=0, channels=channels)
    save_csv(CSV_FILE, results)                             # before the check: failures are results too
    assert {r.ch: r.problems for r in results} == {ch: [] for ch in channels}
    assert {r.ch: r.received for r in results} == {ch: COUNT for ch in channels}
