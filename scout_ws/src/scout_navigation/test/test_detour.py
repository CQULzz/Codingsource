"""Run the recorded narrow-gap mission through the first different decision."""
from pathlib import Path
import json

import pytest

from scout_navigation.engine import Engine


def test_default_prefix_and_validation():
    assert Engine(sim_prior=True).prefix_profile=="progress"
    with pytest.raises(ValueError):
        Engine(sim_prior=True,prefix_profile="unknown")


def test_full_cdr_until_first_detour(capsys):
    folder=Path(__file__).resolve().parents[3]/"evidence/sim/indoor_door_baseline01"
    if not (folder/"rejection_cdr.zip").is_file():
        pytest.skip("requires full recorded Indoor CDR")
    pytest.importorskip("grid_map_msgs.msg")
    from check_detour import run
    run(folder)
    lines=[json.loads(row) for row in capsys.readouterr().out.splitlines()]
    assert len(lines)==46 and all(row["same"] for row in lines[1:45])
    last=lines[-1]
    assert last["version"]==45 and last["progress"]["status"]=="no_verified_prefix"
    new=last["detour"]
    assert new["status"]=="verified_prefix" and new["prefix_source"]=="observation_detour"
    assert new["detour_proof"]["progress_m"]<0 and new["detour_proof"]["novel_frontier"]>0
    assert new["swept_measured_cells"]+new["swept_prior_cells"]==new["swept_support_cells"]
    assert new["detour_proof"]["return_end"][:3]==new["detour_proof"]["root"][:3]
    assert not new["at_final_goal"]
