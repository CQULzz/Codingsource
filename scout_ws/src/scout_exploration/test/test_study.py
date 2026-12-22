"""Study invariants on locally sealed observations. Never starts ROS or motion."""
import json
from pathlib import Path

import pytest

from compare_closed_loop import archive, read
from compare_study import NAMES, selection, validate_order
from study_motion import summarize


DATA = Path(__file__).resolve().parents[3]/"evidence"


def test_three_arm_sort_and_dispatch():
    path = DATA/"sim/indoor_raw01/observations"
    if not (path/"metadata.yaml").exists():
        pytest.skip("requires archived Indoor HT and odometry")
    pytest.importorskip("grid_map_msgs.msg")
    from preflight_study import _branch, _cache
    from scout_navigation.engine import Engine
    from sim_snapshots import observations
    e = Engine(mode="exploration",sim_prior=True)
    for i,packet in enumerate(observations(path),1):
        e.ingest(*packet)
        if i == 10:
            break
    assert i == 10
    arms = [_branch(e,policy) for policy in NAMES]
    rows = [json.loads(json.dumps(a.plan(), allow_nan=False)) for a in arms]
    choices = [selection(x,p) for x,p in zip(rows,NAMES)]
    for field in ("menu_sha256","evidence_sha256","single_order_sha256"):
        assert len({x[field] for x in choices}) == 1
    assert len({_cache(a.graph)["sha256"] for a in arms}) == 1
    assert choices[0]["trials"] == choices[1]["trials"] == 0 < choices[2]["trials"]
    assert all(r["proposals"] == choices[2]["trials"] for r in choices)
    audit = rows[0]["exploration_choice"]["route_audit"]
    with pytest.raises(ValueError):
        validate_order(NAMES[0],audit["menu"],audit["ordered"][1:],audit["ingress_ticks"])


def test_real_arrivals_and_censoring():
    sim = DATA/"sim"
    if not (sim/"indoor_explorelongrvizpair39/sweep.json").exists():
        pytest.skip("requires original 39 s frozen pair trial")
    run = read(sim,"pair",archive(sim/"pair_rate_39s"))
    result = summarize(run,389)
    assert result["timing"]["signed_error_ticks"] == [0]*6
    assert (result["reached"],result["censored"]) == (6,1)
    assert result["successors"]["not_realized"] == 3
    prefix = summarize(dict(run,nav=run["nav"][:86],track=run["track"][:87]),86)
    assert prefix["successors"]["no_next_selection"] == 1
