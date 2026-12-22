"""No artificial terrain: inspect registered HT cells and recorded Indoor scans."""
from pathlib import Path

import pytest
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine
from scout_exploration import decide
from scout_exploration.traditional import CARDINAL, boundary, regions

EVIDENCE = Path(__file__).resolve().parents[3] / "evidence"


def test_measured_frontier_masks_and_tile_seams():
    file = EVIDENCE/"perception/registered/frame_0035.npz"
    if not file.exists():
        pytest.skip("requires registered 16_40_20 frame 35")
    e = Engine(mode="exploration")
    e.ingest(*load_packet(file))
    m = e.mission
    direct = set(m.direct)
    unknown_edge = {(x,y) for x,y in direct if any(
        (x+i,y+j) not in m.seen and (x+i,y+j) not in m.veto for i,j in CARDINAL)}
    parts = list(regions(m))
    assert parts and unknown_edge == boundary(m) == set().union(*parts)
    assert sum(map(len,parts)) == len(unknown_edge)
    assert not (unknown_edge & m.hard) and not m.prior
    with pytest.raises(ValueError):
        decide(m,e.graph,policy="frontier_nearest_ticks",sense_ns=200_000_000)
    d = decide(m,e.graph,policy="frontier_nearest_ticks",bridge=e.bridge)
    assert not d["bootstrap"] and d["continuation_trials"] == 0
    assert d["frontiers"]["edge_cells"] == len(unknown_edge)
    if d["plan"]:
        assert d["choice"]["frontier"]["edge"] in unknown_edge
        assert d["choice"]["end"][:2] in direct


def test_same_observation_and_control_budget():
    path = EVIDENCE/"sim/indoor_raw01/observations"
    if not (path/"metadata.yaml").exists():
        pytest.skip("requires archived Indoor paired observations")
    pytest.importorskip("grid_map_msgs.msg")
    from sim_snapshots import observations
    from traditional_audit import compare_prefix
    engine = Engine(mode="exploration",sim_prior=True)
    for i,packet in enumerate(observations(path),1):
        engine.ingest(*packet)
        if i == 1:
            first = compare_prefix(engine)
            for a in first["arms"].values():
                assert a["bootstrap"] and not a["frontier"] and a["end"] == first["rate_path_ticks"]
        if i == 10:
            outcome = compare_prefix(engine)
            break
    arms = outcome["arms"]
    assert len({x["evidence_sha256"] for x in arms.values()}) == 1
    assert all(not x["bootstrap"] and x["control_ticks"] <= 150 for x in arms.values())
    front = arms["frontier_nearest_ticks"]
    regions_found = front["audit"]["frontiers"]
    assert front["frontier"] and regions_found["visible_regions"] > 0
    assert regions_found["reserved_near"] in [r["xy"] for r in regions_found["nominated"]]
    assert len(regions_found["nominated"]) <= 4
    assert arms["nearest_ticks"]["audit"]["menu"] == arms["gain_ticks"]["audit"]["menu"]
