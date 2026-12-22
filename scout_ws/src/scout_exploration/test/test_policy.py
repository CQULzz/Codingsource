"""Small contract checks. The route test requires a real local perception file."""
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
from scout_navigation import Mission
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine
from scout_navigation.explore import frontier
from scout_exploration import coverage, decide, report
from scout_exploration.policy import _cause


def test_empty_and_task_isolation():
    m = Mission("check", (0, 0, 0, 0), sim_prior=True)
    other = Mission("check", (0, 0, 0, 0))
    assert coverage(m)["prior_cells"] > 0
    assert coverage(m)["measured_cells"] == 0
    graph = SimpleNamespace(m=m)
    assert decide(m, graph)["status"] == "waiting_observation"
    with pytest.raises(ValueError):
        decide(other, graph)
    with pytest.raises(ValueError):
        decide(m, graph, budget_ns=0)
    assert not report(m, None, "stalled")


def test_diagnostic_classes():
    m = Mission("check", (0, 0, 0, 0))
    m.hard.add((0, 1))
    assert _cause(m, "obstacle", (0, 1)) == "hard_obstacle"
    assert _cause(m, "obstacle", (0, 2)) == "temporary_veto"
    assert _cause(m, "unknown", (0, 3)) == "insufficient_evidence"
    assert _cause(m, "direction", None) == "direction_rejected"


def test_registered_packet_and_injected_feedback():
    base = Path(__file__).resolve().parents[3] / "evidence/perception/registered"
    path = Path(os.getenv("SCOUT_REGISTRATION_35", base / "frame_0035.npz"))
    if not path.is_file():
        pytest.skip("Requires the 16_40_20 registered frame 35 from scout_perception")
    packet, xyz = load_packet(path)
    assert {"hard", "fresh", "me"} <= packet.keys()
    e = Engine(mode="exploration")
    e.ingest(packet, xyz)
    assert e.bridge
    m, g = e.mission, e.graph
    counts = coverage(m)
    assert counts["measured_cells"] == packet["me"].sum()
    assert counts["hard_cells"] == packet["hard"].sum()
    assert counts["veto_cells"] == packet["ob"].sum()
    assert counts["measured_cells"] > packet["fresh"].sum()
    assert counts["prior_cells"] == 0
    for policy in ("rate", "pair", "approx", "gain", "nearest"):
        d = decide(m, g, policy=policy)
        assert d["status"] == "selected"
        from replay_decisions import same_menu
        assert d["choice"]["same_menu"] == same_menu(m, d)
        if policy in ("rate", "approx"):
            assert not d["choice"]["same_menu"]["first_diff_" + policy]
        assert d["coverage"] == counts
        assert d["plan"]["start"] == m.root
        assert d["plan"]["end"] == d["choice"]["end"]
        assert d["plan"]["end"][:2] != m.root[:2]
        assert m.layer.replay(m.root, d["plan"]["word"], audit=True)["ok"]
        for row in d["candidates"]:
            xy = row["end"][:2]
            gain = frontier(m, xy)
            assert len(gain) == row["gain"]
            assert not (gain & (m.seen | m.veto))
            if row["next_goal"]:
                union = gain | frontier(m, row["next_goal"][:2])
                assert len(union) == row["predicted_union"]
                assert row["total_ns"] <= d["budget_ns"]
                if policy == "pair":
                    proof = m.layer.replay(row["end"], row["next_word"], audit=True)
                    assert proof["ok"] and proof["end"] == row["next_end"]
                else:
                    assert policy == "approx" and row["continuation"] == "lower_bound"
    assert decide(m, g, budget_ns=1)["plan"] is None
    before = d["choice"]["end"][:2]
    # Inject a terminal event for this API check only. No motion is claimed.
    with pytest.raises(ValueError):
        report(Mission(m.task, m.start), d, "stalled")
    assert report(m, d, "stalled")
    assert not report(m, d, "stalled")
    after = decide(m, g, policy="nearest")
    assert after["cooling_sites"] > 0
    assert all(r["end"][:2] != before for r in after["candidates"])
    assert coverage(m) == counts


def test_local_return_geometry():
    from scout_exploration.escape import _bypasses_goal, _departure
    u, root = (20, 0, 0, 1), (0, 0, 0, 0)
    assert _departure(u, "++++F") == (0, 1)
    assert not _bypasses_goal(u, "F"*12, "R"*32, root, .32)
    assert not _bypasses_goal(u, "R"*20+"++++"+"F"*20, "R"*20, root, .32)
    assert _bypasses_goal(u, "++++"+"F"*20, "++++"+"F"*20+"++++"+"F"*20, root, .32)


def test_escape_and_bootstrap_on_indoor():
    path = Path(__file__).resolve().parents[3] / "evidence/sim/indoor_raw01/observations"
    if not (path / "metadata.yaml").is_file():
        pytest.skip("Requires the archived Indoor GridMap and Odometry messages")
    pytest.importorskip("grid_map_msgs.msg")
    from sim_snapshots import observations
    packet, xyz, gear = next(observations(path))
    e = Engine(mode="exploration", sim_prior=True)
    e.ingest(packet, xyz, gear)
    m, g = e.mission, e.graph
    assert e.bridge and not g.sites and m.prior
    before = coverage(m)
    d = decide(m, g)
    assert d["bootstrap"] and d["choice"]["bootstrap"] and not d["choice"]["unvisited"]
    assert d["choice"]["same_menu"]["approx_next"] is None
    assert d["plan"]["word"] == d["bootstrap_proof"]["approach"]
    assert not g.sites and coverage(m) == before
    for c in d["candidates"]:
        assert len(frontier(m, c["end"][:2]) - frontier(m, m.root[:2])) == c["gain"]
        assert m.layer.replay(c["end"], c["bootstrap_proof"]["return_word"], audit=True)["ok"]
    safe = decide(m, g, policy="escape")
    c = safe["choice"]
    check = m.layer.replay(c["end"], c["return_word"], audit=True)
    assert check["ok"] and check["end"][:3] == m.root[:3]
    assert c["total_ns"] == c["ns"] + check["ns"]
    assert decide(m, g, policy="escape", budget_ns=950_000_000)["plan"] is None
    assert coverage(m) == before
