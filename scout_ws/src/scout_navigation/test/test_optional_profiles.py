"""Planner profile regressions. No ROS nodes, synthetic grids or simulated HT scores."""
from hashlib import sha256
import json
from math import dist, pi
from pathlib import Path
from zipfile import ZipFile

import pytest

from scout_navigation import lattice as T
from scout_navigation.engine import Engine, quantize, short_turns, swept_cells
from scout_navigation.motion import advance, angle, direct, geometry
from scout_navigation.recovery import measured_action
from scout_navigation.terminal import required, skip_goal
from scout_navigation.terrain import world


def test_optional_profiles_are_explicit():
    for args in ({}, {"goal": "1,2,0", "sim_prior": True, "prefix_profile": "probe"}):
        e = Engine(**args)
        assert e.terminal_profile == "none" and e.recovery is None
    options = dict(goal="1,2,0", sim_prior=True, prefix_profile="sensor",
                   scanner_profile="aede_planar_helios", recovery_profile="measured")
    e = Engine(**options)
    assert e.recovery and e.terminal_profile == "none"
    for profile in ("probe", "detour"):
        e = Engine("1,2,0", sim_prior=True, prefix_profile=profile, terminal_profile="evidence")
        assert e.recovery is None
    for invalid in ({"recovery_profile": "other"}, {"prefix_profile": "probe"},
                    {"scanner_profile": ""}, {"goal": "auto"}, {"sim_prior": False},
                    {"mode": "exploration"}):
        with pytest.raises(ValueError):
            Engine(**dict(options, **invalid))
    options = dict(goal="1,2,0", sim_prior=True, prefix_profile="probe", terminal_profile="evidence")
    for invalid in ({"terminal_profile": "other"}, {"prefix_profile": "progress"},
                    {"goal": "auto"}, {"goal": ""}, {"mode": "exploration"}, {"sim_prior": False}):
        with pytest.raises(ValueError):
            Engine(**dict(options, **invalid))


def test_all_chart_predecessors_share_the_endpoint_reader():
    for h in range(16):
        u = (13, -7, h)
        k = T.BIN[h]
        dx, dy = T.OFF[k]
        key = (u[0]+dx, u[1]+dy, k)
        thresholds = (("F", 50), ("R", 50), ("+", 65), ("-", 65))
        assert required(world(u), u) == ("chart", ((key, thresholds),))
        for cmd, z in thresholds:
            a = T.step(u, T.invert(cmd))
            gates = set()
            swept_cells([world(a), world(u)], cmd, gates)
            assert (*key, z) in gates


@pytest.mark.parametrize("goal", [
    (0., 0., pi), (0., 0., .05), (.011, .002, 0.), (.011, 0., .038), (.009, .01, .31)
])
def test_continuous_terminal_readers_only_on_actual_last_substep(goal):
    # Explicitly cover both half-turns even though a quantized goal normally
    # differs from its chart heading by much less than pi.
    address = (0, 0, 0)
    start = (*world(address), 0)
    kind, common = required(goal, address)
    assert kind == "continuous" and common
    options = {}
    for i, commands in enumerate(direct(start, (*goal, None))):
        if any(abs(w) > pi for _, w in commands):
            continue
        p = start
        for cmd in short_turns(commands):
            gates = geometry((0., 0.), p, cmd)[1]
            p = advance(p, cmd)
        assert dist(p[:2], goal[:2]) < 1.e-9 and abs(angle(p[2]-goal[2])) < 1.e-9
        options[f"tail_{i}"] = gates
    assert {key for key, _ in common} == set.intersection(
        *({q[:3] for q in gates} for gates in options.values()))
    for key, checks in common:
        assert set(dict(checks)) == set(options)
        for name, z in checks:
            assert (*key, z) in options[name]
    if goal[2] == pi:
        assert len(options) == 2


def test_measured_retreat_rejects_unexecutable_substeps():
    origin = (0., 0., 0.)
    assert measured_action(origin, (-.04, 0., 0.)) == (-.04, 0.)
    assert measured_action((0., 0., pi-.04), (0., 0., -pi+.04)) == pytest.approx((0., .08))
    for b in ((.01, .01, 0.), (.02, 0., .01), (0., 0., pi), (1.e-6, 0., 0.)):
        assert measured_action(origin, b) is None


def recorded(i):
    folder = Path("/mnt/data/scout_research_20261219/sim77_four/t119_baseline_first01")
    if not folder.exists():
        pytest.skip("requires the local, read-only t119 baseline archive")
    from grid_map_msgs.msg import GridMap
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from scout_navigation.messages import decode_grid, xytheta
    ns = i * 100_000_000
    frame = json.loads((folder/"rejection_cdr.json").read_text())["frames"][str(ns)]
    with ZipFile(folder/"rejection_cdr.zip") as archive:
        def read(name, msg_type):
            meta = frame["/scout/"+name]
            assert meta["name"] == f"{ns}/{name}.cdr"
            raw = archive.read(meta["name"])
            assert len(raw) == meta["bytes"] and sha256(raw).hexdigest() == meta["sha256"]
            msg = deserialize_message(raw, msg_type)
            stamp = msg.header.stamp
            assert stamp.sec*10**9 + stamp.nanosec == ns
            return msg
        return decode_grid(read("ht", GridMap)), xytheta(read("odom", Odometry).pose.pose)


def test_recovered_archive_score_interrupts_a_still_valid_observation_leg():
    addr = (98, -8, 4)
    e = Engine(",".join(map(str, world(addr))), sim_prior=True, prefix_profile="probe",
               terminal_profile="evidence")
    e.ingest(*recorded(30))
    first = e.plan()
    q = first["terminal_evidence"]
    assert first["status"] == "verified_prefix" and first["intermediate"]
    assert q["missing"] == (98, 4, 2) and q["state"] == "no_score" and q["search_skipped"]
    assert all(v[0] == "no_score" for v in q["readers"][0]["checks"].values())
    assert first["word"] == "F"*19 and not first["at_final_goal"]
    e.ingest(*recorded(31))
    assert not skip_goal(e, addr)  # never reuse a statement from the preceding map
    assert e._remaining()[1] == "F"*18
    result = e.plan()
    r = result["terminal_evidence"]
    assert r["version"] == q["version"]+1 and r["stamp_ns"] == 3_100_000_000
    assert r["state"] == "no_common_missing_score" and not r["search_skipped"]
    assert r["retry"] == result["status"] == "verified"
    assert r["retry_stats"] == result["stats"] and r["retry_stats"]["searches"] > 0
    assert not result["intermediate"] and result["planned_end"] == pytest.approx(e.goal)


def test_stationary_and_continuous_targets_cannot_trigger_chart_shortcut():
    packet, pose = recorded(30)
    e = Engine(",".join(map(str, pose)), sim_prior=True, prefix_profile="probe",
               terminal_profile="evidence")
    e.ingest(packet, pose)
    result = e.plan()
    assert result["status"] == "at_goal" and result["terminal_evidence"]["state"] == "stationary"
    assert not result["word"] and not skip_goal(e, quantize(e.goal))
    e.goal = (3.921, -.32, pi/2)
    result = e.plan()
    assert result["terminal_evidence"]["kind"] == "continuous"
    assert not result["terminal_evidence"]["search_skipped"]


def test_refusal_clears_active_retreat_and_goal_change_clears_history():
    e = Engine("1,0,0", sim_prior=True, prefix_profile="sensor",
               scanner_profile="aede_planar_helios", recovery_profile="measured")
    e.ingest(*recorded(30))
    r = e.recovery
    e.issued_ns, e.issued_version = e.mission.ns, e.mission.version
    # State-machine fixture only. No synthetic grid or authorization is issued.
    r.active = (e.mission.version, [e.measured[:3]], "", "verified_prefix")
    e.path = [e.measured[:3]]
    assert not e.feedback("rejected", e.issued_ns-1, e.issued_version)
    assert r.active and e.path
    assert e.feedback("rejected", e.issued_ns, e.issued_version)
    assert not e.path and not r.active and not r.probe
    assert e.plan()["status"] == "recovery_refused" and not e.path
    r.exhausted.add((12, 14))
    e.observation_attempts.add((12, 14))
    e.goal = (1.5, 2., 0.)
    assert r.begin(e) is None and not r.exhausted and not r.hold
    assert not e.observation_attempts and r.goal == e.goal

    # This real archive has a hard obstacle in the stop box at (1,2,0).
    e.goal = (1., 2., 0.)
    result = e.plan()
    assert result["status"] == "goal_hard_obstacle" and not result["ok"] and not e.path


def test_unsuccessful_retry_preserves_revalidated_observation_leg(monkeypatch):
    e = Engine("3.92,-0.32,1.5707963267948966", sim_prior=True, prefix_profile="probe",
               terminal_profile="evidence")
    e.ingest(*recorded(30))
    first = e.plan()
    e.ingest(*recorded(31))
    # Exercise the real solver with no new edge allowance. Do not alter HT.
    plan = e.graph.plan
    monkeypatch.setattr(e.graph, "plan", lambda goal: plan(goal, max_edges=0))
    result = e.plan()
    assert result["terminal_evidence"]["retry"] == "edge_budget"
    assert result["ok"] and result["status"] == "revalidated"
    assert result["intermediate_target"] == first["intermediate_target"]
    assert result["word"] == first["word"][1:]
