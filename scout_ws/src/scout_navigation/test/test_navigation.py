"""Local regressions against actual registered HT and Gazebo observations."""
from math import dist
from pathlib import Path

import numpy as np
import pytest

from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine
from scout_navigation.lattice import S
from scout_navigation.motion import geometry
from scout_navigation.prior import inside

BASE = Path(__file__).resolve().parents[3] / "evidence"


def packet(i):
    f = BASE / f"perception/registered/frame_{i:04}.npz"
    if not f.is_file():
        pytest.skip("Requires registered 16_40_20 GPU observations from scout_perception")
    return load_packet(f)


def test_ingress_and_unchanged_interactive_goal():
    e = Engine("auto")
    p, r = packet(48)
    e.ingest(p, r)
    first = e.plan()
    assert first["ok"] and first["auto_locked"] and e.target == e.goal
    assert first["swept_support_cells"] == first["swept_measured_cells"]
    assert first["swept_prior_cells"] == 0 and first["swept_hard_cells"] == 0
    assert first["connectors"] == ["primitives", "hybrid"]
    assert dist(r, e.path[0]) < 1.e-9 and len(e.path) == len(e.word)+1
    assert e.graph.bootstrap_sites() == {}
    second = e.plan()
    assert first["word"] == second["word"] and second["stats"]["cache_hit"]
    e.ingest(*packet(52))
    updated = e.plan()
    assert updated["target"] == first["target"] and updated["changes"]["withdrawn"]
    # This sequence includes hard/fresh masks. A new verified alternative at
    # frame 52 replaces the withdrawn edge before the ingress fails at 54.
    assert updated["ok"] and updated["word"] != first["word"]
    e.ingest(*packet(53))
    assert e.plan()["ok"]
    e.ingest(*packet(54))
    refused = e.plan()
    assert refused["status"] == "unsafe_ingress" and refused["why"][0] == "direction"
    assert not e.path and not e.word
    with pytest.raises(ValueError):
        e.ingest(p, r)
    assert e.mission.version == 4


def test_tiles_equal_scalar_world_evidence():
    """For changing crops, compare each world set with an independent scalar update."""
    e = Engine()
    direct, seen, hard, veto, scored = set(), set(), set(), set(), set()
    for i in (1, 17, 35, 48, 62):
        p, xyz = packet(i)
        e.ingest(p, xyz)
        m = e.mission
        x, y = [int(round(v/S))+120 for v in p["xy"][:2]]

        def world(mask):
            rows, cols = np.nonzero(mask)
            return set(zip((x-rows).tolist(), (y-cols).tolist()))
        crop = {(x-i, y-j) for i in range(241) for j in range(241)}
        measured = world(p["me"])
        hard |= world(p["hard"])
        veto = (veto - world(p["fresh"])) | world(p["ob"]) | hard
        seen |= measured
        direct = ((direct-crop) | measured) - veto
        scored = (scored-crop) | world(p["v"] & p["ph"] & ~p["ob"])
        assert direct == m.direct and seen == m.measured_seen and hard == m.hard
        assert veto == m.veto and scored == m.scores
        assert len(m.seen) == len(seen | hard)
        for x0, y0 in list(scored & crop)[::421]:
            assert np.array_equal(p["s"][:, x-x0, y-y0], m.scores[x0, y0])


def test_bootstrap_and_no_command_feedback_leak():
    directory = BASE / "sim/indoor_raw01/observations"
    if not directory.is_dir():
        pytest.skip("Requires the indoor_raw01 simulator recording")
    from audit_gazebo import inputs, GridMap, Odometry, decode_grid, xytheta

    pair = next(inputs(directory))
    e = Engine(sim_prior=True)
    e.ingest(decode_grid(pair[GridMap]), xytheta(pair[Odometry].pose.pose))
    g, m = e.graph, e.mission
    old = (len(m.seen), len(m.measured_seen), len(g.sites), len(m.visited))
    choices = g.bootstrap_sites()
    assert choices and not g.sites and not g.unvisited
    for xy, heads, _ in choices.values():
        for h in heads:
            proof = g.bootstrap_proofs[(*xy, h)]
            assert .48 <= proof["distance_m"] <= 1.2
            assert proof["ahead"] and proof["support"]
            leg = m.layer.replay(m.root, proof["approach"], audit=True)
            assert leg["ok"] and leg["end"] == proof["end"]
            assert m.layer.replay(leg["end"], proof["next_word"], audit=True)["ok"]
            retreat = m.layer.replay(leg["end"], proof["return_word"], audit=True)
            assert retreat["ok"] and retreat["end"][:3] == m.root[:3]
            assert all(inside(m.prior_center, q) for q in
                       geometry((0.,0.), (xy[0]*S, xy[1]*S, 0., 0), (0., 0.))[0])
    assert old == (len(m.seen), len(m.measured_seen), len(g.sites), len(m.visited))
    e.issued_ns, e.issued_version = 200, 4
    assert not e.feedback("failed", 100, 3)
    assert not e.feedback("reached", 200, 3)
    assert e.feedback("tracking", 200, 4)
    assert e.last_exec == "tracking"


def test_continuous_rviz_terminal_on_registered_page():
    e = Engine("0.08,4.36,1.5707963267948966")
    e.ingest(*packet(48))
    on_grid = e.plan()
    assert on_grid["path_m"] == pytest.approx(2.54703)
    assert on_grid["terminal_word"] == ""
    e.goal = (.08, 4.37, 1.56)
    off_grid = e.plan()
    assert off_grid["terminal_word"] == "F-"
    assert off_grid["planned_end"] == pytest.approx(e.goal)
    assert off_grid["quantization_m"] == pytest.approx(.01)
    assert not off_grid["at_final_goal"] and len(e.path) == len(e.word)+1
    e.goal = (.083, 4.373, 1.61)
    denied = e.plan()
    assert denied["status"] == "unsafe_egress" and not e.path and not e.word


def test_rolling_distant_goal_uses_only_approved_prefix():
    directory = BASE / "sim/indoor_raw01/observations"
    if not directory.is_dir():
        pytest.skip("Requires the indoor_raw01 simulator recording")
    from audit_gazebo import inputs, GridMap, Odometry, decode_grid, xytheta

    e = Engine("3.2,0,0", sim_prior=True)
    for i, pair in enumerate(inputs(directory), 1):
        e.ingest(decode_grid(pair[GridMap]), xytheta(pair[Odometry].pose.pose))
        status = e.plan()
        assert status["ok"] and not status["at_final_goal"]
        assert status["final_goal"] == (3.2, 0., 0.)
        assert not status["swept_unsupported_cells"] and not status["swept_hard_cells"]
        if i == 1:
            assert status["intermediate"] and status["status"] == "verified_prefix"
            assert status["intermediate_target"] == e.path[-1]
            assert e.path[-1] != e.goal and status["swept_prior_cells"]
        if i == 21:
            assert not status["intermediate"] and e.path[-1] == e.goal
            break
    assert i == 21


def test_continuous_metric_supercover_in_both_gears():
    from scout_navigation import lattice as t
    for h in range(16):
        for cmd in "FR":
            p = (0., 0., t.TH[h], 0)
            keys = geometry((0., 0.), p, t.signed(h, cmd))[1]
            dx, dy, _ = t.step((0, 0, h), cmd)
            k = t.BIN[h]
            fx, fy = t.OFF[k]
            assert (fx, fy, k, 50) in keys
            assert (fx + dx, fy + dy, k, 50) in keys
            expected = set(t.template((0.,0.), h, cmd, "front")[1])
            assert expected <= keys
    # A very short move crosses a cell boundary starting near the cell edge.
    keys = geometry((0., 0.), (.019, 0., 0., 0), (.002, 0.))[1]
    assert keys == {(12, 0, 0, 50), (13, 0, 0, 50)}


def test_visited_mask_uses_measurements_only():
    from scout_navigation.motion import measured_sweep
    from scout_navigation.storage import SIZE
    e = Engine("auto")
    p, r = packet(48)
    e.ingest(p, r)
    m = e.mission
    initial = set(m.direct) - measured_sweep(None, r)
    assert len(initial) == e.untraversed_cells
    def mask():
        got = set()
        for (i, j), tile in m.tiles.items():
            y, x = np.nonzero(tile["undriven"])
            got.update(zip((x+i*SIZE).tolist(), (y+j*SIZE).tolist()))
        return got
    assert initial == mask()
    e.plan()
    assert e.path and initial == mask()
    assert set(m.measured_seen) >= initial
    # A large in-place turn must cover both endpoints and all sampled angles.
    a, b = (0., 0., 0.), (0., 0., 2.72)
    union = measured_sweep(a, b)
    for yaw in np.linspace(0., 2.72, 41):
        assert measured_sweep(None, (0., 0., yaw)) <= union
    # The shortest yaw interpolation straddles the +/-pi discontinuity.
    a, b = (-.1, .02, 3.12), (.08, -.03, -3.11)
    assert measured_sweep(None, a) | measured_sweep(None, b) <= measured_sweep(a, b)
