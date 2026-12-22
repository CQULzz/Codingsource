"""Contract checks on sealed Scout observations and executed commands."""
import json
from math import copysign,isclose
from pathlib import Path

import pytest

from scout_navigation import lattice as T
from scout_navigation.engine import Engine
from scout_navigation.explore import frontier
from scout_exploration import decide, coverage
from scout_exploration.path_value import MODES, TICK, samples, union, views


SIM = Path(__file__).resolve().parents[3]/"evidence/sim"


def test_frozen_motion_and_censored_prefixes():
    count = ticks = partial = 0
    for key in ("pair","rate"):
        root = SIM/("indoor_explorelongrviz"+key+"39")
        if not (root/"sweep.json").is_file():
            pytest.skip("Requires both finished and sealed Indoor runs")
        nav = [row["result"] for row in map(json.loads,(root/"audit.jsonl").open())
               if row["topic"] == "navigation_status"]
        tr = list(map(json.loads,(root/"trajectory.jsonl").open()))
        for row in nav:
            if row["status"] != "verified":
                continue
            start = tuple(row["grid_root"])
            end,n,origins = samples(start,row["word"])
            assert list(end) == row["exploration_choice"]["end"]
            controls, h = [], start[2]
            for cmd in row["word"]:
                ds,da = T.signed(h,cmd)
                while abs(ds)>1.e-5 or abs(da)>1.e-6:
                    d,w = copysign(min(abs(ds),.06),ds),copysign(min(abs(da),.12),da)
                    controls.append((d,w))
                    ds,da = ds-d, da-w
                if cmd in "+-":
                    h = (h+(1 if cmd=="+" else -1))%16
            controls.append((0.,0.))
            assert len(controls) == n
            steps = tr[row["version"]:row["version"]+n]
            for q,(d,w) in zip(steps,controls):
                assert isclose(q["signed_m"],d,abs_tol=1.e-7) and isclose(q["turn_rad"],w,abs_tol=1.e-7)
            if len(steps) == n:
                count += 1
                ticks += n
                assert steps[-1]["state"] == "reached"
                assert steps[-1]["stamp_ns"] == row["stamp_ns"]+n*TICK
                assert origins == {(round(q["x"]/.04),round(q["y"]/.04)) for q in steps if q["signed_m"]}
            else:
                partial += 1
                assert steps[-1]["state"] == "tracking"
    assert (count,ticks,partial) == (12,664,2)


def test_actual_grid_equivalence_and_split():
    root = SIM/"indoor_raw01"/"observations"
    if not (root/"metadata.yaml").is_file():
        pytest.skip("Requires Indoor archived observation pairs")
    pytest.importorskip("grid_map_msgs.msg")
    from sim_snapshots import observations
    e = Engine(mode="exploration",sim_prior=True)
    packet,pose,gear = next(observations(root))
    e.ingest(packet,pose,gear)
    m,g = e.mission,e.graph
    d = decide(m,g,policy="pair_fixed",route_audit=True,bridge=e.bridge)
    before = coverage(m)
    w = d["plan"]["word"]
    k = len(w)//2
    end,n,all_xy = samples(m.root,w)
    u,a,prefix = samples(m.root,w[:k])
    v,b,suffix = samples(u,w[k:])
    assert end == v and n+1 == a+b and all_xy == prefix|suffix
    projected = views(m,all_xy)
    for xy,cells in projected.items():
        assert cells == frontier(m,xy)
    assert union(projected,all_xy) == union(projected,prefix) | union(projected,suffix)
    assert not samples(m.root,"++++")[2]
    for label in MODES:
        action = decide(m,g,policy=label,bridge=e.bridge)
        proposed = d["route_audit"]["ranking"][label]
        for k in ("end","next_goal","score","total_ns","predicted_union"):
            assert action["choice"][k] == proposed[k]
        assert action["plan"]["end"] == action["choice"]["end"]
        assert m.layer.replay(m.root,action["plan"]["word"],audit=True)["ok"]
        assert before == coverage(m)
    assert decide(m,g,policy="pair_ticks",budget_ns=1_000_000_000)["plan"] is None


def test_nonbootstrap_online_ranking_matches_common_shadow():
    root = SIM/"indoor_raw01"/"observations"
    if not (root/"metadata.yaml").is_file():
        pytest.skip("Requires chronologically registered Indoor snapshots")
    pytest.importorskip("grid_map_msgs.msg")
    from sim_snapshots import observations
    from scout_navigation.roadmap import Roadmap
    e = Engine(mode="exploration",sim_prior=True)
    for i,(packet,pose,gear) in enumerate(observations(root),1):
        e.ingest(packet,pose,gear)
        if i == 10:
            break
    m = e.mission
    d = decide(m,Roadmap(m),policy="pair_fixed",route_audit=True,bridge=e.bridge)
    assert not d["bootstrap"] and d["continuation_trials"]
    for name in ("pair_path_ticks","rate_path_ticks","approx_path_ticks"):
        online = decide(m,Roadmap(m),policy=name,bridge=e.bridge)
        shadow = d["route_audit"]["ranking"][name]
        for k in ("end","next_goal","total_ns","gain","predicted_union","score"):
            assert online["choice"][k] == shadow[k]
        assert online["choice"]["score"] == max(c["score"] for c in online["candidates"] if c["eligible"])
        assert online["choice"]["ns"] % TICK == 0
        assert online["choice"]["total_ns"] <= online["budget_ns"]
        if name.startswith("approx"):
            assert online["continuation_trials"] == 0
            assert "next_word" not in online["choice"]
