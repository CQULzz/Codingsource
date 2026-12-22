"""Inspect the spatial alias behind the 36th real observation with the locked goal."""
import json
from math import isclose
from pathlib import Path

from scout_navigation import lattice as T
from scout_navigation.audit import load_packet
from scout_navigation.connect import bucket, hit, hybrid
from scout_navigation.engine import Engine, quantize
from scout_navigation.refine import RepairRoadmap, RefinedRoadmap
from scout_navigation.terrain import world


def inspect(folder):
    e = Engine("auto")
    for i in range(1,37):
        e.ingest(*load_packet(folder/f"frame_{i:04d}.npz"))
        if not e.target_locked:
            e.plan()
            if e.target_locked:
                assert i == 35
    m = e.mission
    s, t = m.root, (*quantize(e.goal),None)
    assert s == (8,36,4,-1)
    answer, stats = hybrid(m.layer,s,t,cap=200000)
    assert answer is None and stats["status"] == "binned_exhausted"
    assert stats["turn_expansions"] == 0 and stats["pops"] == 4
    trace = []
    for step in range(1,8):
        p = m.layer.replay(s, "F"*step, audit=True)
        assert p["ok"]
        u = p["end"]
        assert u == (8,36+step,4,1)
        key = bucket(world(u),*u[2:])
        assert len({bucket(world(u),h,g) for h in range(16) for g in (-1,0,1)}) == 48
        trace.append(dict(pose=u, bucket=key, forward_ns=p["ns"],
                          right_turn_check=m.layer.check(u,"-"),
                          left_turn_check=m.layer.check(u,"+")))
    # Advancing 38 -> 39 creates the same position/gear/heading label at higher cost.
    assert trace[1]["bucket"] == trace[2]["bucket"] and trace[1]["forward_ns"] < trace[2]["forward_ns"]
    # Likewise 42 and 43 share a coarse label, despite opposite turn verdicts.
    a,b = trace[5:]
    assert a["bucket"] == b["bucket"]
    assert a["right_turn_check"][0] == "direction" and b["right_turn_check"][0] == "ok"
    scores = [float(m.scores[8,y][2]) for y in (54,55)]
    assert isclose(scores[0],a["right_turn_check"][1][3]) and scores[0] < .65 <= scores[1]
    repaired = RepairRoadmap(m).plan(t)
    refined = RefinedRoadmap(m).plan(t)
    for plan in (repaired,refined):
        assert plan["ok"] and hit(plan["end"],t)
        proof = m.layer.replay(s,plan["word"],audit=True)
        assert proof["ok"] and proof["ns"] == plan["ns"] and proof["end"] == plan["end"]
        assert plan["word"].startswith("FFFFFFF")
    assert refined["ns"] <= repaired["ns"]
    return dict(stamp_ns=m.ns, root=s, goal=t, direct_hybrid=stats, trace=trace,
                front90_turn_scores_y54_y55=scores,
                heading_gear_keys_per_xy=48, repair=repaired["word"], refined=refined["word"])


if __name__ == "__main__":
    folder = Path(__file__).resolve().parents[3]/"evidence/perception/registered"
    print(json.dumps(inspect(folder),allow_nan=False,indent=2))
