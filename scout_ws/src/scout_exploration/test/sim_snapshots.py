"""Offline CDR only. Never initializes DDS, control or inference."""
import argparse
import json
import sqlite3
from contextlib import closing
from pathlib import Path

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

from scout_navigation.engine import Engine
from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_exploration import coverage, decide


def observations(path):
    if path.is_dir():
        path, = path.glob("*.db3")
    unmatched = {}
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        sql = """SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                 WHERE t.name IN ('/scout/ht','/scout/odom') ORDER BY m.timestamp,m.id"""
        for name, payload in db.execute(sql):
            cls = GridMap if name == "/scout/ht" else Odometry
            msg = deserialize_message(payload, cls)
            ns = stamp_ns(msg.header)
            pair = unmatched.setdefault(ns, {})
            pair[name] = msg
            if len(pair) == 2:
                del unmatched[ns]
                ht, odom = pair["/scout/ht"], pair["/scout/odom"]
                assert ht.header.frame_id == odom.header.frame_id == "map"
                v = odom.twist.twist.linear.x
                gear = (1 if v > 0 else -1) if abs(v) > .025 else None
                yield decode_grid(ht), xytheta(odom.pose.pose), gear


def run(path, frames, policy, max_continuations=6):
    e = Engine(mode="exploration", sim_prior=True)
    previous_ns = None
    for i, (packet, xyz, gear) in enumerate(observations(path), 1):
        e.ingest(packet, xyz, gear)
        m, g = e.mission, e.graph
        assert previous_ns is None or m.ns > previous_ns
        previous_ns = m.ns
        before = coverage(m)
        if i in frames:
            sites = len(g.sites)
            d = decide(m, g, policy=policy, max_continuations=max_continuations) if e.bridge else None
            row = dict(frame=i, measured=xyz, fixed_trajectory=True, sites=sites,
                       coverage=before, policy=policy, ingress=e.why,
                       max_continuations=max_continuations)
            assert len(g.sites) == sites and coverage(m) == before
            if d:
                row["decision"] = {k: v for k, v in d.items() if k not in ("session", "plan")}
                if d["plan"]:
                    p = d["plan"]
                    proof = m.layer.replay(m.root, p["word"], audit=True)
                    assert proof["ok"] and proof["end"] == p["end"] and p["end"][:2] != m.root[:2]
                    row["word"] = p["word"]
                    row["proof"] = proof
                    if policy == "escape":
                        c = d["choice"]
                        route = c.get("next_word", "") + c["return_word"]
                        back = m.layer.replay(c["end"], route, audit=True)
                        assert back["ok"] and back["end"][:3] == m.root[:3]
                        assert c["total_ns"] == (c["ns"] + back["ns"] +
                                                 (d["sense_ns"] if c["next_goal"] else 0))
                        assert c["total_ns"] <= d["budget_ns"]
                        row["escape_recheck"] = back
                    if d["bootstrap"]:
                        trace = g.bootstrap_proofs[p["end"][:3]]
                        assert trace["version"] == m.version
                        assert not d["choice"]["unvisited"]
                        assert p["end"] == trace["end"] and p["word"] == trace["approach"]
                        row["bootstrap_proof"] = trace
            print(json.dumps(row, allow_nan=False), flush=True)
        if i >= max(frames):
            return
    raise ValueError("bag ended before the last requested frame")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("--frames", nargs="+", type=int, default=[1, 3, 10, 20, 32])
    p.add_argument("--policy", default="pair")
    p.add_argument("--max-continuations", type=int, default=6)
    args = p.parse_args()
    run(args.bag, args.frames, args.policy, args.max_continuations)
