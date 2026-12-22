"""Reverse-check necessary terminal conditions on paired unsuccessful registered queries."""
import argparse
from collections import Counter, deque
from hashlib import sha256
import json
from pathlib import Path

from scout_navigation import lattice as T
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine


def terminal(layer, root, goal, cap=100):
    # A terminal with unrestricted gear may have any geometric predecessor.
    # Ignore predecessor gear for this necessary condition, allowing more paths.
    q = deque([goal])
    seen = {goal}
    legal = denied = 0
    ends = []
    while q:
        u = q.popleft()
        if u == root:
            return dict(status="root_reached")
        if len(seen)>cap:
            return dict(status="inconclusive", visited=len(seen), cap=cap)
        for cmd in T.CMDS:
            v = T.step(u, T.invert(cmd))
            assert T.step(v,cmd) == u
            reason, key, gap = layer.check(v,cmd)
            if reason == "ok":
                legal += 1
                if v not in seen:
                    q.append(v)
                    seen.add(v)
            else:
                denied += 1
                ends.append(dict(from_pose=v,to_pose=u,cmd=cmd,reason=reason,key=key))
    return dict(status="closed_terminal_component",poses=sorted(seen),
                internal_arcs=legal,blocked=denied,frontier=ends)


def run(folder, source):
    rows = [r for r in map(json.loads,source.read_text().splitlines()) if r["kind"]=="case"]
    e, counts = Engine(), Counter()
    for i in range(1,65):
        f = folder/f"frame_{i:04d}.npz"
        e.ingest(*load_packet(f))
        m = e.mission
        for row in rows:
            if row["version"]!=i:
                continue
            assert row["input_sha256"]==sha256(f.read_bytes()).hexdigest()
            assert list(m.root)==row["grid_start"]
            status = row["results"]["full_turn"]["stats"]["status"]
            proof = terminal(m.layer,m.root[:3],tuple(row["grid_goal"]))
            if proof["status"]=="closed_terminal_component":
                assert status == "exhausted" and not row["results"]["all"]["ok"]
            if status=="exhausted":
                counts[proof["status"]]+=1
                print(json.dumps(dict(version=i,stream=row["stream"],stamp_ns=m.ns,
                                      terminal=row["grid_goal"],exact=status,**proof)),flush=True)
    print(json.dumps(dict(failed_full_search=counts,source_sha256=sha256(source.read_bytes()).hexdigest())))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("report",type=Path)
    args=parser.parse_args()
    run(args.folder,args.report)
