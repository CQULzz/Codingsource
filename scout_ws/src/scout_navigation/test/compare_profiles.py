"""Chronological regression on real registered HT, with no ROS or GPU invocations."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import dist
from pathlib import Path

from readers import enumerate_readers
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine, swept_cells
from scout_navigation.motion import angle, centre

FIXED = "0.08,4.36,1.5707963267948966"
PROFILES = ("baseline","repair")


def verify(e, row):
    m = e.mission
    assert m.ns == row["stamp_ns"] and m.version == row["version"]
    assert not m.prior and row["search_profile"] == e.search_profile
    assert all(edge["version"] == m.version for edge in e.graph.edges.values())
    assert all(solution["version"] == m.version for solution in e.graph.solution.values())
    assert all(x["old_version"] == m.version-1 for x in e.graph.feedback)
    assert row["ok"] == bool(e.path)
    if not row["ok"]:
        assert not (e.path or e.word or e.hubs)
        return None
    assert e.path[0] == e.measured[:3]
    assert dist(e.path[-1][:2], e.target[:2]) < 1e-8
    assert abs(angle(e.path[-1][2]-e.target[2])) < 1e-8
    independent, readers = set(), set()
    for a,b,c in zip(e.path,e.path[1:],e.word):
        independent.update(enumerate_readers(a,b,c))
    body = swept_cells(e.path,e.word,readers)
    assert independent == readers and len(readers) == row["directional_gates"]
    assert len(body) == row["swept_measured_cells"]
    assert all(p in m.direct and p not in m.veto for p in body)
    assert all(k[:2] in m.direct and centre(k) in m.direct and
               float(m.scores[k[:2]][k[2]]) >= k[3]/100 for k in independent)
    return dict(start=e.path[0], end=e.path[-1], gates=len(independent),
                margin=row["gate_margin"], swept_measured=len(body), word=e.word,
                path_m=row["path_m"], hubs=e.hubs)


def run(inputs, stream, manual):
    folder = Path(__file__).resolve().parents[1]/"scout_navigation"
    sources = {f.name:sha256(f.read_bytes()).hexdigest() for f in sorted(folder.glob("*.py"))}
    print(json.dumps(dict(kind="protocol",stream=stream,profiles=PROFILES,
                          source_hashes=sources,manual=manual)),flush=True)
    engines = {p:Engine({"auto":"auto","fixed":FIXED,"manual":""}[stream],
                        search_profile=p) for p in PROFILES}
    changed, history, counts = [], [], {p:Counter() for p in PROFILES}
    for version, file in enumerate(inputs,1):
        packet, xyz = load_packet(file)
        digest = sha256(file.read_bytes()).hexdigest()
        samples = {}
        for profile,e in engines.items():
            old = e.mission.layer if e.mission else None
            e.ingest(packet,xyz)
            if old is not None:
                try:
                    old.current()
                except ValueError:
                    pass
                else:
                    raise AssertionError("superseded layer accepted")
            assert not e.graph.edges and not e.graph.solution
            r = e.plan()
            if stream=="manual" and version==manual["version"]:
                assert r["stamp_ns"] == manual["stamp_ns"] and r["status"] == "waiting_goal"
                e.goal = tuple(manual["goal"])
                r = e.plan()
            path = verify(e,r)
            counts[profile][r["status"]] += 1
            samples[profile] = dict(status=r["status"], why=r["why"], target=r["target"],
                    changes=r["changes"], repairs=r["repair_attempts"], recovered=r["repair_connections"],
                    fine_pops=r["repair_expansions"], path=path)
            if r["ok"]:
                again = e.plan()
                assert again["stats"].get("cache_hit") and verify(e,again) == path
        a,b = samples.values()
        if a["status"] != b["status"] or a["target"] != b["target"] or a["path"] != b["path"]:
            changed.append(version)
        row = dict(kind="page",stream=stream,version=version,stamp_ns=int(packet["ns"]),
                   sha256=digest,results=samples)
        history.append(row)
        print(json.dumps(row,allow_nan=False),flush=True)
    print(json.dumps(dict(kind="summary",stream=stream,frames=len(history),changed=changed,
                          counts=counts),allow_nan=False),flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--manual-log",type=Path,required=True)
    args = p.parse_args()
    records = [x["result"] for x in map(json.loads,args.manual_log.read_text().splitlines())
               if x["topic"]=="navigation_status" and x["result"].get("requested_goal")]
    assert len(records) == 1 and records[0]["ok"]
    r = records[0]
    manual = dict(version=r["version"],stamp_ns=r["stamp_ns"],goal=r["requested_goal"])
    for stream in ("auto","fixed","manual"):
        run([args.folder/f"frame_{i:04d}.npz" for i in range(1,65)],stream,
            manual if stream=="manual" else None)
