"""Counterfactual prefix comparison, stopping as soon as the actions diverge."""
import argparse
from hashlib import sha256
import json
from math import dist
from pathlib import Path

from diagnose_prefix import zipped, events, GridMap, Odometry, decode_grid, xytheta
from scout_navigation import lattice as T
from scout_navigation.engine import Engine, swept_cells
from scout_navigation.motion import centre
from readers import enumerate_readers


def run(folder):
    rows=events(folder)
    goal=rows[0]["requested_goal"]
    source=folder/"rejection_cdr.zip"
    a,b=[Engine(",".join(map(str,goal)),sim_prior=True,
                search_profile=rows[0].get("search_profile","baseline"),prefix_profile=k)
         for k in ("progress","detour")]
    print(json.dumps(dict(kind="protocol",scope="no control; stop at first changed command",
                          source=folder.name,goal=goal,sha256=sha256(source.read_bytes()).hexdigest())),flush=True)
    for i,pair in enumerate(zipped(source),1):
        actual=rows[i-1]
        od=pair[Odometry]
        packet=decode_grid(pair[GridMap])
        v=od.twist.twist.linear.x
        output=[]
        for e in (a,b):
            e.ingest(packet,xytheta(od.pose.pose),gear=(1 if v>0 else -1) if abs(v)>.025 else None)
            r=e.plan()
            assert r["version"]==i and r["stamp_ns"]==actual["stamp_ns"]
            assert tuple(goal)==r["requested_goal"]
            if e is a:
                for key in ("status","word","path_m","changes","directional_gates","swept_support_cells"):
                    assert r[key]==actual[key],(i,key,r[key],actual[key])
            if e.word:
                keys=set()
                ref=set()
                cells=swept_cells(e.path,e.word,keys)
                for u,w,c in zip(e.path,e.path[1:],e.word):
                    ref.update(enumerate_readers(u,w,c))
                assert ref == keys
                m=e.mission
                assert all(q in m.layer.support and q not in m.veto for q in cells)
                assert all(k[:2] in m.layer.support and centre(k) in m.layer.support for k in keys)
                assert m.layer.gates(ref)[0]=="ok" and not r["swept_hard_cells"]
                assert dist(e.path[0][:2],e.measured[:2]) < 1.e-9
            if r["prefix_source"]=="observation_detour":
                q=r["detour_proof"]
                m=e.mission
                start,end=q["root"],q["end"]
                assert e.result["end"]==end and q["return_word"]==T.invert(e.result["word"])
                for w in (q["return_word"],q["extension"]+T.invert(q["extension"])+q["return_word"]):
                    proof=m.layer.replay(end,w,audit=True)
                    assert proof["ok"] and proof["end"][:3]==start[:3]
                assert not r["at_final_goal"] and r["intermediate"]
            output.append({k:r.get(k) for k in ("status","path_m","word","prefix_source","intermediate_target",
                           "detour_proof","swept_support_cells","swept_prior_cells","swept_measured_cells",
                           "swept_hard_cells","swept_unsupported_cells","directional_gates","scored_gates",
                           "prior_gates","planner_ms","why","prefix_trials","at_final_goal")})
        same=all(output[0][k]==output[1][k] for k in ("status","word","intermediate_target"))
        print(json.dumps(dict(kind="page",version=i,stamp_ns=actual["stamp_ns"],measured=a.measured,
                same=same,progress=output[0],detour=output[1]),allow_nan=False),flush=True)
        if not same:
            break


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    run(p.parse_args().folder)
