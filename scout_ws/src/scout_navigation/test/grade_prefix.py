"""Determine certifiable straight observation legs from an archived Garage strip.

The strip has only 19 columns and two directional channels. Never construct
a fake full HT packet, or infer a sparse graph, a lateral turn or its choice.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

from scout_navigation import lattice as T
from scout_navigation.motion import template

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/"experiments/garage"))
from lane import MASKS, RECORD, decode


def evaluate(folder):
    raw = list(map(json.loads,(folder/"navigation.jsonl").read_text().splitlines()))
    nav = [r["result"] for r in raw if r["topic"]=="navigation_status"]
    focus = next(r for r in nav if not r["ok"])
    x,y,h,g = focus["grid_root"]
    assert x==0 and h in (4,12)
    y_end=round(focus["requested_goal"][1]/T.S)
    sign=1 if y_end>y else -1
    orientation=T.BIN[h]
    word="F" if T.V[h][1]==sign else "R"
    channel=f"s{orientation}"
    veto,hard,direct,low,scores=set(),set(),set(),{},{}
    rows=[r for r in raw if r["topic"]=="ht"]
    with (folder/"lane.bin").open("rb") as lane:
        for i,event in enumerate(rows,1):
            obs=decode(lane.read(RECORD.itemsize),event)
            assert event["stamp_ns"]==i*100000000 and obs["in_view"]
            x0,y0=map(int,obs["centre_ij"])
            assert x0==0
            first=y0-120
            planes={name:(obs["flags"] & (1<<j))!=0 for j,name in enumerate(MASKS)}
            def points(key):
                xs,ys=planes[key].nonzero()
                return set(zip((xs-9).tolist(),(ys+first).tolist()))
            hard |= points("hard")
            veto=(veto-points("fresh"))|hard|points("ob")
            direct={q for q in direct if not first<=q[1]<=first+240}
            direct |= points("me")-veto
            for j in range(241):
                q=(0,first+j)
                if planes["v"][9,j] and planes["ph"][9,j] and not planes["ob"][9,j]:
                    value=float(obs[channel][j])
                    scores[q]=value
                    low[q]=min(value,low.get(q,1.))
                else:
                    scores.pop(q,None)
            if event["stamp_ns"]==focus["stamp_ns"]:
                break
    assert i==focus["version"]
    def leg(length):
        commands=word*length
        start=(x,y,h,g)
        u=start
        cells,readers=set(),set()
        for c in commands+"S"+T.invert(commands)+"S":
            _,gates,support=template(h,c)
            cells.update((u[0]+a,u[1]+b) for a,b in support)
            readers.update((u[0]+a,u[1]+b,k,z) for a,b,k,z in gates)
            if c!="S":
                u=T.next_state(u,c)
        assert u[:3]==start[:3] and all(abs(a)<=9 for a,b in cells)
        assert all(a==0 and k==orientation and z==50 for a,b,k,z in readers)
        missing=sorted({(a,b) for a,b,k,z in readers if (a,b) not in scores})
        denied=sorted({(a,b) for a,b,k,z in readers if low.get((a,b),1.)<z/100})
        return dict(steps=length,target_y=(y+length*sign)*T.S,word=commands,return_word=T.invert(commands),
                    body_and_readers=len(cells),unsupported=len(cells-direct),veto=len(cells&veto),
                    gates=len(readers),missing=missing,low=denied,
                    margin=min(scores.get((a,b),1.)-z/100 for a,b,k,z in readers),
                    feasible=not (missing or denied or cells-direct))
    distance=abs(y_end-y)
    first_bad=next((i for i in range(1,distance+1) if not leg(i)["feasible"]),None)
    return dict(source=folder.name,through_version=focus["version"],issue_pose=focus["measured_pose"],
                recorded_status=focus["status"],channel=channel,
                lane_sha256=sha256((folder/"lane.bin").read_bytes()).hexdigest(),
                scope="out-and-back checks on recorded strip only; no lateral, graph, new measurements or execution",
                checks=[leg(n) for n in sorted({min(24,distance),min(40,distance),distance,
                        first_bad-1 if first_bad and first_bad>1 else distance,first_bad or distance})])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    print(json.dumps(evaluate(p.parse_args().folder),indent=2,allow_nan=False))
