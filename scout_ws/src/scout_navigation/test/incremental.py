"""Offline equivalence benchmark for terrain-dependent motion checks.

Compare the optional support checks and full recomputation. Reuse support
when the complete local support bit patch is identical. Check all directional
readers, latches, margins and prior counts on the new map. No old path cache.
"""
import argparse
from collections import Counter
from copy import copy
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
from time import perf_counter_ns

from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine
from scout_navigation.roadmap import _sites, _passages
from scout_navigation.updates import LocalChecks


def extract(layer):
    sites=_sites(layer)
    throats=set()
    for xy,heads,clearance in _passages(layer):
        throats.add(xy)
        other=sites.get(xy,(xy,(),0))[1]
        sites[xy]=(xy,tuple(sorted(set(other+heads))),clearance)
    return sites,throats


def run(folder, limit, filename, witness=False):
    local=LocalChecks(witness=witness)
    radius=local.radius
    sim=folder.is_dir() and (folder/"rejection_cdr.zip").is_file()
    if sim:
        from diagnose_prefix import zipped,events,GridMap,Odometry,decode_grid,xytheta
        rows=events(folder)
        sample=rows[0]
        engine=Engine(",".join(map(str,sample["requested_goal"])),sim_prior=True,
                      search_profile=sample.get("search_profile","baseline"),
                      prefix_profile=sample.get("prefix_profile","progress"))
        def stream():
            for pair in zipped(folder/"rejection_cdr.zip"):
                od=pair[Odometry]
                v=od.twist.twist.linear.x
                yield decode_grid(pair[GridMap]),xytheta(od.pose.pose),(1 if v>0 else -1) if abs(v)>.025 else None
    else:
        engine=Engine("auto")
        def stream():
            for path in sorted(folder.glob("frame_*.npz")):
                yield (*load_packet(path),None)
    case_rows=[]
    with filename.open("w") as out:
        def write(data):
            print(json.dumps(data,allow_nan=False),file=out,flush=True)
        write(dict(kind="protocol",support_radius_cells=radius,source=folder.name,witness=witness,
                   scope="fresh layer cache for each arm, compared only site+passage extraction and prior edge replay",
                   timing="wall milliseconds, common layer setup, sensor input and path planning excluded",
                   code_sha256=sha256(Path(__file__).read_bytes()).hexdigest()))
        for i,(packet,xyz,gear) in enumerate(stream(),1):
            if limit and i>limit:
                break
            edges=[e for e in engine.graph.edges.values() if e["ok"]] if engine.graph else []
            engine.ingest(packet,xyz,gear)
            m=engine.mission
            # Identical state at the instant of graph refresh. Neither arm has
            # access to the online layer's motion verdict cache or to the other arm.
            outputs={}
            timing={}
            for name in (("full","local") if i%2 else ("local","full")):
                layer=copy(m.layer)
                layer.cache={}
                t0=perf_counter_ns()
                if name=="local":
                    local.begin(layer)
                    sites,throats=extract(local)
                else:
                    sites,throats=extract(layer)
                t1=perf_counter_ns()
                checks=[(local.replay(e["start"],e["word"],audit=True) if name=="local"
                         else layer.replay(e["start"],e["word"],audit=True)) for e in edges]
                t2=perf_counter_ns()
                outputs[name]=(sites,throats,checks)
                timing[name]=dict(sites_ms=(t1-t0)*1.e-6,edges_ms=(t2-t1)*1.e-6,total_ms=(t2-t0)*1.e-6)
            assert outputs["full"]==outputs["local"],i
            sites,throats,checks=outputs["local"]
            assert sites==engine.graph.sites and throats==engine.graph.throats
            assert checks==[x["check"] for x in engine.graph.feedback]
            status=engine.plan()
            if sim:
                actual=rows[i-1]
                for k in ("stamp_ns","status","word","path_m","changes","measured_cells"):
                    assert status[k]==actual[k],(i,k,status[k],actual[k])
            row=dict(kind="page",version=i,ns=m.ns,status=status["status"],sites=len(sites),
                     headings=sum(len(q[1]) for q in sites.values()),passages=len(throats),edges=len(edges),
                     withdrawals=sum(not x["ok"] for x in checks),stats=local.stats,timing=timing)
            write(row)
            case_rows.append(row)
        assert case_rows and (not limit or len(case_rows)==limit)
        periods={}
        for key,subset in (("all",case_rows),("first_20",case_rows[:20]),("last_20",case_rows[-20:])):
            aggregate={arm:{f:median(x["timing"][arm][f] for x in subset)
                            for f in ("sites_ms","edges_ms","total_ms")} for arm in ("full","local")}
            periods[key]=dict(frames=len(subset),medians=aggregate,
                  counts=sum((Counter(x["stats"]) for x in subset),Counter()),
                  edge_checks=sum(x["edges"] for x in subset),withdrawals=sum(x["withdrawals"] for x in subset))
        write(dict(kind="summary",frames=len(case_rows),equal=True,periods=periods))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--limit",type=int,default=None)
    p.add_argument("--witness",action="store_true")
    a=p.parse_args()
    run(a.folder,a.limit,a.out,a.witness)
