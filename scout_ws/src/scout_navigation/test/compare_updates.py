"""Compare two independent engines on every recorded observation, without ROS dispatch."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from statistics import median

import numpy as np

from scout_navigation import updates
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine
from scout_navigation.storage import SIZE


def run(folder,limit,search="baseline"):
    sim=(folder/"rejection_cdr.zip").is_file()
    if sim:
        from diagnose_prefix import zipped,events,GridMap,Odometry,decode_grid,xytheta
        rows=events(folder)
        goal=",".join(map(str,rows[0]["requested_goal"]))
        search=rows[0]["search_profile"]
        prefix=rows[0]["prefix_profile"]
        def stream():
            for pair in zipped(folder/"rejection_cdr.zip"):
                od=pair[Odometry]
                v=od.twist.twist.linear.x
                yield decode_grid(pair[GridMap]),xytheta(od.pose.pose),(1 if v>0 else -1) if abs(v)>.025 else None
    else:
        goal,prefix="auto","progress"
        def stream():
            for f in sorted(folder.glob("frame_*.npz")):
                yield (*load_packet(f),None)
    engines={k:Engine(goal,sim_prior=sim,search_profile=search,prefix_profile=prefix,update_profile=k)
             for k in ("full","incremental")}
    def emit(**obj):
        print(json.dumps(obj,allow_nan=False),flush=True)
    emit(kind="protocol",source=folder.name,search=search,prefix=prefix,goal=goal,
         scope="separate engine states; ingest includes terrain, visited footprint, ingress and graph, excludes plan",
         update_sha256=sha256(Path(updates.__file__).read_bytes()).hexdigest())
    history=[]
    totals=Counter()
    for i,(packet,xyz,gear) in enumerate(stream(),1):
        if limit and i>limit:
            break
        out={}
        for k in (("full","incremental") if i%2 else ("incremental","full")):
            e=engines[k]
            e.ingest(packet,xyz,gear)
            status=e.plan()
            if k=="incremental":
                assert status.pop("update_profile")=="incremental"
                totals.update(status.pop("update_checks"))
            status.pop("planner_ms")
            status.pop("map_ms")
            out[k]=status
        a,b=engines.values()
        assert out["full"]==out["incremental"],(i,[k for k in out["full"] if out["full"][k]!=out["incremental"].get(k)])
        assert (a.path,a.hubs,a.word)==(b.path,b.hubs,b.word)
        assert a.mission.visited==b.mission.visited
        assert a.driven_tiles.keys()==b.driven_tiles.keys()
        assert all(np.array_equal(a.driven_tiles[k],b.driven_tiles[k]) for k in a.driven_tiles)
        assert a.mission.tiles.keys()==b.mission.tiles.keys()
        for key,tile in a.mission.tiles.items():
            for name in ("undriven","hard","veto","direct","scored","measured_seen"):
                assert np.array_equal(tile[name],b.mission.tiles[key][name]),(i,key,name)
        for attr in ("sites","throats","unvisited","edges","feedback","previous"):
            assert getattr(a.graph,attr)==getattr(b.graph,attr),(i,attr)
        if sim:
            for key in ("stamp_ns","status","word","path_m","changes","measured_cells","untraversed_cells",
                        "sites","unvisited_sites","directional_gates","gate_margin","at_final_goal"):
                assert out["full"][key]==rows[i-1][key],(i,key)
        radius=b.graph.local_checks.radius
        seam_sites=sum((x%SIZE<radius or x%SIZE>=SIZE-radius or y%SIZE<radius or y%SIZE>=SIZE-radius)
                             for x,y in a.graph.sites)
        rec=dict(kind="page",version=i,ns=a.mission.ns,status=status["status"],sites=len(a.graph.sites),
                 unvisited=len(a.graph.unvisited),untraversed=a.untraversed_cells,near_tile_seam=seam_sites,
                 negative_coordinates=sum(x<0 or y<0 for x,y in a.graph.sites),old_edges=len(a.graph.feedback),
                 withdrawals=sum(q["status"]=="withdrawn" for q in a.graph.feedback),
                 ingest_ms={k:e.update_ms for k,e in engines.items()})
        history.append(rec)
        emit(**rec)
    assert history and (not limit or len(history)==limit)
    emit(kind="summary",frames=len(history),equal=True,counts=totals,
         aggregate={k:sum(r[k] for r in history) for k in ("near_tile_seam","negative_coordinates","old_edges","withdrawals")},
         median_ingest_ms={k:median(r["ingest_ms"][k] for r in history) for k in engines})


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--limit",type=int)
    p.add_argument("--search",choices=("baseline","repair"),default="baseline")
    a=p.parse_args()
    run(a.folder,a.limit,a.search)
