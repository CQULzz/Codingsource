"""Offline regression at a recorded observation, including controlled perturbations.

The source is a complete chronological HT and odometry prefix. The optional
4 mm offset and one changed score are invalidation tests, never motion evidence.
"""
from argparse import ArgumentParser
from copy import deepcopy
from hashlib import sha256
import json
from math import dist
from pathlib import Path

from diagnose_prefix import zipped,events,GridMap,Odometry,decode_grid,xytheta
from scout_navigation import lattice as T
from scout_navigation.engine import Engine,ingress,quantize
from scout_navigation.motion import angle,measured_sweep,template
from scout_navigation.roadmap import Roadmap
from scout_navigation.storage import record_footprint,update_undriven
from scout_navigation.terrain import Mission


def rebuild(folder,limit):
    rows=events(folder)
    path=folder/"rejection_cdr.zip"
    digest=sha256()
    with path.open("rb") as source:
        for block in iter(lambda:source.read(1048576),b""):
            digest.update(block)
    assert digest.hexdigest()==json.loads((folder/"rejection_cdr.json").read_text())["sha256"]
    visited={}
    previous=None
    for i,pair in enumerate(zipped(path),1):
        row=rows[i-1]
        p=decode_grid(pair[GridMap])
        pose=xytheta(pair[Odometry].pose.pose)
        assert int(p["ns"])==i*100000000==row["stamp_ns"] and row["version"]==i
        assert dist(pose[:2],row["measured_pose"][:2])<1.e-7
        assert abs(angle(pose[2]-row["measured_pose"][2]))<1.e-7
        root=(*quantize(pose),row["measured_pose"][3])
        if i==1:
            m=Mission("probe-regression",root,sim_prior=True,start_xy=(0.,0.))
        m.ingest_ht(p,task=m.task,parent=m.version,root=root)
        record_footprint(visited,measured_sweep(previous,pose))
        previous=pose
        assert (len(m.direct),len(m.scores),len(m.veto))==(row["direct"],row["scored"],row["veto"])
        if i==limit:
            break
    assert i==limit and update_undriven(m.tiles,visited)==row["untraversed_cells"]
    return m,p,row,digest.hexdigest()


def check(m,p,row,offset):
    e=Engine(",".join(map(str,row["requested_goal"])),sim_prior=True,prefix_profile="probe",
             update_profile="incremental")
    x,y,yaw,g=row["measured_pose"]
    e.mission=m
    e.measured=(x,y+offset,yaw,g)
    e.gear_source="unknown"
    e.bridge,e.why=ingress(m.layer,e.measured)
    assert e.bridge
    m.root=e.bridge["root"]
    e.graph=Roadmap(m,update_profile="incremental")
    e.trajectory=[e.measured[:3]]
    selected=e.plan()
    proof=selected["probe_proof"]
    assert proof and selected["prefix_source"]=="direction_probe"
    assert selected["swept_unsupported_cells"]==selected["swept_hard_cells"]==0
    assert dist(proof["return_pose"][:2],e.measured[:2])<1.e-8
    assert abs(angle(proof["return_pose"][2]-e.measured[2]))<1.e-8
    assert bool(offset)==bool(proof["inverse_ingress"])
    edge_key,edge=next((k,z) for k,z in e.graph.edges.items() if z["method"]=="direction_probe")
    u=edge["end"]
    inverse=T.invert(edge["word"][-1])
    a,b,k,z=template(u[2],inverse)[1][0]
    reader=u[0]+a,u[1]+b
    idx=tuple(round(t/T.S)+120-c for t,c in zip(p["xy"][:2],reader))
    assert reader in m.scores and p["s"][(k,*idx)]>=z/100
    original=float(p["s"][(k,*idx)])
    p["s"][(k,*idx)]=.01
    p["ns"]=int(p["ns"])+100000000
    m.ingest_ht(p,task=m.task,parent=m.version,root=m.root)
    e.graph.refresh()
    fb=next(v for v in e.graph.feedback if (v["start"],v["target"])==edge_key)
    assert fb["status"]=="withdrawn" and fb["check"]["key"][:3]==(*reader,k)
    assert e._remaining() is None
    return dict(offset_y=offset,proof=proof,word=selected["word"],path_m=selected["path_m"],
                measured_sweep=selected["swept_measured_cells"],directional_gates=selected["directional_gates"],
                injected_change=dict(reader=(*reader,k),before=original,after=float(p["s"][(k,*idx)])),
                feedback=fb,old_suffix_valid=False)


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--version",required=True,type=int)
    args=parser.parse_args()
    m,p,row,digest=rebuild(args.folder,args.version)
    cases=[check(deepcopy(m),deepcopy(p),row,offset) for offset in (0.,-.004)]
    print(json.dumps(dict(scope="recorded frames then deliberate offset and score changes; no execution",
                          archive=digest,version=args.version,cases=cases),allow_nan=False,indent=2))
