"""Bind the first probe to controller receipts and recheck every issued atom.

Full original path and carried suffix are separate checks. A rejected suffix
does not imply that an unexecuted edge was still in the one-version graph.
"""
from argparse import ArgumentParser
from hashlib import sha256
import json
from math import dist
from pathlib import Path
from zipfile import ZipFile

from rclpy.serialization import deserialize_message
from diagnose_prefix import events,GridMap,Odometry,decode_grid,xytheta
from scout_navigation import lattice as T
from scout_navigation.engine import quantize,check_motion
from scout_navigation.motion import angle,advance,centre,template
from scout_navigation.terrain import Mission,world


def audit(folder,stop):
    records=events(folder)
    receipts=[r["result"] for r in map(json.loads,(folder/"receipts.jsonl").read_text().splitlines())
              if r["topic"]=="navigation_status"]
    assert records==receipts
    entities=list(map(json.loads,(folder/"trajectory.jsonl").read_text().splitlines()))
    first=next(r for r in records if r.get("probe_proof"))
    v=first["version"]
    q=first["probe_proof"]
    start=tuple(q["root"])
    word=T.invert(q["return_word"])
    assert not q["ingress_word"] and word==first["word"]
    manifest=json.loads((folder/"rejection_cdr.json").read_text())
    data=[]
    old_keys=set()
    current=start
    for c in word:
        old_keys.update((current[0]+a,current[1]+b,k,z) for a,b,k,z in template(current[2],c)[1])
        current=T.next_state(current,c)
    old_keys.add((*q["missing_reader"],50))
    assert list(current)==q["end"]
    with ZipFile(folder/"rejection_cdr.zip") as z:
        for i,row in enumerate(records[:stop],1):
            stamp=i*100000000
            assert row["version"]==i and row["stamp_ns"]==stamp
            pair={}
            for name,cls in (("odom",Odometry),("ht",GridMap)):
                rec=manifest["frames"][str(stamp)]["/scout/"+name]
                buf=z.read(rec["name"])
                assert sha256(buf).hexdigest()==rec["sha256"]
                pair[name]=deserialize_message(buf,cls)
            p=decode_grid(pair["ht"])
            assert int(p["ns"])==stamp
            pose=xytheta(pair["odom"].pose.pose)
            assert dist(pose[:2],row["measured_pose"][:2])<1.e-7
            assert abs(angle(pose[2]-row["measured_pose"][2]))<1.e-7
            root=(*quantize(pose),row["measured_pose"][3])
            if i==1:
                m=Mission("probe-steps",root,sim_prior=True,start_xy=(0.,0.))
            m.ingest_ht(p,task=m.task,parent=m.version,root=root)
            assert (len(m.direct),len(m.veto),len(m.scores))==(row["direct"],row["veto"],row["scored"])
            if i<v:
                continue
            layer=m.layer
            atoms=[]
            u=start
            for j,c in enumerate(word):
                verdict=layer.check(u,c)
                gates=[(u[0]+a,u[1]+b,k,z) for a,b,k,z in template(u[2],c)[1]]
                atoms.append(dict(index=j,start=u,cmd=c,verdict=verdict,readers=gates))
                u=T.next_state(u,c)
            observed=[]
            for gx,gy,k,z0 in sorted(old_keys):
                r=m.scores.get((gx,gy))
                a,b=(round(t/T.S)+120-c for t,c in zip(p["xy"][:2],(gx,gy)))
                inside=0<=a<241 and 0<=b<241
                masks={key:bool(p[key][a,b]) for key in ("me","v","ph","ob","fresh","hard","expired")
                       if inside and key in p}
                observed.append(dict(reader=(gx,gy,k,z0),score=float(r[k]) if r is not None else None,
                        low=m.low.get((gx,gy,k)),verdict=layer.gates([(gx,gy,k,z0)]),
                        centre_supported=centre((gx,gy,k,z0)) in layer.support,masks=masks))
            a=entities[i-1]
            assert a["stamp_ns"]==stamp
            if i>v:
                assert a["source_status"]==receipts[i-2] and a["source_version"]==i-1
            partial=None
            if dist(pose[:2],world(start)[:2])<1.e-7 and word[0] in "+-":
                next_yaw=world(T.next_state(start,word[0]))[2]
                delta=angle(next_yaw-pose[2])
                partial=check_motion(layer,(*pose,root[3]),(0.,delta))
            data.append(dict(version=i,pose=pose,issued_word=row["word"],source=row["prefix_source"],
                 receipt_status=row["status"],reported_changes=row["changes"],incoming_action=(a["signed_m"],a["turn_rad"]),
                 carried_initial_turn=partial,atoms=atoms,gates=observed,original_forward=layer.replay(start,word,audit=True),
                 original_reverse=layer.replay(u,q["return_word"],audit=True)))
    return dict(scope="original proposal on each new map; partial first rotation checked from actual pose",
                archive=manifest["sha256"],all_receipts_match=True,query=q,interval=data)


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--stop",required=True,type=int)
    a=parser.parse_args()
    print(json.dumps(audit(a.folder,a.stop),allow_nan=False,indent=2))
