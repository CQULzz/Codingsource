"""Re-evaluate the exact inverse of the measured motion at every later map.

This is not a controller. Each return is a separate offline question. It may
use only the ground, vetoes and directions known on the named version. Never
interpret a blocked exact retrace as proof that no other return is possible.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from math import dist
from pathlib import Path

from diagnose_prefix import zipped,events,GridMap,Odometry,decode_grid,xytheta
from readers import enumerate_readers
from scout_navigation import lattice as T
from scout_navigation.engine import quantize,ingress
from scout_navigation.motion import advance,angle,centre,geometry,name
from scout_navigation.terrain import Mission

DT=100000000


def equal(a,b):
    return dist(a[:2],b[:2])<1.e-7 and abs(angle(a[2]-b[2]))<1.e-7


def sweep(src,dst,step):
    a=(*src[:3],src[3] if len(src)>3 else 0)
    assert equal(advance(a,step),dst)
    body,readers=geometry((0.,0.),a,step)
    if any(step):
        independent=enumerate_readers(src[:3],dst[:3],name(step))
        assert independent <= readers
    body.update(k[:2] for k in readers)
    body.update(centre(k) for k in readers)
    return body,readers


def check(layer,body,readers):
    bad=body-layer.support
    veto=bad & layer.m.veto
    reason,key,gap=layer.gates(sorted(readers))
    if bad:
        reason,key,gap=("obstacle" if veto else "unknown"),min(veto or bad),-1.
    return dict(ok=reason=="ok",reason=reason,key=key,margin=gap,
                required=len(body),unsupported=len(bad),veto=len(veto),gates=len(readers),
                prior_cells=sum(q not in layer.m.direct and q in layer.m.prior and
                                q not in layer.m.veto for q in body),
                unscored_gates=sum(k[:2] not in layer.m.scores for k in readers),
                prior_gates=sum(k[:2] not in layer.m.scores and k[:2] in layer.m.prior and
                                centre(k) in layer.m.prior for k in readers) if layer.m.prior else 0)


def run(folder,version=None,reader=None,limit=None):
    archive=folder/"rejection_cdr.zip"
    h=sha256()
    with archive.open("rb") as f:
        for chunk in iter(lambda:f.read(1048576),b""):
            h.update(chunk)
    manifest=json.loads((folder/"rejection_cdr.json").read_text())
    assert h.hexdigest()==manifest["sha256"]
    rows={r["stamp_ns"]:r for r in events(folder)}
    receipts=folder/"receipts.jsonl"
    if receipts.exists():
        assert list(rows.values())==[r["result"] for r in map(json.loads,receipts.read_text().splitlines())
                                     if r["topic"]=="navigation_status"]
    records=list(map(json.loads,(folder/"trajectory.jsonl").read_text().splitlines()))
    trace={r["stamp_ns"]:r for r in records}
    assert len(records)==len(trace)
    if version is None:
        version=next(r["version"] for r in rows.values() if r.get("probe_proof"))
    def emit(**obj):
        print(json.dumps(obj,allow_nan=False),flush=True)
    counts=Counter()
    first={}
    previous=None
    body,readers=set(),set()
    processed=0
    pending=[]
    for i,pair in enumerate(zipped(archive),1):
        ns=i*DT
        if ns not in rows or ns not in trace or (limit and i>limit):
            break
        row,entity=rows[ns],trace[ns]
        p=decode_grid(pair[GridMap])
        pose=xytheta(pair[Odometry].pose.pose)
        assert int(p["ns"])==ns==row["stamp_ns"] and i==row["version"]
        assert equal(pose,row["measured_pose"]) and equal(pose,(entity["x"],entity["y"],entity["yaw"]))
        root=(*quantize(pose),row["measured_pose"][3])
        if i==1:
            m=Mission("reverse-check",root,sim_prior=True,start_xy=(0.,0.))
        step=(entity["signed_m"],entity["turn_rad"])
        issued=None
        if i>version and any(step):
            old=rows[ns-DT]
            assert old["ok"] and old["word"]
            if receipts.exists():
                assert entity["source_status"]==old
            if old["word"][0]!=name(step):
                # The controller discards an already reached waypoint, including
                # tiny residual pivots encoded by the continuous ingress.
                assert pending and old["word"].startswith(pending[0][0])
                skip=0
                for code,point in pending:
                    if not (dist(previous[:2],point[:2])<=1.e-5 and
                            abs(angle(previous[2]-point[2]))<1.e-6):
                        break
                    skip+=1
                assert skip and old["word"][skip]==name(step)
                counts["skipped_completed_ingress"]+=1
            assert entity["source_plan_ns"]==entity["nav_ack_ns"]==ns-DT
            assert entity["source_version"]==i-1
            outward=sweep(previous,pose,step)
            issued=check(m.layer,*outward)
            assert issued["ok"],(i,issued)
            reverse=sweep(pose,previous,(-step[0],-step[1]))
            body.update(reverse[0])
            readers.update(reverse[1])
            counts["moving"]+=1
        elif i>version:
            assert equal(previous,pose)
            counts["stationary"]+=1
        m.ingest_ht(p,task=m.task,parent=m.version,root=root)
        assert (len(m.direct),len(m.scores),len(m.veto))==(row["direct"],row["scored"],row["veto"])
        before,previous=previous,pose
        if i<version:
            continue
        if row["status"]!="revalidated":
            pending=[]
            if row.get("ingress"):
                bridge,why=ingress(m.layer,(*pose,root[3]))
                assert not why and row["ingress"]==bridge["word"]
                pending=list(zip(bridge["word"],bridge["points"][1:]))
        elif pending and any(step):
            consumed=len(old["word"])-len(row["word"])
            if old.get("prefix_source")=="sensor_probe":
                # A completed floating-point pivot before the actual motion
                # may be removed along with at most one physical step.
                while pending and consumed and pending[0][0] in "+-":
                    p0=pending[0][1]
                    if dist(before[:2],p0[:2])>1.e-12 or abs(angle(before[2]-p0[2]))>1.e-10:
                        break
                    pending.pop(0)
                    consumed-=1
            assert consumed in (0,1)
            if consumed and pending:
                assert equal(pending[0][1],pose)
                pending.pop(0)
        if i==version:
            origin=pose
            target=row["intermediate_target"]
            proof=row.get("probe_proof") or row.get("detour_proof")
            if proof:
                assert version==proof["version"] and equal(origin,proof.get("measured_start",origin))
                if reader is None and proof.get("missing_reader"):
                    reader=tuple(proof["missing_reader"])
            assert reader is not None
            stop=sweep(pose,pose,(0.,0.))
            body.update(stop[0])
            emit(kind="protocol",archive=h.hexdigest(),run=folder.name,version=i,origin=origin,
                 issued_target=target,reader=reader,issued_word=row["word"],recorded_origin_proof=proof,
                 scope="new map applied to inverse readback substeps from issue pose, not a return execution")
        ret=check(m.layer,body,readers)
        counts["retrace_ok" if ret["ok"] else "retrace_invalid"]+=1
        if not ret["ok"]:
            first.setdefault("inverse_trace_denied",i)
        if target and equal(pose,target):
            first.setdefault("issued_intermediate_reached",i)
        if not row["ok"]:
            first.setdefault("navigation_refused",i)
        if row["status"]!="revalidated" and i>version:
            first.setdefault("next_new_decision",i)
        if row["changes"].get("withdrawn"):
            first.setdefault("withdrawal",i)
        gx,gy,k=reader
        ox,oy=T.OFF[k]
        scores=m.scores.get((gx,gy))
        value=float(scores[k]) if scores is not None else None
        if value is not None:
            first.setdefault("score_available",i)
        verdict=m.layer.gates([(*reader,50)])
        direct=(gx,gy) in m.direct
        supported=((gx,gy) in m.layer.support and (gx-ox,gy-oy) in m.layer.support)
        if verdict[0]=="ok" and supported and value is not None:
            first.setdefault("measured_reader_passes",i)
        if proof:
            start,end=tuple(proof["root"]),tuple(proof["end"])
            previous_return=m.layer.replay(end,proof["return_word"],audit=True)
            if not previous_return["ok"]:
                first.setdefault("original_return_denied",i)
            previous_leg=m.layer.replay(start,T.invert(proof["return_word"]),audit=True)
            if not previous_leg["ok"]:
                first.setdefault("original_forward_denied",i)
        else:
            previous_leg=previous_return=None
        emit(kind="observation",version=i,pose=pose,status=row["status"],source=row["prefix_source"],
             changes=row["changes"],target=row["intermediate_target"],issued_action=issued,
             inverse_so_far=ret,original_return=previous_return,original_forward=previous_leg,
             reader=dict(score=value,gate=verdict,direct=direct,support=supported),
             distance_to_original_pose_m=dist(pose[:2],origin[:2]))
        processed=i
    assert processed>=version
    emit(kind="summary",first=first,from_version=version,last_version=processed,reports=counts,
         last_pose=previous,return_at_last=ret,at_goal=rows[processed*DT]["at_final_goal"])


if __name__=="__main__":
    p=ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--version",type=int)
    p.add_argument("--reader",nargs=3,type=int)
    p.add_argument("--limit",type=int)
    a=p.parse_args()
    run(a.folder,a.version,a.reader,a.limit)
