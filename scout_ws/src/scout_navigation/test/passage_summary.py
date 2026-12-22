"""Summarize only the contiguous matched audit/HT/odometry/entity prefix."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import cos, dist, sin, remainder, tau
from pathlib import Path
from zipfile import ZipFile

DT = 100000000


def overlap(pose, bounds, length, width):
    """Separating-axis test, including the two body-local axes."""
    x,y,t=pose
    l,r,b,e=bounds
    x0,y0=(l+r)/2,(b+e)/2
    c,s=cos(t),sin(t)
    for a,d in ((1.,0.),(0.,1.),(c,s),(-s,c)):
        scene=(r-l)*abs(a)/2+(e-b)*abs(d)/2
        body=length*abs(c*a+s*d)/2+width*abs(-s*a+c*d)/2
        if abs((x-x0)*a+(y-y0)*d)>body+scene+1.e-10:
            return False
    return True


def hit_segment(a,b,bounds):
    low,high=0.,1.
    for x,y,lo,hi in zip(a,b,bounds[::2],bounds[1::2]):
        if x==y:
            if not lo<=x<=hi:
                return False
        else:
            t0,t1=sorted(((lo-x)/(y-x),(hi-x)/(y-x)))
            low,high=max(low,t0),min(high,t1)
    return low<=high


def describe(poses,bounds):
    centres=[i for i,(x,y,_) in enumerate(poses,1)
             if bounds[0]<=x<=bounds[1] and bounds[2]<=y<=bounds[3]]
    segments=[i for i,(a,b) in enumerate(zip(poses,poses[1:]),1) if hit_segment(a,b,bounds)]
    output=dict(centre_versions=centres,centre_segment_starts=segments)
    for label,length,width in (("body",.93,.70),("planning",.97,.74)):
        hits=[(i,p) for i,p in enumerate(poses,1) if overlap(p,bounds,length,width)]
        output[label]=dict(versions=[i for i,p in hits],
             max_front_beyond_entry_m=max((p[1]+length*abs(sin(p[2]))/2+
                                      width*abs(cos(p[2]))/2-bounds[2] for i,p in hits), default=None),
             first_pose=hits[0][1] if hits else None,last_pose=hits[-1][1] if hits else None)
    return output


def run(folder,bounds):
    def read(name):
        return json.loads((folder/name).read_text())
    def records(name):
        return list(map(json.loads,(folder/name).read_text().splitlines()))
    result,manifest=read("result.json"),read("rejection_cdr.json")
    nav=[r["result"] for r in records("audit.jsonl") if r["topic"]=="navigation_status"]
    rows={r["stamp_ns"]:r for r in nav}
    entities=records("trajectory.jsonl")
    trace={r["stamp_ns"]:r for r in entities}
    assert len(nav)==len(rows) and len(trace)==len(entities)
    h=sha256()
    with (folder/"rejection_cdr.zip").open("rb") as source:
        for chunk in iter(lambda:source.read(1048576),b""):
            h.update(chunk)
    assert h.hexdigest()==manifest["sha256"]
    assert len(manifest["frames"])==manifest["count"]
    with ZipFile(folder/"rejection_cdr.zip") as z:
        names=set(z.namelist())
    poses,used=[],[]
    for i in range(1,len(rows)+1):
        stamp=i*DT
        if stamp not in rows or stamp not in trace or str(stamp) not in manifest["frames"]:
            break
        pair=manifest["frames"][str(stamp)]
        assert all(pair[k]["name"] in names for k in ("/scout/odom","/scout/ht"))
        row,entity=rows[stamp],trace[stamp]
        assert row["version"]==i and row["requested_goal"]==nav[0]["requested_goal"]
        pose=entity["x"],entity["y"],entity["yaw"]
        assert dist(row["measured_pose"][:2],pose[:2])<1.e-7
        assert abs(remainder(row["measured_pose"][2]-pose[2],tau))<1.e-7
        if i>1 and (entity["signed_m"] or entity["turn_rad"]):
            assert entity["source_plan_ns"]==entity["nav_ack_ns"]==stamp-DT
            assert entity["source_version"]==i-1 and rows[stamp-DT]["ok"]
        poses.append(pose)
        used.append(row)
    assert poses
    launch=(folder/"launch.log").read_text()
    clean=[s for s in launch.splitlines() if "process has finished cleanly" in s]
    scope="contiguous archive-index, entity and status match only; CDR file SHA checked; no unmatched tail"
    return dict(run=folder.name,scope=scope,reason=result["reason"],rc=result["rc"],exits=clean,
                pairs=manifest["count"],entities=len(trace),reports=len(rows),common=len(poses),
                last_paired_ns=len(poses)*DT,archive_sha256=h.hexdigest(),bounds=bounds,
                last_pose=poses[-1],last_distance=used[-1]["remaining_goal_m"],
                at_final_goal=used[-1]["at_final_goal"],statuses=Counter(r["status"] for r in used),
                first_rejection=next((r["version"] for r in used if not r["ok"]),None),
                geometry=describe(poses,bounds))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--bounds",nargs=4,type=float,required=True)
    a=p.parse_args()
    print(json.dumps(run(a.folder,a.bounds),indent=2,allow_nan=False))
