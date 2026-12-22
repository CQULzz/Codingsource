"""Read only. Audit complete Indoor CPU replays against independent AEDE receipts.

No ROS nodes, process launches, TARE bridge imports or candidate generation.
The navigation library supplies only its existing HT decoder, storage and sweep
geometry. The actual TARE output is matched to the six native callbacks.
"""
from argparse import ArgumentParser
from collections import Counter, defaultdict
from contextlib import closing
from hashlib import sha256
import json
from math import atan2, cos, dist, isfinite, remainder, sin, tau
from pathlib import Path
import sqlite3
import struct
import sys

import numpy as np
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

ROOT=Path(__file__).resolve().parents[3]
SIM=ROOT/"evidence/sim"
sys.path[:0]=[str(ROOT/"src/scout_navigation"),str(SIM/"tare_wire")]
from verify import HIT, fingerprints, optical, calibration, RIG, TABLE
from scout_navigation.engine import quantize, swept_cells
from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_navigation.motion import centre
from scout_navigation.terrain import Mission

DT=100_000_000
NATIVE="e67be3d644a3b09a203b17ff81647adb1bf64c096463b5158af4d6dba81ccb73"
YAML="9ad02bf2ba6f4827146cd80c94a9ad50edce6cadd24fdd2eca650633b02c354e"
TYPES={"/scout/odom":Odometry,"/scout/points":PointCloud2,"/scout/ht":GridMap}
GROUP={"runtime","runtime_breakdown","way_point","local_path","global_path","exploration_finish"}
TERRAIN={"terrain_map","terrain_map_ext"}


def require(ok,why):
    if not ok:
        raise ValueError(why)


def digest(data):
    return sha256(data).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def lines(path):
    with path.open("rb") as f:
        return list(map(json.loads,f))


def close_pose(a,b):
    return dist(a[:2],b[:2])<1.e-8 and abs(remainder(a[2]-b[2],tau))<1.e-8


def triples(archive,count,manual):
    """Index by each CDR header stamp. Do not assume SQLite write order."""
    trace,=[r for r in read(SIM/"tare_wire/triples.json")["records"] if r["summary"]["run"]==archive]
    total=trace["summary"]["complete_triples_from_start"]
    require(count==(10 if manual else total) and count<=total,"unexpected archival prefix")
    path=SIM/archive/"observations/observations_0.db3"
    with closing(sqlite3.connect(path.resolve().as_uri()+"?mode=ro&immutable=1",uri=True)) as db:
        index=defaultdict(dict)
        for name,key,head in db.execute("""SELECT t.name,m.id,substr(m.data,1,12)
            FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.serialization_format='cdr'"""):
            if name not in TYPES:
                continue
            sec,ns=struct.unpack_from("<iI",head,4)
            t=sec*10**9+ns
            require(head[:2]==b"\x00\x01" and name not in index[t],"repeated CDR")
            index[t][name]=key
        for i in range(1,count+1):
            hashes=trace["sha256_by_frame"][str(i)]
            t=i*DT
            require(index[t].keys()==TYPES.keys(),"partial input")
            data={}
            for name,cls in TYPES.items():
                raw,=db.execute("SELECT data FROM messages WHERE id=?",(index[t][name],)).fetchone()
                require(digest(raw)==hashes[name],"CDR changed")
                msg=deserialize_message(raw,cls)
                require(stamp_ns(msg.header)==t and msg.header.frame_id=="map","timing or frame")
                data[name]=msg
            yield tuple(data[k] for k in TYPES),hashes


def native_events(folder,count):
    manifest=read(folder/"inputs.json")
    params=read(folder/"parameters.json")
    exit_record=read(folder/"exit.json")
    for k,v in manifest["commands"].items():
        require(digest(Path(v[0]).read_bytes())==manifest["binaries"][k] and
                not any("cmd_vel" in field for field in v),"binary changed or control command")
    argv=manifest["commands"]["native"]
    require(digest(Path(argv[argv.index("--params-file")+1]).read_bytes())==manifest["config_sha256"]==YAML and
            manifest["binaries"]["native"]==NATIVE and manifest["domain"]==81 and
            manifest["variant"]=="upstream" and manifest["scene"]=="indoor" and
            manifest["sensor"]==RIG and manifest["table"]==TABLE and manifest["period_ns"]==DT and
            manifest["source_pose"]==manifest["stamp"]=="scan_start" and
            manifest["axis"]==[.1725,0.,.84849] and "kUseFrontier" not in params["declared"] and
            params["effective"]==dict(kAutoStart=True,kCheckTerrainCollision=True,kUseTerrainHeight=False,
                                      kUseMomentum=False),"wrong configuration")
    require(exit_record["pids"]==manifest["pids"] and exit_record["all_reaped"] and
            exit_record["codes"]["native"]==0,"wrong termination")
    stream=lines(folder/"native.jsonl")
    require([r["event"] for r in stream[:5]]==["started"]*3+["startup_excluded","ready"] and
            {r["name"]:r["pid"] for r in stream[:3]}==manifest["pids"] and
            all(r["index"]==0 for r in stream[:5]),"startup not excluded")
    events=defaultdict(dict)
    last=0
    for r in stream[5:]:
        n,k=r["index"],r["event"]
        require(1<=n<=count and n==last+(k=="input") and k not in events[n],
                "late or duplicated native callback")
        events[n][k]=r
        last=n
    require(last==count and all(a["elapsed_s"]<=b["elapsed_s"] for a,b in zip(stream,stream[1:])),
            "missing tail or nonmonotonic event")
    for n,r in events.items():
        required={"input"}|TERRAIN|(GROUP if n%5==0 else set())
        if "reset_requested" in r:
            required|={"reset_requested","reset_excluded"}
            require(r["reset_requested"]["elapsed_s"]<=r["reset_excluded"]["elapsed_s"] and
                    dist(r["reset_excluded"]["xyz"],r["input"]["axis_xyz"])<1.e-5,"invalid reset ack")
        require(r.keys()==required and all(abs(r[k]["stamp_ns"]-(n-1)*DT)<=1 for k in TERRAIN),
                "wrong callbacks for scan "+str(n))
    return stream[3],events,exit_record


def check_path(m,nav,path,position):
    require(nav["measured_cells"]==len(m.measured_seen) and nav["scored"]==len(m.scores) and
            nav["veto"]==len(m.veto) and nav["path_poses"]==len(path) and
            close_pose(nav["measured_pose"],position),"map or pose mismatch")
    if not nav["ok"]:
        require(not path and not nav["word"],"invalid motion authorization")
        return
    require(path and close_pose(path[0],position) and close_pose(path[-1],nav["planned_end"]),
            "detached route")
    readers=set()
    cells=swept_cells(path,nav["word"],readers)
    prior=sum(q[:2] not in m.scores for q in readers)
    require(all(q in m.layer.support and q not in m.hard for q in cells) and
            all(q[:2] in m.layer.support and centre(q) in m.layer.support for q in readers) and
            m.layer.gates(readers)[0]=="ok" and nav["swept_unsupported_cells"]==nav["swept_hard_cells"]==0
            and len(cells)==nav["swept_support_cells"] and len(readers)==nav["directional_gates"] and
            prior==nav["prior_gates"] and len(readers)-prior==nav["scored_gates"],"invalid sweep or gate")


def audit(folder):
    summary=read(folder/"summary.json")
    name,n=summary["archive"],summary["count"]
    manual=summary.get("manual_reset_after_five",False)
    if manual:
        require(read(folder/"request.json")==dict(archive=name,frames=10,manual_reset_after_five=True),
                "unmarked protocol test")
    startup,events,exit_status=native_events(folder,n)
    decisions=lines(folder/"decisions.jsonl")
    trace=lines(SIM/name/"trajectory.jsonl")
    require(len(decisions)==n and len(trace)>=n+1 and summary["exit"]==exit_status,"wrong trace length")
    _,z,_=calibration("indoor")
    start=(0.,0.,z,0.)
    axis=optical(start)
    require(dist(startup["xyz"],[axis[0]+12.,*axis[1:]])<1.e-5,"unexpected startup")
    twist=(0.,0.)
    previous=active=mission=None
    ledger=[]
    states,status,counts=Counter(),Counter(),Counter()
    for i,(messages,hashes) in enumerate(triples(name,n,manual),1):
        od,cloud,grid=messages
        event=events[i]
        r=event["input"]
        d=decisions[i-1]
        q=trace[i-1]
        p,nav=d["tare"],d["navigation"]
        pose=xytheta(od.pose.pose)
        rot=od.pose.pose.orientation
        end=(*pose[:2],od.pose.pose.position.z,remainder(2*atan2(rot.z,rot.w),tau))
        axis=optical(start)
        require(od.child_frame_id=="base_footprint" and close_pose(pose,q["odom_xyyaw"]) and
                dist(r["start_xyzyaw"],start)<1.e-10 and dist(r["end_xyzyaw"],end)<1.e-10 and
                dist(r["axis_xyz"],axis)<1.e-10 and dist(r["start_twist"],twist)<1.e-9 and
                r["source_ns"]==(i-1)*DT and q["stamp_ns"]==d["stamp_ns"]==p["stamp_ns"]==r["stamp_ns"]==
                nav["stamp_ns"]==nav["map_ns"]==nav["plan_ns"]==i*DT and
                d["index"]==p["index"]==nav["version"]==i and d["executed"] is False,"timing or pose")
        hits=np.frombuffer(cloud.data,HIT)
        points=np.zeros((len(hits),4),dtype="<f4")
        points[:,:3]=hits["p"]
        require(digest(cloud.data)==q["cloud_sha256"]==d["cloud_sha256"]==r["cloud_sha256"]==p["cloud_sha256"]
                and d["cdr_sha256"]==hashes and hashes["/scout/ht"]==d["ht_sha256"] and
                r["registered_sha256"]==digest(points) and r["points"]==cloud.width==len(hits)
                and (r["F"],r["wire"])==fingerprints(hits,(i-1)*DT,start),"cloud not bound to inputs")
        manual_reset=manual and i==6
        require(nav["tare"]==p and p["previous_feedback"]==previous and
                p["reset"]==bool(previous and previous["failed"]) and
                (p["reset"] or manual_reset)==("reset_requested" in events.get(i-1,{})),
                "feedback or reset mismatch")
        if manual_reset:
            require(events[5]["reset_requested"]["feedback"]==dict(source_frame=5,reason="manual_protocol_probe")
                    and previous["ok"] and not previous["failed"],"manual reset was not isolated")
            active=None
        if p["reset"]:
            require(previous==events[i-1]["reset_requested"]["feedback"],"reset for wrong refusal")
        if previous and (previous["failed"] or previous["at_final_goal"]):
            active=None
        state="await_first" if i<5 else ("held" if active else "wait_reselection")
        if i%5==0:
            target=event["way_point"]["xyz"]
            require(event["local_path"]["xyz"] and not event["exploration_finish"]["data"] and
                    all(map(isfinite,target)) and dist(axis[:2],target[:2])>1.e-8 and
                    event["way_point"]["stamp_ns"]>startup["stamp_ns"],"unexpected native waypoint")
            yaw=atan2(target[1]-axis[1],target[0]-axis[0])
            goal=[target[0]-.1725*cos(yaw),target[1]-.1725*sin(yaw),yaw]
            active=dict(source_frame=i,valid_through=i+4,sensor_xyz=target,goal=goal)
            state="new"
            ledger.append(dict(group=[i-4,i],sensor_xyz=target,goal=goal,
                               local_poses=len(event["local_path"]["xyz"]),
                               first_status=nav["status"],first_command=nav["word"][:1]))
        expected=active or dict(source_frame=None,valid_through=None,sensor_xyz=None,goal=None)
        require(p["state"]==state and all(p[k]==v for k,v in expected.items()) and
                nav.get("requested_goal")==expected["goal"] and
                ((active and i<=active["valid_through"]) or (not active and not nav["ok"])),
                "unbound or expired goal")
        packet=decode_grid(grid)
        require("fresh" in packet and "hard" in packet,"wrong HT format")
        root=(*quantize(pose),0)
        if mission is None:
            mission=Mission("offline",root,sim_prior=True,start_xy=(0.,0.))
        mission.ingest_ht(packet,task=mission.task,parent=i-1,root=root)
        check_path(mission,nav,d["path"],pose)
        previous=dict(version=i,stamp_ns=i*DT,source_frame=expected["source_frame"],ok=nav["ok"],
                      status=nav["status"],failed=bool(active and not nav["ok"]),
                      at_final_goal=nav.get("at_final_goal",False),execution=None)
        states[state]+=1
        status[nav["status"]]+=1
        counts["sweeps_checked"]+=nav["ok"]
        counts["directional_gates"]+=nav["directional_gates"]
        counts["prior_gates"]+=nav["prior_gates"]
        counts["refusals_with_goal"]+=previous["failed"]
        counts["resets"]+=p["reset"]
        counts["turning_scans"]+=abs(remainder(end[3]-start[3],tau))>1.e-9
        counts["changed_axis"]+=dist(axis,optical(end))>1.e-9
        counts["returns"]+=len(hits)
        start=end
        twist=(od.twist.twist.linear.x,od.twist.twist.angular.z)
    require(states==summary["proposals"] and status==summary["status"] and
            len(ledger)==summary["native_groups"]==n//5 and n%5==summary["tail"],"summary mismatch")
    files=["inputs.json","native.jsonl","decisions.jsonl","parameters.json","exit.json","summary.json"]
    if manual:
        files.append("request.json")
        require(all(d["tare"]["state"]=="wait_reselection" and not d["path"] for d in decisions[5:9])
                and decisions[9]["tare"]["state"]=="new","reset target survived")
    return dict(folder=folder.name,archive=name,count=n,complete_groups=n//5,tail=n%5,
                manual_reset_after_five=manual,
                startup_excluded=startup["xyz"],counts=counts,states=states,status=status,
                first_previous_movement_during_wait=next((j for j,r in enumerate(trace[1:5],1)
                    if r["signed_m"] or r["turn_rad"]),None),
                last_held_source=active["source_frame"] if active else None,groups=ledger,
                exits=exit_status["codes"],all_reaped=exit_status["all_reaped"],
                hashes={f:digest((folder/f).read_bytes()) for f in files})


def crosscheck(a,b):
    """Compare received measurements and outputs, without inferring asynchronous callback order."""
    def load_run(p):
        nav=lines(p/"decisions.jsonl")
        events=defaultdict(dict)
        for row in lines(p/"native.jsonl"):
            events[row["index"]][row["event"]]=row
        return nav,events
    left,u=load_run(a)
    right,v=load_run(b)
    changes={}
    for i,(x,y) in enumerate(zip(left,right),1):
        for k in ("wire","F","registered_sha256","axis_xyz","start_twist"):
            if u[i]["input"][k]!=v[i]["input"][k]:
                changes.setdefault(k,i)
        for k in TERRAIN:
            if u[i][k]["points"]!=v[i][k]["points"]:
                changes.setdefault(k+"_count",i)
        if x["ht_sha256"]!=y["ht_sha256"]:
            changes.setdefault("ht_cdr",i)
        if x["tare"]["goal"]!=y["tare"]["goal"]:
            changes.setdefault("adapter_goal",i)
        if x["path"]!=y["path"]:
            changes.setdefault("navigation_path",i)
        if i%5==0 and u[i]["way_point"]["xyz"]!=v[i]["way_point"]["xyz"]:
            changes.setdefault("native_waypoint",i)
    return dict(left=a.name,right=b.name,compared=min(len(left),len(right)),
                first_difference=dict(sorted(changes.items())),
                initial_extended_point_counts=[x[1]["terrain_map_ext"]["points"] for x in (u,v)])


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("folders",nargs="+",type=Path)
    folders=parser.parse_args().folders
    runs=[audit(path) for path in folders]
    print(json.dumps(dict(scope="Historical observation streams. No motion issued, no execution feedback or causal coverage comparison.",
                          native_sha256=NATIVE,runs=runs,
                          comparisons=[crosscheck(folders[0],p) for p in folders[1:]]),allow_nan=False,indent=2))
