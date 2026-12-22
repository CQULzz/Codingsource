"""Offline Indoor probe receipts. Read CDR only, never initialize ROS or plan.

From scout_ws with Humble and the local message overlay sourced:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python3 -B src/scout_exploration/test/probe_receipts.py
"""
from collections import Counter
from hashlib import sha256
import json
from math import cos, dist, isfinite, remainder, sin, tau
from pathlib import Path
import sys
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/"src/scout_navigation"))
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scout_navigation import lattice as T
from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_navigation.motion import template

RUN = ROOT/"evidence/sim/indoor_door_probe01"
NAV = ROOT/"evidence/navigation"
TICK = 100_000_000
EPS = 1.e-7
MASKS = ("me", "v", "ph", "fresh", "ob", "hard", "expired")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    h = sha256()
    with path.open("rb") as src:
        for block in iter(lambda: src.read(1<<20), b""):
            h.update(block)
    return h.hexdigest()


def load(path):
    return json.loads(path.read_text())


def lines(path):
    with path.open() as f:
        return list(map(json.loads, f))


def same(p, q):
    return dist(p[:2], q[:2]) < EPS and abs(remainder(p[2]-q[2], tau)) < EPS


def world(u):
    return [u[0]*T.S, u[1]*T.S, T.TH[u[2]]]


def readbacks():
    track = lines(RUN/"trajectory.jsonl")
    rows = lines(RUN/"receipts.jsonl")
    require(len(rows)+1 == len(track) and track[0]["source_status"] is None, "receipt length")
    for i,(q,p,receipt) in enumerate(zip(track,track[1:],rows),1):
        x = p["source_status"]
        require(receipt==dict(topic="navigation_status",result=x), "source mismatch")
        require(i==p["source_version"]==x["version"] and
                i*TICK==q["stamp_ns"]==p["nav_ack_ns"]==p["source_plan_ns"]==
                x["stamp_ns"]==x["map_ns"]==x["plan_ns"] and p["stamp_ns"]==(i+1)*TICK,
                "unpaired command")
        d,w = p["signed_m"],p["turn_rad"]
        a,b,r = q["odom_xyyaw"]
        require(same([a,b,r],x["measured_pose"]) and
                same([a+d*cos(r),b+d*sin(r),r+w],p["odom_xyyaw"]) and
                same([p["x"],p["y"],p["yaw"]],p["odom_xyyaw"]) and
                abs(d)<=.06+EPS and abs(w)<=.12+EPS and not (d and w),"pose/action mismatch")
        if not x["ok"]:
            require(not(d or w or x["word"] or x["path_poses"]) and p["state"]=="stopped",
                    "motion or route on refusal")
    return track


def sample(packet, key):
    gx,gy,k = key
    cx,cy = (round(a/T.S)+120 for a in packet["xy"][:2])
    i,j = cx-gx,cy-gy
    if not (0<=i<241 and 0<=j<241):
        return dict(in_crop=False)
    x = {name:bool(packet[name][i,j]) for name in MASKS}
    value = float(packet["s"][k,i,j])
    score = value if isfinite(value) else None
    scored = x["v"] and x["ph"] and not x["ob"]
    require(not scored or score is not None, "missing valid direction channel")
    return dict(in_crop=True,**x,score=score,local_ge_050=score>=.5 if scored else None)


def packet(z, index, version, track):
    ns = version*TICK
    def decode(topic, cls):
        info = index["frames"][str(ns)][topic]
        raw = z.read(info["name"])
        require(len(raw)==info["bytes"] and sha256(raw).hexdigest()==info["sha256"],"bad CDR")
        msg = deserialize_message(raw, cls)
        require(stamp_ns(msg.header)==ns and msg.header.frame_id=="map","wrong frame")
        return msg
    odom = decode("/scout/odom", Odometry)
    require(odom.child_frame_id=="base_footprint" and
            same(xytheta(odom.pose.pose),track[version-1]["odom_xyyaw"]),"wrong odometry")
    return decode_grid(decode("/scout/ht", GridMap))


def atom(start,c):
    d,w = T.signed(start[2],c)
    while abs(d)>1.e-5 or abs(w)>1.e-6:
        ds,da = max(-.06,min(.06,d)),max(-.12,min(.12,w))
        yield ds,da
        d,w = d-ds,w-da


def match(track, first, start, word):
    """Check consecutive physical displacements and unrounded poses for every atom."""
    current = start
    v = first
    complete = 0
    for cmd in word:
        if not same(track[v-1]["odom_xyyaw"],world(current)):
            break
        for ds,da in atom(current,cmd):
            if v>=len(track):
                return dict(ticks=v-first,atoms=complete,end_entity=v,complete=False)
            actual = track[v]
            if not actual["source_status"]["ok"] or dist((ds,da),(actual["signed_m"],actual["turn_rad"]))>EPS:
                return dict(ticks=v-first,atoms=complete,end_entity=v,complete=False)
            v+=1
        current = T.next_state(current,cmd)
        require(same(track[v-1]["odom_xyyaw"],world(current)), "wrong executed atom endpoint")
        complete+=1
    return dict(ticks=v-first,atoms=complete,end_entity=v,complete=complete==len(word))


def inspect(track, version, index, z, offline):
    x=track[version]["source_status"]
    proof=x["probe_proof"]
    start,end,reader = proof["root"],proof["end"],proof["missing_reader"]
    word=x["word"]
    require(proof["version"]==version and x["status"]=="verified_prefix" and not x["ingress"]
            and same(world(start),track[version-1]["odom_xyyaw"]),"unexpected probe ingress")
    u=start
    for c in word:
        u=T.next_state(u,c)
    cmd=word[-1]
    require(list(u)==end and cmd in "FR" and same(world(end),x["intermediate_target"]),"bad probe geometry")
    gates=[[end[0]+a,end[1]+b,k,t] for a,b,k,t in template(end[2],cmd)[1]]
    require(reader+[50] in gates,"reader not in rejected transition")
    goal=T.next_state(end,cmd)
    split=next((j for j in range(version+1,len(track)) if not track[j]["source_status"]["revalidated"]
                or track[j]["source_status"]["prefix_source"]!="direction_probe"),len(track))
    owned=[dict(source=j,entity=j+1,ds=track[j]["signed_m"],da=track[j]["turn_rad"],
                pose=track[j]["odom_xyyaw"]) for j in range(version,split)]
    matched=match(track,version,start,word)
    require(matched["ticks"]>=len(owned),"probe approval and execution differ")
    at_pose=[j for j in range(version,len(track)+1) if same(track[j-1]["odom_xyyaw"],world(end))]
    at_xy=[j for j in range(version,len(track)+1) if dist(track[j-1]["odom_xyyaw"][:2],world(end)[:2])<EPS]
    executed=[j for j in at_pose if j<len(track) and match(track,j,end,cmd)["complete"]]
    closest=min((dist(track[j-1]["odom_xyyaw"][:2],world(end)[:2]),j)
                for j in range(version,len(track)+1))
    require(offline[0]["recorded_origin_proof"]==proof and offline[0]["archive"]==index["sha256"],
            "different navigation replay")
    nav={r["version"]:r for r in offline if r["kind"]=="observation"}
    denied=next(j for j in range(version,len(track)) if not nav[j]["original_forward"]["ok"])
    other=nav[denied]["original_forward"]["key"][:3]
    rows={}
    for j in range(version,len(track)):
        p=packet(z,index,j,track)
        a=sample(p,reader)
        b=sample(p,other)
        r=nav[j]
        require(same(r["pose"],track[j-1]["odom_xyyaw"]) and r["source"]==track[j]["source_status"]["prefix_source"]
                and a.get("score")==r["reader"]["score"], "navigation replay and local reader differ")
        rows[j]=dict(version=j,reader=a,other_score=b.get("score"),other_local_ge_050=b.get("local_ge_050"),
                     replay_reader_gate=r["reader"]["gate"][0],
                     replay_approach=r["original_forward"]["ok"],replay_return=r["original_return"]["ok"])
    first=lambda field:next((j for j,r in rows.items() if r["reader"].get(field)),None)
    valid=first("local_ge_050")
    fresh=[j for j,r in rows.items() if r["reader"].get("fresh")]
    scored=[j for j,r in rows.items() if r["reader"].get("local_ge_050") is not None]
    milestones={version,version+1,split,denied,len(track)-1,closest[1],*at_pose}
    if fresh:
        milestones.update((fresh[0],fresh[-1]))
    if valid:
        milestones.update((valid-1,valid,valid+1))
    def report(j):
        return dict(**rows[j],pose=track[j-1]["odom_xyyaw"],source=track[j]["source_status"]["prefix_source"],
                    measured_cells=track[j]["source_status"]["measured_cells"],
                    original_forward=nav[j]["original_forward"],original_return=nav[j]["original_return"])
    return dict(version=version,word=word,proof=proof,denied_continuation=dict(start=end,cmd=cmd,
                end=goal,required_gates=gates,reader=reader,reason=nav[version]["reader"]["gate"][0]),
                owned_steps=owned,first_replacement_source=split,
                geometric_prefix_even_after_replacement=matched,
                arrival_entity=at_pose[0] if at_pose else None,arrival_sample=rows.get(at_pose[0]) if at_pose else None,
                exact_xy_entities=at_xy,exact_xyyaw_entities=at_pose,nearest_xy_m=closest[0],nearest_entity=closest[1],
                same_pose_action_executed_at_sources=executed,
                action_feasibility_from_execution=True if executed else None,
                first_valid_score=next((j for j,r in rows.items() if r["reader"].get("local_ge_050") is not None),None),
                first_local_score_ge_050=valid,first_fresh_including_issue=first("fresh"),
                summary=dict(observations=len(rows),direct=sum(r["reader"].get("me",False) for r in rows.values()),
                             fresh_sources=fresh,scored=len(scored),fresh_with_valid_score=sorted(set(fresh)&set(scored)),
                             ob=sum(r["reader"].get("ob",False) for r in rows.values()),
                             hard=sum(r["reader"].get("hard",False) for r in rows.values())),
                first_approach_failure_on_navigation_replay=denied,other_reader=other,
                first_replay_return_failure=next((j for j in rows if not rows[j]["replay_return"]),None),
                milestones=[report(j) for j in sorted(milestones) if j in rows],
                columns=["source",*MASKS,"score","other_score","replay_reader_gate","replay_approach","replay_return"],
                series=[[j,*(r["reader"].get(k) for k in MASKS),r["reader"].get("score"),r["other_score"],
                         r["replay_reader_gate"],r["replay_approach"],r["replay_return"]] for j,r in rows.items()])


def audit():
    index=load(RUN/"rejection_cdr.json")
    history=load(RUN/"history.json")
    manifest=load(RUN/"sources.json")
    for name in ("messages","lattice","motion","probe","terrain","storage"):
        path=f"src/scout_navigation/scout_navigation/{name}.py"
        require(digest(ROOT/path)==manifest[path],"source changed: "+name)
    files=("trajectory.jsonl","receipts.jsonl","rejection_cdr.json","rejection_cdr.zip")
    sources={name:digest(RUN/name) for name in files}
    require(all(sources[k]==history["sha256"][k] for k in files) and
            index["sha256"]==sources["rejection_cdr.zip"],"changed capture")
    track=readbacks()
    require(len(track)-1==index["count"]==history["continuous_pairs"] and index["tick_ns"]==TICK,
            "incomplete archive")
    starts=[]; stopped=[]
    for v,p in enumerate(track[1:],1):
        x=p["source_status"]
        if x.get("prefix_source")=="direction_probe" and not x["revalidated"]:
            starts.append(v)
        if not x["ok"]:
            stopped.append(dict(source=v,result_entity=v+1,pose=p["odom_xyyaw"],status=x["status"],
                                state=p["state"],ds=p["signed_m"],da=p["turn_rad"],
                                measured_cells=x["measured_cells"],remaining_m=x["remaining_goal_m"],
                                rejected_prefixes=dict(Counter(reason for _,reason in x["prefix_trials"]))))
    require([r["source"] for r in stopped]==list(range(len(track)-len(stopped),len(track))),"non-terminal refusal")
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        probes=[]
        for v in starts:
            path=NAV/f"return_probe01_{v}_v3.jsonl"
            sources[str(path.relative_to(ROOT))]=digest(path)
            probes.append(inspect(track,v,index,z,lines(path)))
    return dict(run=RUN.name,sha256=sources,entities=len(track),acknowledgements=len(track)-1,
                scope="Physical labels use consecutive entity readbacks. Local HT is read from the original paired CDR at issue and later. No future field enters a decision.",
                limitations="A valid local score is not a new direct observation, a full motion check or a causal effect. Historical latches and hypothetical forward/return labels come only from the independently archived navigation replay. Unexecuted continuation feasibility remains unknown.",
                receipt_convention="Source v controls entity v+1. The final entity has no paired HT. Matching ignores gear history but requires exact XY and heading, signed motion and full atom duration.",
                probes=probes,terminal_refusals=stopped,stopped_seconds=len(stopped)*TICK/1e9)


if __name__=="__main__":
    print(json.dumps(audit(),ensure_ascii=False,allow_nan=False,separators=(",",":")))
