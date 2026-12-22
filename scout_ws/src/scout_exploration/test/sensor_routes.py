"""Read the closed Indoor sensor01 archive only. No planner, simulator or ROS context.

The source v authorizes the motion read back at entity v+1. Each recorded Path
is checked at v. Frozen route checks on subsequent maps never authorize motion.
"""
from collections import Counter
from hashlib import sha256
from math import cos, dist, remainder, sin, tau
from pathlib import Path
import json
import sys
from zipfile import ZipFile

WS = Path(__file__).resolve().parents[3]
REF = WS/"evidence/sim/indoor_door_probe01"
RUN = Path("/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01")
FREEZE = WS/"evidence/sim/door_sensor_f1d110d/frozen.json"
SRC = WS/"build/clean_f1d110d/source"
MENU = WS/"evidence/navigation/probe01_alternatives_full.jsonl"
sys.path.insert(0,str(SRC/"src/scout_navigation"))
from scout_navigation import Mission, lattice as T
from scout_navigation.engine import check_motion, ingress, quantize, swept_cells
from scout_navigation.motion import advance, centre, geometry, measured_sweep, template
from scout_navigation.storage import SIZE, record_footprint, update_undriven
from scout_navigation.terrain import world
from probe_receipts import (TICK, digest, lines, load, packet, require, same, sample, stamp_ns, xytheta)
from nav_msgs.msg import Path as PathMsg
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

ARCHIVE = "36eb6d2fb82d43a531f7a307e2d42062c9945e068035cf7f8a855bead7615946"
WIRE = "5a76711092598e65285e7f9476f205b1cf42a57acab79c2e66824c0e2576cbc5"
BASE = "f1d110d0cdf66c61498789b50f19f1c897f96b7c"
LABELS = ("A719","B719","B721")


def provenance():
    frozen = load(FREEZE)
    installed = load(RUN/"installed.json")
    require(frozen["commit"]==installed["commit"]==BASE and digest(FREEZE)==installed["frozen_sha256"]
            and Path(frozen["source"])==SRC and Path(sys.modules["scout_navigation"].__file__).is_relative_to(SRC),
            "wrong sensor snapshot")
    sources = load(RUN/"sources.json")
    old = load(REF/"sources.json")
    for name,h in sources.items():
        if name.startswith(("src/scout_navigation/","src/scout_sim/")):
            require(digest(SRC/name)==h==frozen["source_sha256"][name],name)
    fixed = ("motion","storage","lattice","terrain","messages","prior","probe")
    for name in fixed:
        k = f"src/scout_navigation/scout_navigation/{name}.py"
        require(sources[k]==old[k],"gate model changed")
    require(sources["src/scout_sim/scripts/execute_path.py"]==old["src/scout_sim/scripts/execute_path.py"],
            "different executor")
    idx,previous = (load(r/"rejection_cdr.json") for r in (RUN,REF))
    h,prior = (load(r/"history.json") for r in (RUN,REF))
    hashes = {}
    for name,value in h["sha256"].items():
        hashes[name] = digest(RUN/name)
        require(hashes[name]==value,"unbound "+name)
    for name in ("rejection_cdr.json","trajectory.jsonl"):
        require(digest(REF/name)==prior["sha256"][name],"reference changed")
    for name in ("wire.zip","wire_index.json","sources.json","installed.json","sweep.json","cmd.json"):
        hashes[name] = digest(RUN/name)
    require(hashes["wire.zip"]==WIRE==load(RUN/"wire.json")["sha256"]
            and hashes["wire_index.json"]==load(RUN/"wire_review.json")["index_sha256"]
            and idx["sha256"]==hashes["rejection_cdr.zip"]==ARCHIVE,"capture identity")
    require(h["continuous_pairs"]==idx["count"]==783 and h["entities"]==784 and
            idx["tick_ns"]==TICK and not h["archive_loss"],"capture horizon")
    raw,ref = (lines(r/"trajectory.jsonl") for r in (RUN,REF))
    receipt = lines(RUN/"receipts.jsonl")
    observer = [e for e in lines(RUN/"audit.jsonl") if e["topic"]=="navigation_status"]
    require(len(raw)==784 and len(receipt)==783 and [x["result"] for x in receipt]==[x["result"] for x in observer]
            and raw[0]["source_status"] is None,"incomplete receipts")
    for v,(q,p,row) in enumerate(zip(raw,raw[1:],receipt),1):
        x = p["source_status"]
        require(x==row["result"] and p["source_version"]==x["version"]==v
                and q["stamp_ns"]==x["stamp_ns"]==x["map_ns"]==x["plan_ns"]==
                p["source_plan_ns"]==p["nav_ack_ns"]==v*TICK and p["stamp_ns"]==(v+1)*TICK,
                f"incorrect receipt at {v}")
        a,b,yaw = q["odom_xyyaw"]
        d,w = p["signed_m"],p["turn_rad"]
        require(same(q["odom_xyyaw"],x["measured_pose"]) and same(p["odom_xyyaw"],(p["x"],p["y"],p["yaw"]))
                and same(p["odom_xyyaw"],(a+d*cos(yaw),b+d*sin(yaw),yaw+w))
                and not (d and w) and abs(d)<=.0600001 and abs(w)<=.1200001
                and (x["ok"] or (not(d or w or x["path_poses"] or x["word"]) and p["state"]=="stopped")),
                f"unexpected movement at {v}")
    command,prev = (load(r/"cmd.json") for r in (RUN,REF))
    require(command[:-2]==prev[:-2] and command[-2]=="prefix_profile:=sensor"
            and prev[-2]=="prefix_profile:=probe","different task")
    def first(seq):
        return next((v for v,a,b in seq if a!=b),None)
    changes = {topic:first((v,*[k["frames"][str(v*TICK)][topic]["sha256"] for k in (idx,previous)])
                           for v in range(1,len(raw))) for topic in ("/scout/ht","/scout/odom")}
    for key in ("cloud_sha256","odom_xyyaw","signed_m","turn_rad"):
        changes["entity."+key] = first((v,p[key],q[key]) for v,(p,q) in enumerate(zip(raw,ref),1))
    for key in ("word","prefix_source","intermediate_target","measured_cells","measured_pose","ok"):
        changes["source."+key] = first((v,p["source_status"][key],q["source_status"][key])
                                        for v,(p,q) in enumerate(zip(raw[1:],ref[1:]),1))
    require(changes["source.word"]==changes["source.prefix_source"]==721 and
            changes["/scout/ht"]==changes["/scout/odom"]==changes["entity.cloud_sha256"]==
            changes["entity.odom_xyyaw"]==changes["entity.signed_m"]==changes["entity.turn_rad"]==726,
            "different common prefix")
    summary = load(RUN/"sweep.json")
    require(summary["ok"] and summary["trajectory_sha256"]==hashes["trajectory.jsonl"]
            and summary["poses"]==len(raw) and abs(summary["distance_m"]-sum(abs(p["signed_m"]) for p in raw))<1e-7
            and abs(summary["absolute_turn_rad"]-sum(abs(p["turn_rad"]) for p in raw))<1e-7,
            "sweep or movement totals changed")
    return idx,raw,dict(commit=BASE,hashes=hashes,frozen_sha256=digest(FREEZE),
            same_simulator_binary=frozen["same_binary"],reference=REF.name,
            reference_cdr_sha256=previous["sha256"],first_differences=changes,
            first_different_control_source=changes["entity.signed_m"]-1,
            source_725_controls=[[p[725]["signed_m"],p[725]["turn_rad"]] for p in (ref,raw)])


def wire(track):
    """Verify every raw status and path stamp. Keep only the diagnostic interval."""
    index = load(RUN/"wire_index.json")
    require(len(index)==len(track)-1,"incomplete wire index")
    paths = {}
    with ZipFile(RUN/"wire.zip") as z:
        for v,p in enumerate(track[1:],1):
            row = index[str(v*TICK)]
            def decode(topic,cls):
                buf = z.read(row[topic]["name"])
                require(sha256(buf).hexdigest()==row[topic]["sha256"],"wire mismatch")
                return deserialize_message(buf,cls)
            x = p["source_status"]
            require(json.loads(decode("navigation_status",String).data)==x,"wire differs from accepted verdict")
            msg = decode("path",PathMsg)
            require(stamp_ns(msg.header)==v*TICK and msg.header.frame_id=="map"
                    and all(q.header.frame_id=="map" and stamp_ns(q.header)==v*TICK for q in msg.poses)
                    and len(msg.poses)==x["path_poses"] and bool(msg.poses)==x["ok"],f"path header v{v}")
            if v<719:
                continue
            poses = [xytheta(q.pose) for q in msg.poses]
            if poses:
                require(same(poses[0],x["measured_pose"]) and same(poses[-1],x["planned_end"])
                        and len(poses)==len(x["word"])+1 and
                        abs(sum(dist(u[:2],w[:2]) for u,w in zip(poses,poses[1:]))-x["path_m"])<=5.01e-6,
                        "wrong route endpoints or length")
            paths[v] = poses
    return paths


def geometry_check(m,cells,gates):
    """Separate physical support, hard/quality veto, direct scores and historical gates."""
    missing = cells-m.layer.support
    veto = missing & m.veto
    reason,key,margin = m.layer.gates(sorted(gates))
    if missing:
        reason,key,margin = ("obstacle" if veto else "unknown"),min(veto or missing),None
    return dict(ok=reason=="ok",reason=reason,key=key,margin=margin,required=len(cells),
                unsupported=len(missing),veto=len(veto),hard=len(cells & m.hard),
                prior_only=sum(c not in m.direct and c in m.prior and c not in m.veto for c in cells),
                gates=len(gates),unscored=sum(g[:2] not in m.scores for g in gates))


def accumulate(cells,gates,pose,action):
    body,keys = geometry((0.,0.),(*pose[:3],0),action)
    cells.update(body)
    cells.update(k[:2] for k in keys)
    cells.update(centre(k) for k in keys)
    gates.update(keys)


def authority(m,x,points,p):
    """Bind both the full wire Path and the exact physical substep to its source map."""
    d,w = p["signed_m"],p["turn_rad"]
    if not x["ok"]:
        require(not points and x["status"]=="no_verified_prefix" and not x["directional_gates"]
                and not x["swept_support_cells"] and not x.get("prefix_source"),"nonempty refusal")
        return None
    gates = set()
    body = swept_cells(points,x["word"],gates)
    cells = body | {g[:2] for g in gates} | {centre(g) for g in gates}
    check = geometry_check(m,cells,gates)
    require(check["ok"] and len(body)==x["swept_support_cells"]==x["swept_measured_cells"]
            and not (check["prior_only"] or check["unscored"] or x["prior_gates"])
            and len(gates)==x["directional_gates"]==x["scored_gates"]
            and abs(check["margin"]-x["gate_margin"])<1.e-8,"wire route check mismatch")
    # The executor skips any already-satisfied sub-microradian pivot.
    i = next(j for j,q in enumerate(points[1:],1) if not same(points[0],q))
    a,b = points[0],points[i]
    step = (b[0]-a[0])*cos(a[2])+(b[1]-a[1])*sin(a[2])
    yaw = remainder(b[2]-a[2],tau)
    expected = max(-.06,min(.06,step)), max(-.12,min(.12,yaw))
    require(dist(expected,(d,w))<1e-7 and p["state"]=="tracking","unexpected controller step")
    edge = check_motion(m.layer,tuple(x["measured_pose"]),(d,w))
    return dict(word=x["word"],skipped=i-1,action=x["word"][i-1],path_m=x["path_m"],
                sweep_cells=len(body),gates=len(gates),margin=check["margin"],substep=edge)


def bridge_check(m,pose,actions,goal):
    min_margin = 1.
    for i,action in enumerate([*actions,(0.,0.)]):
        why,key,gap = check_motion(m.layer,pose,action)
        if why!="ok":
            return dict(ok=False,index=i,reason=why,key=key,at=pose)
        pose = advance(pose,action)
        min_margin = min(min_margin,gap)
    require(same(pose,goal),"continuous bridge misses actual pose")
    return dict(ok=True,margin=min_margin,end=pose)


def freeze(m,menu,x,alt,kind,points):
    """Only the named issue frame supplies the route. Do not use later poses for admission."""
    measured = tuple(x["measured_pose"])
    bridge,_ = ingress(m.layer,measured)
    require(menu["version"]==m.version and list(measured)==menu["measured"] and bridge
            and list(bridge["root"])==menu["root"] and bridge["word"]==menu["ingress"],"chart mismatch")
    root,end = bridge["root"],tuple(alt["end"])
    word = alt["word"]
    undo = T.invert(word)
    f,b = m.layer.replay(root,word,audit=True),m.layer.replay(end,undo,audit=True)
    require(f["ok"] and b["ok"] and f["end"]==end and b["end"][:3]==root[:3] and
            not (f["prior_checks"] or b["prior_checks"]) and abs(f["margin"]-alt["direct_margin"])<1e-9
            and abs(b["margin"]-alt["return_margin"])<1e-9,"frozen word mismatch")
    actions = tuple(bridge["actions"])
    inverse = tuple((-ds,-da) for ds,da in reversed(actions))
    front = bridge_check(m,measured,actions,world(root))
    back = bridge_check(m,(*world(root),b["end"][3]),inverse,measured)
    require(front["ok"] and back["ok"],"unverified bridge")
    vx,vy = end[:2]
    unseen = bool(m.tiles[vx//SIZE,vy//SIZE]["undriven"][vy%SIZE,vx%SIZE])
    why,reader,_ = m.layer.check(end,word[-1])
    require(why=="no_score" and list(reader)==alt["missing_reader"] and unseen==alt["undriven"],
            "different boundary or body history")
    issued = kind!="B719"
    if issued:
        proof = x["probe_proof"]
        require(proof["version"]==m.version and list(end)==proof["end"] and list(root)==proof["root"]
                and list(reader)==proof["missing_reader"] and proof["return_word"]==undo
                and list(b["end"])==proof["return_end"] and proof["ingress_word"]==bridge["word"]==x["ingress"]
                and x["word"]==bridge["word"]+word and x["prefix_source"] in ("direction_probe","sensor_probe")
                and proof["inverse_ingress"]==[list(a) for a in inverse] and same(proof["return_pose"],back["end"])
                and x["status"]=="verified_prefix" and not x["revalidated"],"not the approved probe")
        if kind=="B721":
            require(abs(min(front["margin"],f["margin"])-proof["measured_approach_margin"])<1e-9 and
                    abs(min(back["margin"],b["margin"])-proof["measured_return_margin"])<1e-9,"wrong bridge margin")
        decoded = list(bridge["points"])
        u = root
        for c in word:
            u = T.next_state(u,c)
            decoded.append(world(u))
        require(len(points)==len(decoded) and all(same(p,q) for p,q in zip(points,decoded)),
                "issued wire path differs from chart and ingress")
    return dict(source=m.version,kind=kind,online_issued=issued,measured=measured,root=root,end=end,
                word=word,return_word=undo,ingress=bridge["word"],ingress_actions=actions,inverse_ingress=inverse,
                ingress_check=front,return_bridge=back,forward=f,reverse=b,missing_reader=reader,
                undriven=unseen,proof=x["probe_proof"] if issued else None)


def diagnostic(m,arm):
    root,end = arm["root"],arm["end"]
    f = m.layer.replay(root,arm["word"])
    b = m.layer.replay(end,arm["return_word"])
    out = dict(forward=f,reverse=b)
    if arm["ingress_actions"]:
        out["ingress"] = bridge_check(m,arm["measured"],arm["ingress_actions"],world(root))
        out["inverse_ingress"] = bridge_check(m,(*world(root),arm["reverse"]["end"][3]),
                                               arm["inverse_ingress"],arm["measured"])
    out["both"] = all(r["ok"] for r in out.values())
    return out


def endpoint(m,p,end):
    actions = {}
    for cmd in T.CMDS:
        reason,key,gap = m.layer.check(end,cmd)
        gates = []
        for dx,dy,k,z in template(end[2],cmd)[1]:
            g = end[0]+dx,end[1]+dy,k,z
            low = m.low.get(g[:3])
            gates.append(dict(gate=g,current=sample(p,g[:3]).get("score"),low_below_065=low,
                              gate_result=m.layer.gates([g])[0]))
        cells = {(end[0]+dx,end[1]+dy) for dx,dy in template(end[2],cmd)[2]}
        actions[cmd] = dict(reason=reason,key=key,margin=gap,hard=len(cells & m.hard),veto=len(cells & m.veto),
                            unsupported=len(cells-m.layer.support),readers=gates)
    return actions


def audit():
    idx,t,meta = provenance()
    paths = wire(t)
    header,*raw_menu = lines(MENU)
    require(header["archive"]==meta["reference_cdr_sha256"],"wrong archived menu")
    menus = {q["version"]:q for q in raw_menu}
    meta["menu_sha256"] = digest(MENU)
    m,prev = None,None
    visits,arms,rows = {},{},[]
    recells,regates = set(),set()
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        for v in range(1,len(t)):
            x = t[v]["source_status"]
            p = packet(z,idx,v,t)
            pose = tuple(x["measured_pose"])
            address = (*quantize(pose[:3]),pose[3])
            if m is None:
                m = Mission("sensor-routes",address,sim_prior=True,start_xy=(0.,0.))
            m.ingest_ht(p,task=m.task,parent=m.version,root=address)
            require(m.version==v and (len(m.direct),len(m.veto),len(m.scores),len(m.measured_seen))
                    ==(x["direct"],x["veto"],x["scored"],x["measured_cells"]), f"map mismatch v{v}")
            record_footprint(visits,measured_sweep(prev,pose[:3]))
            prev = pose[:3]
            if v<719:
                continue
            require(update_undriven(m.tiles,visits)==x["untraversed_cells"],"different actual footprint")
            if v in (719,721):
                names = LABELS[:2] if v==719 else LABELS[2:]
                choices = menus[v]["all_boundary_candidates"]
                require(len(choices)==len(names),"different menu")
                for name,choice in zip(names,choices):
                    arms[name] = freeze(m,menus[v],x,choice,name,paths[v])
            if v>=721:
                step = (-t[v-1]["signed_m"],-t[v-1]["turn_rad"]) if v>721 else (0.,0.)
                if v>721:
                    require(same(advance(pose,step),t[v-2]["odom_xyyaw"]),"wrong inverse endpoint")
                accumulate(recells,regates,pose,step)
            physical = geometry_check(m,recells,regates) if v>=721 else None
            actual = authority(m,x,paths[v],t[v])
            row = dict(source=v,entity=v+1,pose=pose,after=t[v]["odom_xyyaw"],status=x["status"],
                prefix=x["prefix_source"],revalidated=x["revalidated"],action=[t[v]["signed_m"],t[v]["turn_rad"]],
                state_after=t[v]["state"],remaining_goal_m=x["remaining_goal_m"],measured_cells=x["measured_cells"],
                distance_to_B=dist(pose[:2],world(arms["B719"]["end"])[:2]),authorized=actual,
                fixed={name:diagnostic(m,arm) for name,arm in arms.items()},reverse_of_actual_prefix=physical,
                at_B=endpoint(m,p,arms["B719"]["end"]),A_low=sample(p,(32,354,6)).get("score"),
                A_latch=m.low.get((32,354,6)),A_continuation=m.layer.check(arms["A719"]["end"],"R"),
                trials=x["prefix_trials"],trial_counts=dict(Counter(a[1] for a in x["prefix_trials"])))
            rows.append(row)
    return dict(run=RUN.name,provenance=meta,matched_receipts=len(t)-1,matched_wire_paths=len(t)-1,
                frozen=arms,series=rows,summary=summary(t,rows,arms))


def summary(t,rows,arms):
    start = arms["B721"]["source"]
    goal = world(arms["B721"]["end"])
    arrival = next(i for i in range(start,len(t)+1) if same(t[i-1]["odom_xyyaw"],goal))
    assigned = [r for r in rows if r["prefix"]=="sensor_probe"]
    stops = [r for r in rows if not r["authorized"]]
    require([r["source"] for r in assigned]==list(range(start,arrival))
            and [r["source"] for r in stops]==list(range(arrival,len(t))) and len(stops)==8 and
            all(same(r["after"],goal) and r["state_after"]=="stopped" for r in stops)
            and t[arrival]["source_status"]==load(RUN/"first_rejection.json"),"inconsistent arrival or refusal")
    require(all(r["revalidated"]==(r["source"]!=start) and r["authorized"]["substep"][0]=="ok"
                for r in assigned),"unverified issued action")
    ds = [r["action"][0] for r in assigned]
    da = [r["action"][1] for r in assigned]
    check = {}
    for k in LABELS:
        seq = [r for r in rows if k in r["fixed"]]
        check[k] = dict(frames=len(seq),both=sum(r["fixed"][k]["both"] for r in seq),
                        first_failure=next((r["source"] for r in seq if not r["fixed"][k]["both"]),None))
    return dict(issued_B_source=[start,arrival-1],ticks=len(assigned),arrival_entity=arrival,
                movement_m=sum(map(abs,ds)),reverse_m=-sum(d for d in ds if d<0),
                forward_m=sum(d for d in ds if d>0),turn_rad=sum(map(abs,da)),
                straight_line_m=dist(assigned[0]["pose"][:2],goal[:2]),
                final_goal_progress_m=assigned[0]["remaining_goal_m"]-stops[0]["remaining_goal_m"],
                final_goal_remaining_m=stops[0]["remaining_goal_m"],
                completed_motion_states=dict(Counter(r["state_after"] for r in assigned)),
                first_refusal=arrival,last_refusal=stops[-1]["source"],stopped_seconds=len(stops)*TICK/1e9,
                trial_counts=dict(Counter(why for r in stops for _,why in r["trials"])),
                approved_min_gate_margin=min(r["authorized"]["margin"] for r in assigned),
                first_invalid_actual_reverse=next((r["source"] for r in rows if r["reverse_of_actual_prefix"]
                                             and not r["reverse_of_actual_prefix"]["ok"]),None),
                fixed_routes=check,return_executed_after_arrival=any(any(r["action"]) for r in stops),
                effective_B_actions=dict(Counter(r["authorized"]["action"] for r in assigned)),
                skipped_sources=[r["source"] for r in assigned if r["authorized"]["skipped"]])


if __name__=="__main__":
    print(json.dumps(audit(),allow_nan=False,separators=(",",":")))
