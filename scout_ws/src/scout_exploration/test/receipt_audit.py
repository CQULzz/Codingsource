"""Second, read-only check using archived controller receipts, not simulator summaries.

A complete line in the trajectory is one entity pose and its *previous* source
verdict. Exact integer quadrature and control expansion are independent of the
online policy and the comparison script. No ROS modules are imported.
"""
import argparse
from collections import Counter
from fractions import Fraction
from hashlib import sha256
from itertools import combinations
import json
from math import atan2, copysign, cos, dist, hypot, remainder, sin, tau
from pathlib import Path
from statistics import median

if __package__:
    from .compare_closed_loop import check, near, retrace
else:
    from compare_closed_loop import check, near, retrace


TICK = 100_000_000
V = ((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
     (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
A = [atan2(y,x) for x,y in V]
POLICIES = ("rate_path_ticks","approx_path_ticks","pair_path_ticks")
MESH = "0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b"


def digest(obj):
    return sha256(json.dumps(obj,sort_keys=True,allow_nan=False,separators=(",",":")).encode()).hexdigest()


def complete_lines(path):
    with path.open("rb") as rows:
        for raw in rows:
            if raw.endswith(b"\n"):
                yield json.loads(raw)


def controls(start,word,ingress=()):
    """Simulate a list of signed per-tick displacements and pivots, including ACK."""
    def part(d,w):
        check(abs(d)<1.e-7 or abs(w)<1.e-7,"mixed control atom")
        while abs(d)>1.e-5 or abs(w)>1.e-6:
            ds = copysign(min(abs(d),.06),d)
            da = copysign(min(abs(w),.12),w)
            yield ds,da
            d,w = d-ds,w-da
    cmds = []
    for p,q in zip(ingress,ingress[1:]):
        dx,dy = q[0]-p[0],q[1]-p[1]
        check(abs(dx*sin(p[2])-dy*cos(p[2]))<1.e-7, "lateral ingress")
        cmds.extend(part(dx*cos(p[2])+dy*sin(p[2]),remainder(q[2]-p[2],tau)))
    x,y,h,g = start
    for c in word:
        check(c in "FR+-","unknown atom")
        if c in "FR":
            dx,dy = V[h]
            g = 1 if c == "F" else -1
            x += g*dx
            y += g*dy
            cmds.extend(part(g*hypot(dx,dy)/25,0.))
        else:
            new = (h+(1 if c=="+" else -1))%16
            cmds.extend(part(0.,remainder(A[new]-A[h],tau)))
            h = new
    cmds.append((0.,0.))
    return [x,y,h,g],cmds


def decision(x,policy):
    c = x["exploration_choice"]
    a = c["route_audit"]
    m = a["menu"]
    check(m["budget_ns"] == 150*TICK and c["policy"] == policy and a["scope"] == "with_ingress"
          and m["root"] == x["grid_root"] and digest(m) == a["menu_sha256"]
          and m["bootstrap"] == x["bootstrap"] and len(m["ports"])<=8
          and x["exploration_candidates"] == len(m["first"]) <= len(m["ports"])
          and a["proposal_scope"]=="common_fixed" and x["decision_status"]=="selected"
          and x["status"]=="verified" and x["ok"] and all(c[k]==z for k,z in a["ranking"][policy].items()),
          "unbound choice")
    rows = m["first"]
    proposals = m["proposed"]
    ports = Counter(tuple(v[:2]) for v in m["ports"])
    check(len(ports)<=4 and max(ports.values())<=2 and len(set(map(tuple,m["ports"])))==len(m["ports"])
          and len({tuple(r[0][:3]) for r in rows})==len(rows)
          and all([*r[0][:3],None] in m["ports"] for r in rows), "wrong port allocation")
    root = m["root"]
    check(m["ingress"] and near(m["ingress"][0],x["measured_pose"])
          and near(m["ingress"][-1],(root[0]/25,root[1]/25,A[root[2]]))
          and len(controls(root,"",m["ingress"])[1])-1==a["ingress_ticks"],"wrong entrance")
    check(len(proposals) == min(m["proposal_count"],6)
          and len(proposals) == len({(i,tuple(v)) for i,v in proposals})
          and all(0<=i<len(rows) and v in m["ports"] and dist(rows[i][0][:2],v[:2])>8
                  for i,v in proposals)
          and (not m["bootstrap"] or not proposals), "bad fixed proposals")
    check(x["continuation_trials"] == (len(proposals) if policy==POLICIES[2] else 0)
          and a["attempted_pairs"] == (len(proposals) if policy!=POLICIES[0] else 0)
          and 0 <= a["verified_in_budget"] <= x["verified_continuations"] <= x["continuation_trials"],
          "unequal search allocation")
    singles,commands = [],[]
    for i,(end,w,margin,n,gain) in enumerate(rows):
        u,steps = controls(m["root"],w,m["ingress"])
        check(end == u and len(steps) == n and any(k in w for k in "FR"),"invalid first word")
        commands.append(steps)
        if gain and n<=150:
            singles.append([i,None,n,gain,None])
    def sort_key(row):
        i,v,ticks,gain,word = row
        end,w,margin,n,g = rows[i]
        check(0<ticks<=150 and gain>0, "invalid ranked row")
        if v:
            check([i,v] in proposals and policy!=POLICIES[0] and gain>=g,"unoffered successor")
            z,second = controls(end,word)
            check(z[:3] == v[:3] and len(second)+n == ticks, "bad successor pose or ticks")
        return (-Fraction(gain,ticks),n,-margin,end,bool(v),proposals.index([i,v]) if v else i)
    ranked = a["ordered"]
    singles.sort(key=sort_key)
    check(ranked and sorted(ranked,key=sort_key) == ranked and [r for r in ranked if not r[1]] == singles
          and len({(r[0],tuple(r[1] or [])) for r in ranked}) == len(ranked),
          "ranking or single menu differs")
    single = a["ranking"][POLICIES[0]]
    check((not singles and single is None) or (singles and single and
          singles[0][:4]==[single["index"],None,single["control_ticks"],single["predicted_union"]]
          and rows[single["index"]][0]==single["end"]),"single winner mismatch")
    failed = [f for f in a["failures"] if f["start"]!=root]
    rejected = {(tuple(f["start"]),tuple(f["goal"])):f["status"] for f in failed}
    offered = {(tuple(rows[j][0]),tuple(p)) for j,p in proposals}
    ranked_pairs = [r for r in ranked if r[1]]
    check(len(rejected)==len(failed)==x["continuation_trials"]-x["verified_continuations"]
          and rejected.keys()<=offered
          and all((tuple(rows[r[0]][0]),tuple(r[1])) not in rejected for r in ranked_pairs),
          "unmatched successor failure")
    generated = (a["attempted_pairs"]-a["approximate_missing"] if policy==POLICIES[1]
                 else x["verified_continuations"])
    check(a["routes"]==len(rows)+generated and len(ranked_pairs)<=generated
          and (policy!=POLICIES[2] or len(ranked_pairs)<=a["verified_in_budget"]),
          "unmatched generated or ranked routes")
    i,v,ticks,gain,word = ranked[0]
    end,first,_,n,g = rows[i]
    check(c["index"] == i and end == c["end"] and x["word"] == x["ingress"]+first
          and v == c["next_goal"] and gain == c["predicted_union"] and g == c["gain"]
          and ticks*TICK == c["total_ns"] and n*TICK == c["ns"] and
          abs(c["score"]-10*gain/ticks)<1.e-9 and
          near(x["target"],(end[0]/25,end[1]/25,A[end[2]])), "wrong dispatch")
    kind = ("verified" if policy==POLICIES[2] else "approximate_word") if v else "none"
    check(c["continuation"] == kind and c.get("next_word") == (word if kind=="verified" else None),
          "wrong continuation type")
    return dict(version=x["version"],decision_id=x["decision_id"],start=x["measured_pose"],
                end=end,first_word=x["word"],first_ticks=n,predicted_ticks=ticks,predicted_union=gain,
                next_goal=v,kind=kind,bootstrap=m["bootstrap"],proposals=len(proposals),
                candidates=len(rows),verified=x["verified_continuations"],searches=x["continuation_trials"],
                in_budget=a["verified_in_budget"],planner_ms=x["planner_ms"],scoring_ms=a["scoring_ms"],
                evidence=a["evidence_sha256"],menu=a["menu_sha256"],single_order=digest(singles),
                first_failures=digest([f for f in a["failures"] if f["start"]==root]),
                single_end=rows[singles[0][0]][0] if singles else None,
                ranked_pairs=len(ranked_pairs),best_pair=ranked_pairs[0] if ranked_pairs else None,
                best_single=singles[0] if singles else None,generated_pairs=generated,
                successor_failures=dict(Counter(rejected.values())),
                checked_steps=0,arrived=None,successor_realized=None),commands[i]


def longest(indices):
    best = (0,None,None)
    prev = None
    for i in indices:
        if prev is None or i!=prev+1:
            start=i
        if i-start+1 > best[0]:
            best=(i-start+1,start,i)
        prev=i
    return best


def exit_tick(track,a,b):
    for i,p in enumerate(track,1):
        x,y,r=p["odom_xyyaw"]
        along=abs(x*cos(r)+y*sin(r))
        across=abs(x*sin(r)-y*cos(r))
        if hypot(max(0.,along-a),max(0.,across-b))>3.+1.e-9:
            return i
    return None


def audit_arm(trial,policy,build,launch):
    folder = trial/policy
    trace = folder/"feedback/trajectory.jsonl"
    track = list(complete_lines(trace))
    check(1<len(track)<=390 and near(track[0]["odom_xyyaw"],[0,0,0]) and
          track[0]["source_status"] is None, "start or entity budget")
    check(json.loads((folder/"build.json").read_text()) == dict(build,policy=policy),"different build")
    cmd = json.loads((folder/"cmd.json").read_text())
    check(cmd[:-1]==launch+["policy:="+policy] and cmd[-1].startswith("record:=")
          and Path(cmd[-1][8:]).parts[-2:]==(policy,"audit.jsonl"),"changed recipe")
    observed = {}
    for event in complete_lines(folder/"audit.jsonl"):
        check(event["topic"]!="goal_pose","external goal")
        if event["topic"]=="navigation_status":
            x = event["result"]
            check(x["version"] not in observed,"duplicate status")
            observed[x["version"]] = x
    nav,choices,active,expected = [],[],None,[]
    missing,steps,violations,refused,feedback = [],0,[],[],{}
    for v,(q,p) in enumerate(zip(track,track[1:]),1):
        x = p["source_status"]
        check(x and v == p["source_version"] == x["version"] and
              q["stamp_ns"] == p["nav_ack_ns"] == x["map_ns"] == x["plan_ns"] == x["stamp_ns"] == v*TICK
              and p["stamp_ns"] == (v+1)*TICK and x["search_profile"]=="baseline",f"unpaired source v{v}")
        if v in observed:
            check(observed[v] == x,f"observer disagrees v{v}")
        else:
            missing.append(v)
        check(near(q["odom_xyyaw"],x["measured_pose"]) and near(q["odom_xyyaw"],[q["x"],q["y"],q["yaw"]])
              and near(p["odom_xyyaw"],[p["x"],p["y"],p["yaw"]]),"pose mismatch")
        check(abs(x["measured_m2"]-x["measured_cells"]/625)<1.e-8
              and (not nav or nav[-1]["measured_cells"]<=x["measured_cells"]),"coverage mismatch")
        ds,da = p["signed_m"],p["turn_rad"]
        check(near([q["x"]+ds*cos(q["yaw"]),q["y"]+ds*sin(q["yaw"]),q["yaw"]+da],p["odom_xyyaw"]),
              f"wrong displacement v{v}")
        if x.get("executed_support_cells") is None or any(
                x["executed_"+s+"_cells"] for s in ("unsupported","hard","expired_prior")):
            violations.append(v)
        nav.append(x)
        if x.get("last_feedback"):
            f=x["last_feedback"]
            check(feedback.setdefault(f["decision_id"],f)==f,"conflicting terminal feedback")
        if not x["ok"]:
            check(not (ds or da),"movement on rejected route")
            refused.append([v,x["status"],x.get("decision_causes")])
            active=None
            continue
        if x["version"] == x.get("decision_version"):
            item,expected = decision(x,policy)
            if choices and choices[-1]["arrived"] and choices[-1]["next_goal"]:
                choices[-1]["successor_realized"] = choices[-1]["next_goal"][:3] == item["end"][:3]
            choices.append(item)
            active=item
        check(active and p["source_plan_ns"]==v*TICK and x["decision_id"]==active["decision_id"]
              and x["decision_version"]==active["version"],"motion not owned by fresh decision")
        j = v-active["version"]
        check(j<len(expected) and dist([ds,da],expected[j])<1.e-7,f"tick model mismatch v{v}")
        check((p["state"]=="reached") == (j+1==len(expected)), f"mistimed arrival v{v}")
        steps += 1
        active["checked_steps"] += 1
        if p["state"]=="reached":
            check(near(p["odom_xyyaw"],x["target"]),"off-target receipt")
            active["arrived"] = v+1
            active=None
    cells = [x["measured_cells"] for x in nav]
    total = sum(a+b for a,b in zip(cells,cells[1:]))
    complete = len(track)==390 and all((folder/p).is_file() for p in ("sweep.json","result.json"))
    sweep,elapsed = None,None
    if complete:
        raw = sha256(trace.read_bytes()).hexdigest()
        sweep = json.loads((folder/"sweep.json").read_text())
        end = json.loads((folder/"result.json").read_text())
        check(sweep["poses"]==390 and sweep["trajectory_sha256"]==raw and end["reason"]=="entity_budget"
              and sweep["mesh_sha256"]==MESH and end["entity_frames_at_stop"]==390
              and end["rc"]==0,"incomplete run")
        elapsed = end["elapsed_wall_s"]
    check(len(set(r["decision_id"] for r in choices))==len(choices),"duplicate decision")
    for r in choices:
        f=feedback.get(r["decision_id"])
        if r["arrived"]:
            check(r["checked_steps"]==r["first_ticks"] and (not f or f["outcome"]=="reached"),
                  "arrival or feedback mismatch")
            r["outcome"]="reached"
        else:
            check(r["checked_steps"]<r["first_ticks"],"unrecorded arrival")
            if f and f["outcome"]!="reached":
                r["outcome"]=f["outcome"]
            elif active is r:
                r["outcome"]="censored" if complete else "in_progress"
            else:
                r["outcome"]="unconfirmed"
    flat=[v for v,(x,y) in enumerate(zip(cells,cells[1:]),2) if x==y]
    idle=[v for v,p in enumerate(track[1:],2) if not (p["signed_m"] or p["turn_rad"])]
    still=[v for v,p in enumerate(track[1:],2) if not p["signed_m"]]
    report = dict(complete=complete,entity_ticks=len(track),nav_receipts=len(nav),missing_observer=missing,
                  first_cells=cells[0],last_cells=cells[-1],last_m2=cells[-1]/625,
                  twice_cell_sum=total,auc_m2s=total/12500,primary_final=bool(complete and sweep["ok"]),
                  verified_controls=steps,refusals=refused,executed_warnings=violations,
                  last_executed_sweep_frame=len(nav),zero_gain_ticks=len(flat),
                  longest_no_growth=longest(flat),longest_idle=longest(idle),longest_no_translation=longest(still),
                  pivot_ticks=len(still)-len(idle),feedback=list(feedback.values()),
                  first_outside_prior=[exit_tick(track,a,b) for a,b in ((0,0),(.465,.35),(.485,.37))],
                  withdrawn_edges=sum(x["changes"].get("withdrawn",0) for x in nav),
                  outcomes=dict(Counter(x["outcome"] for x in choices)),
                  total_distance_m=sum(abs(q["signed_m"]) for q in track),
                  reverse_m=sum(max(0.,-q["signed_m"]) for q in track),
                  retraced_m=round(sum(retrace(track)),9),rotation_rad=sum(abs(q["turn_rad"]) for q in track),
                  states=dict(Counter(q["state"] for q in track)),decisions=choices,
                  median_planner_ms=median(x["planner_ms"] for x in choices) if choices else None,
                  decision_searches=sum(x["searches"] for x in choices),wall_s=elapsed,
                  sweep_ok=sweep["ok"] if sweep else None,mesh=sweep["mesh_sha256"] if sweep else None,
                  trajectory_sha256=raw if complete else None)
    return report,nav,track


def contrast(a,b):
    ra,na,ta = a
    rb,nb,tb = b
    def first(rows,other,keys):
        return next((i for i,(x,y) in enumerate(zip(rows,other),1)
                     if any(x.get(k)!=y.get(k) for k in keys)),None)
    fork = first(na,nb,("word","target"))
    stop = fork or min(len(na),len(nb))
    obs = first(ta,tb,("cloud_sha256","odom_xyyaw"))
    motion = first(ta,tb,("signed_m","turn_rad"))
    state = first(ta,tb,("state",))
    hist = first(na,nb,("grid_root","measured_pose","veto","scored","sites","measured_cells",
                        "last_feedback","decision_version","decision_status","observed_cells",
                        "direct","prior_cells","exploration_candidates"))
    def prefix(r):
        return {x["version"]:(x["evidence"],x["menu"],x["single_order"],x["first_failures"]) for x in r["decisions"]
                if x["version"]<=stop}
    left,right = prefix(ra),prefix(rb)
    common = bool(left and left==right and (not fork or fork in left)
                  and all(z is None or z>stop for z in (obs,hist,motion,state))
                  and all(u[0]>stop for r in (ra,rb) for u in r["refusals"]))
    result = dict(through=stop,common_input=common,common_selection_versions=list(left) if common else None,
                  first_dispatch_fork=fork,first_observation_change=obs,first_history_change=hist,
                  first_changed_control_entity=motion,first_changed_control_source=motion-1 if motion else None,
                  first_state_change=state,first_xy_change=first(ta,tb,("x","y")),first_yaw_change=first(ta,tb,("yaw",)),
                  first_pose_change=first(ta,tb,("odom_xyyaw",)),first_cloud_change=first(ta,tb,("cloud_sha256",)),
                  first_measured_change=first(na,nb,("measured_cells",)),both_complete=ra["complete"] and rb["complete"])
    if result["both_complete"]:
        check(ra["mesh"]==rb["mesh"],"different mesh")
        result["delta"] = {k:round(ra[k]-rb[k],7) for k in
                           ("auc_m2s","last_m2","reverse_m","retraced_m","rotation_rad","total_distance_m")}
    return result


def paired_proposals(checked,geometric,comparison):
    """Match attempts only at selections with a verified common prefix.

    A missing row is not necessarily a search failure. The fixed 150-tick
    filter and the nonzero-gain requirement are applied after generation.
    """
    if not comparison["common_input"]:
        return None
    rows=[]
    for v in comparison["common_selection_versions"]:
        left,right=[run[1][v-1]["exploration_choice"]["route_audit"] for run in (checked,geometric)]
        menu=left["menu"]
        check(menu==right["menu"],"different proposal menus")
        for i,goal in menu["proposed"]:
            start,_,_,_,gain=menu["first"][i]
            def lookup(a):
                return next((r for r in a["ordered"] if r[:2]==[i,goal]),None)
            p,q=lookup(left),lookup(right)
            f=next((x for x in left["failures"] if x["start"]==start and x["goal"]==goal),None)
            # A positive first-leg union guarantees a positive pair union.
            # Unpublished over-horizon words and failed searches stay distinct.
            verified=("ranked" if p else f["status"] if f else
                      "verified_over_horizon" if gain else "verified_unranked")
            approx=("ranked" if q else "over_horizon" if gain and not right["approximate_missing"]
                    else "unranked_or_missing")
            if p and q and p[4]==q[4]:
                check(p==q,"same path priced differently")
            rows.append(dict(version=v,first_index=i,start=start,goal=goal,approximation=approx,
                             verification=verified,causes=f.get("causes") if f else None,
                             approximate_ticks_gain=q[2:4] if q else None,
                             verified_ticks_gain=p[2:4] if p else None,
                             same_word=(p[4]==q[4]) if p and q else None))
    return dict(attempts=len(rows),by_outcome=dict(Counter(
                r["approximation"]+" / "+r["verification"] for r in rows)),
                same_word=sum(r["same_word"] is True for r in rows),
                different_word=sum(r["same_word"] is False for r in rows),rows=rows)


def audit(study,trial):
    pre = json.loads((trial/"preflight.json").read_text())
    recipe = json.loads((study/"study.json").read_text())
    check(json.loads((study/"checked.json").read_text()) == pre and pre["study_sha256"] ==
          sha256((study/"study.json").read_bytes()).hexdigest() and
          pre["sources_manifest_sha256"]==recipe["sources_manifest_sha256"] and
          recipe["protocol"]["order"]==list(POLICIES) and pre["frame_budget"]==390 and
          pre["sim_tick_ns"]==TICK,"wrong preregistration")
    arms = {}
    for p in POLICIES:
        trace = trial/p/"feedback/trajectory.jsonl"
        if trace.exists() and trace.stat().st_size and sum(1 for _ in complete_lines(trace))>1:
            arms[p] = audit_arm(trial,p,pre,recipe["protocol"]["launch"])
    comparisons={a+" minus "+b:contrast(arms[a],arms[b]) for a,b in combinations(reversed(arms),2)}
    key=POLICIES[2]+" minus "+POLICIES[1]
    matched=paired_proposals(arms[POLICIES[2]],arms[POLICIES[1]],comparisons[key]) if key in comparisons else None
    return dict(study_sha256=pre["study_sha256"],trial=trial.name,arms={k:v[0] for k,v in arms.items()},
                comparisons=comparisons,paired_proposals=matched)


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("study",type=Path)
    cli.add_argument("trial",type=Path)
    args = cli.parse_args()
    print(json.dumps(audit(args.study,args.trial),indent=2,allow_nan=False))
