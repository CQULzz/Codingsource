"""Would a real first-leg choice expose missing support for a rejected primitive?

Observe only the currently admitted map. Instantiate no new road map. Test
the next recorded observation separately, never as an input to selection.
"""
import argparse
from collections import Counter, defaultdict
from fractions import Fraction
from heapq import heappush, heappop
import json
from math import dist, cos, sin
from pathlib import Path

from refill_audit import Engine, POLICIES, _branch, _cache, check, complete_lines, controls
from refill_audit import evidence_digest, near, paired, read_nav, samples, union, views
from sim_snapshots import observations
from scout_navigation import lattice as T
from scout_navigation.motion import template
from scout_navigation.storage import SIZE


def classify(m,at,cmd):
    """Report all independent denials, including ones hidden by early exit."""
    x,y,h=at[:3]
    _,readers,all_cells=template(h,cmd)
    missing={(x+a,y+b) for a,b in all_cells if (x+a,y+b) not in m.layer.support}
    flags=Counter()
    for q in missing:
        flags["hard" if q in m.hard else "quality_veto" if q in m.veto else
              "previously_measured_no_support" if q in m.measured_seen else "unmeasured_support"]+=1
    reader_denials=[]
    for a,b,k,z in readers:
        q=x+a,y+b
        gate=(*q,k,z)
        reason=m.layer.gates([gate])[0]
        scores=m.scores.get(q)
        value=None if scores is None else float(scores[k])
        issues=[]
        if q in m.direct and value is None and reason!="ok":
            issues.append("direct_missing_score")
        elif value is None and reason!="ok":
            issues.append("other_missing_score")
        if value is not None and value<z/100:
            issues.append("current_low")
        if m.low.get((*q,k),1.)<z/100:
            issues.append("latched_low")
            if value is None or value>=z/100:
                issues.append("historic_only_low")
        if gate in m.risk_keys:
            issues.append("direction_veto")
        if q in m.pending:
            issues.append("unpaid")
        if reason!="ok" or issues:
            flags.update(issues)
            reader_denials.append(dict(reader=gate,value=value,reason=reason,issues=issues,
                                       minimum=m.low.get((*q,k))))
    return dict(reason=m.layer._check(at[:3],cmd)[0],flags=dict(flags),readers=reader_denials,
                missing=sorted(missing))


def entrances(e):
    """Reuse only verified arcs of the current first-leg search."""
    edges=defaultdict(list)
    for (u,_),edge in e.graph.edges.items():
        if edge["ok"] and edge["version"]==e.mission.version:
            edges[u].append((edge["end"],edge["word"]))
    best={e.mission.root:(0,"")}
    q=[(0,"",e.mission.root)]
    while q:
        ticks,w,u=heappop(q)
        if best[u]!=(ticks,w):
            continue
        for v,leg in edges[u]:
            cost=ticks+samples(u,leg)[1]-1
            if (cost,w+leg)<best.get(v,(10**9,"")):
                best[v]=(cost,w+leg)
                heappush(q,(cost,w+leg,v))
    return best


def witnesses(e):
    """A missing HT score is not a directly measurable ground cell."""
    m=e.mission
    prefix=entrances(e)
    count=Counter()
    groups=defaultdict(set)
    approach,atoms={},{}
    for (start,_),edge in e.graph.edges.items():
        if edge["ok"] or edge["version"]!=m.version:
            continue
        for failure in edge["cluster"]["first_denials"]:
            count["recorded_denials"]+=1
            if start not in prefix:
                count["no_checked_prefix"]+=1
                continue
            x,y,h,g=at=tuple(failure["at"])
            cmd=failure["cmd"]
            reason,cell=m.layer.why(at,cmd)
            check((reason,cell)==(failure["reason"],failure["key"]),"stale denial")
            key=(*at[:3],cmd)
            if key not in atoms:
                atoms[key]=dict(atom=key,before=classify(m,at,cmd),first_clear=None,next_map=None,
                                next_arrival=None,executed=None,checked_prefix=None,clear_runs=[],
                                first_direction_scores=None,first_direction_pass=None,
                                first_joint_recheck=None,reader_observations=[])
            before=atoms[key]["before"]
            word=prefix[start][1]+failure["word"][:failure["atom"]]
            u,ticks,_=samples(m.root,word)
            check(at==u,"wrong prefix")
            proof=m.layer.replay(m.root,word,audit=True)
            if proof["ok"] and proof["end"]==at:
                old=atoms[key]["checked_prefix"]
                if old is None or (ticks,word)<(old["ticks"],old["word"]):
                    back=m.layer.replay(at,T.invert(word),audit=True)
                    atoms[key]["checked_prefix"]=dict(root=m.root,word=word,ticks=ticks,
                        return_ok=back["ok"] and back["end"][:3]==m.root[:3])
            missing=frozenset(before["missing"])
            gates=[r["reason"] for r in before["readers"]]
            if any(c in m.veto for c in missing) or any(s not in ("ok","no_score","unpaid_score") for s in gates):
                count["explicit_veto"]+=1
                continue
            if not missing:
                count["missing_score_only"]+=1
                continue
            check(reason=="unknown" and cell in missing,"wrong need")
            if any(c in m.seen for c in missing):
                count["previously_seen_support_gap"]+=1
                continue
            if not proof["ok"] or proof["end"]!=at:
                count["cannot_stop_at_prefix"]+=1
                continue
            count["support_and_score" if any(s!="ok" for s in gates) else "support_only"]+=1
            groups[missing].add((*at[:3],cmd))
            if (dist(at[:2],m.root[:2])<=8 or (x,y) not in m.direct
                    or not m.tiles[x//SIZE,y//SIZE]["undriven"][y%SIZE,x%SIZE]
                    or not any(c in "FR" for c in word)):
                continue
            back=m.layer.replay(at,T.invert(word),audit=True)
            if not back["ok"] or back["end"][:3]!=m.root[:3]:
                continue
            approach[word]=(at,proof["margin"],proof["prior_checks"],back["prior_checks"])
    return count,groups,approach,list(atoms.values())


def inspect(e):
    """Choose on this frame alone. Keep predictions distinct from later readbacks."""
    m=e.mission
    x=e.plan()
    c=x["exploration_choice"]
    check(c and not x["bootstrap"] and not x["ingress"],"expected an on-grid regular choice")
    audit=c["route_audit"]
    menu=audit["menu"]
    stats,groups,extra,atoms=witnesses(e)
    packs=sorted(groups,key=lambda cells:tuple(sorted(cells)))
    original=[r[1] for r in menu["first"]]
    offers={w:(u,margin,None,None) for u,w,margin,n,g in menu["first"]}
    for word,p in sorted(extra.items()):
        offers.setdefault(word,p)
    sites={}
    for word,(u,_,_,_) in offers.items():
        end,n,pts=samples(m.root,word)
        check(end==u,"wrong pose")
        if n<=150:
            sites[word]=pts-{m.root[:2]}
    table=views(m,{m.root[:2]}.union(*sites.values()))
    here=table[m.root[:2]]
    out=[]
    for w,pts in sites.items():
        u,margin,prior,retreat_prior=offers[w]
        gain=union(table,pts)
        n=samples(m.root,w)[1]
        if w in original:
            check([n,len(gain)]==menu["first"][original.index(w)][3:],"first gain or ticks mismatch")
        if not gain:
            continue
        # A need already visible at the current root is not a reason to travel.
        full=[k for k,p in enumerate(packs) if p<=gain and not p<=here]
        partial=[k for k,p in enumerate(packs) if p & (gain-here) and k not in full]
        out.append(dict(end=u,ticks=n,word=w,margin=margin,proxy=len(gain),
                        origin="original" if w in original else "checked_prefix",
                        full=full,partial=partial,prior_checks=prior,return_prior_checks=retreat_prior))
    def rate(r):
        return (-Fraction(r["proxy"],r["ticks"]),r["ticks"],-r["margin"],r["end"])
    def complete(r):
        return (-Fraction(len(r["full"]),r["ticks"]),*rate(r))
    originals=[r for r in out if r["origin"]=="original"]
    rate_first=min(originals,key=rate)
    check(rate_first["end"]==c["end"] and rate_first["word"]==x["word"],"different single winner")
    # If there is no complete new exposure, do not use partially visible
    # needs or the additional prefix pool to change the original decision.
    def select(options):
        choice=min(options,key=complete)
        return choice if choice["full"] else rate_first
    give=lambda r:out.index(r)
    return dict(version=m.version,menu=audit["menu_sha256"],evidence=audit["evidence_sha256"],
                denials=dict(stats),here_exposes=[i for i,v in enumerate(packs) if v<=here],
                first_search_status=dict(Counter(f["status"] for f in audit["failures"])),
                distinct_atoms=atoms,flags_per_atom=dict(Counter(
                    flag for atom in atoms for flag in atom["before"]["flags"])),
                packs=[dict(cells=sorted(p),atoms=sorted(groups[p])) for p in packs],
                offers=out,original=give(rate_first),same_menu=give(select(originals)),
                augmented=give(select(out)),augmented_rate=give(min(out,key=rate)))


def evaluate_actual(m,previous):
    """Check the same cells and atoms on the next real arrival, before replanning."""
    for pack in previous["packs"]:
        cells=pack["cells"]
        reasons=[m.layer._check((x,y,h),c)[0] for x,y,h,c in pack["atoms"]]
        pack["actual"]=dict(version=m.version,direct=sum(c in m.direct for c in cells),
                            measured=sum(c in m.measured_seen for c in cells),
                            veto=sum(c in m.veto for c in cells),atom_verdicts=reasons)


def record_readers(m,packet,item):
    """Keep current crop validity separate from stored scores and motion approval."""
    cx,cy=(round(a/T.S)+120 for a in packet["xy"][:2])
    values=[]
    for reader in item["before"]["readers"]:
        if not any(s in reader["issues"] for s in ("direct_missing_score","other_missing_score")):
            continue
        x,y,k,z=gate=reader["reader"]
        i,j=cx-x,cy-y
        inside=0<=i<241 and 0<=j<241
        measured=bool(packet["me"][i,j]) if inside else None
        fresh=bool(packet["fresh"][i,j]) if inside and "fresh" in packet else None
        valid=bool(packet["v"][i,j] and packet["ph"][i,j] and not packet["ob"][i,j]) if inside else None
        value=float(packet["s"][k,i,j]) if valid else None
        values.append(dict(reader=gate,inside=inside,me=measured,fresh=fresh,valid=valid,
                           value=value,gate=m.layer.gates([gate])[0]))
    if values:
        item["reader_observations"].append(dict(version=m.version,readers=values))
        if all(r["valid"] for r in values):
            if item["first_direction_scores"] is None:
                item["first_direction_scores"]=m.version
            if all(r["gate"]=="ok" for r in values) and item["first_direction_pass"] is None:
                item["first_direction_pass"]=m.version


def update_labels(m,rows,arrival,packet):
    """After the next admitted observation, distinguish score, support and a passed check."""
    for r in rows:
        for item in r["distinct_atoms"]:
            x,y,h,c=item["atom"]
            at=(x,y,h,0)
            # Bypass memoization so none of these diagnostics affect the planner.
            record_readers(m,packet,item)
            if m.layer._check(at[:3],c)[0]=="ok":
                if item["first_clear"] is None:
                    item["first_clear"]=m.version
                runs=item["clear_runs"]
                if runs and runs[-1][1]+1==m.version:
                    runs[-1][1]=m.version
                else:
                    runs.append([m.version,m.version])
                p=item["checked_prefix"]
                if p and item["first_joint_recheck"] is None:
                    w=p["word"]+c
                    to=m.layer.replay(p["root"],w,audit=True)
                    if to["ok"]:
                        back=m.layer.replay(to["end"],T.invert(w),audit=True)
                        if back["ok"] and back["end"][:3]==p["root"][:3]:
                            item["first_joint_recheck"]=m.version
            if m.version==r["version"]+1 or (arrival and r is rows[-1]):
                before=item["before"]
                current=dict(version=m.version,**classify(m,at,c))
                current["old_gap_now_direct"]=sum(q in m.direct for q in before["missing"])
                current["old_gap_measured"]=sum(q in m.measured_seen for q in before["missing"])
                if m.version==r["version"]+1:
                    item["next_map"]=current
                if arrival and r is rows[-1]:
                    item["next_arrival"]=current


def confirm_executions(rows,track,status):
    """Match the exact approved word atom, measured start, each control and end pose."""
    check(len(track)==len(status)+1,"missing final physical receipt")
    for i,(p,q,s) in enumerate(zip(track,track[1:],status),1):
        x,y,yaw=p["odom_xyyaw"]
        ds,da=q["signed_m"],q["turn_rad"]
        check(q["source_version"]==s["version"]==i and
              p["stamp_ns"]==s["stamp_ns"]==s["plan_ns"]==q["source_plan_ns"]==
              q["nav_ack_ns"]==i*100_000_000 and q["stamp_ns"]==(i+1)*100_000_000 and
              near(p["odom_xyyaw"],s["measured_pose"]) and near(q["odom_xyyaw"],(q["x"],q["y"],q["yaw"])) and
              near((x+ds*cos(yaw),y+ds*sin(yaw),yaw+da),q["odom_xyyaw"]) and
              abs(ds)<=.0600001 and abs(da)<=.1200001 and not (ds and da) and
              (s["ok"] or not (ds or da or s["word"])),"misaligned controller receipt")
    for row in rows:
        for item in row["distinct_atoms"]:
            x,y,h,c=item["atom"]
            at=(x,y,h,0)
            start=(x*.04,y*.04,T.TH[h])
            end,cmds=controls(at,c)
            steps=cmds[:-1]
            for j in range(row["version"],len(track)-len(steps)):
                if not near(track[j]["odom_xyyaw"],start):
                    continue
                for i,cmd in enumerate(steps,j):
                    x0=status[i]
                    q=track[i+1]
                    if (not x0["ok"] or not x0["word"].startswith(c) or
                            x0["stamp_ns"]!=q["source_plan_ns"] or q["source_version"]!=i+1 or
                            dist(cmd,(q["signed_m"],q["turn_rad"]))>1.e-7):
                        break
                else:
                    t=j+len(steps)
                    check(near(track[t]["odom_xyyaw"],(end[0]*.04,end[1]*.04,T.TH[end[2]])),
                          "approved atom did not reach endpoint")
                    item["executed"]=dict(source_version=j+1,entity_end=t+1)
                    break


def run(folder):
    compact=(folder/"verified.json").is_file()
    stream=paired(folder) if compact else observations(folder/"observations")
    schedule=[1,22,42,62,87] if compact else [1,22,42]
    e=Engine(mode="exploration",sim_prior=True,policy="pair")
    results=[]
    track,status=[],[]
    log=complete_lines(folder/"trajectory.jsonl")
    nav=iter(read_nav(folder))
    for i,(packet,pose,gear) in enumerate(stream,1):
        q=next(log)
        track.append(q)
        check(q["stamp_ns"]==packet["ns"]==i*100_000_000 and near(q["odom_xyyaw"],pose),"bad pose")
        if q["state"]=="reached":
            check(near(pose,e.target) and e.feedback("reached"),"incorrect old arrival")
        e.ingest(packet,pose,gear)
        if results:
            update_labels(e.mission,results,q["state"]=="reached",packet)
        check((i in schedule)==(i==1 or q["state"]=="reached"),"incorrect selection schedule")
        if i>1 and q["state"]=="reached":
            if results:
                evaluate_actual(e.mission,results[-1])
            before=_cache(e.graph)
            evidence=evidence_digest(e.mission)
            row=inspect(_branch(e,POLICIES[0]))
            for item in row["distinct_atoms"]:
                record_readers(e.mission,packet,item)
            check(before==_cache(e.graph) and evidence==evidence_digest(e.mission),"mutated live task")
            results.append(row)
        # Only the original live execution can supply terminal feedback.
        actual=json.loads(json.dumps(e.plan(),allow_nan=False))
        ref=next(nav)
        status.append(ref)
        for k in ("grid_root","word","target","decision_version","status","measured_cells","veto","scored"):
            check(ref[k]==actual[k],f"historical divergence v{i}: {k}")
        if i>1 and q["state"]=="reached":
            row["historical_word"]=actual["word"]
            row["historical_index"]=next((j for j,r in enumerate(row["offers"])
                                          if r["word"]==actual["word"]),None)
    track.extend(log)
    check(next(nav,None) is None,"unpaired navigation result")
    check([r["version"] for r in results]==schedule[1:],"missing decision")
    confirm_executions(results,track,status)
    return dict(scope="Offline conditionals, observed changes only on the archived pair route",
                folder=folder.name,observations=len(status),entities=len(track),
                final_entity_state=track[-1]["state"],decisions=results)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder",type=Path)
    print(json.dumps(run(cli.parse_args().folder),indent=2,allow_nan=False))
