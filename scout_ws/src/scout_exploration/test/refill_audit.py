"""Offline only. Refill up to six proposals at each recorded observation prefix.

Use the frozen source files to replay the original mission and its feedback.
Only the current decision's HT can be used to score the new proposals.
Lookahead never alters the replay's path, mission, graph or sensor stream.
"""
from argparse import ArgumentParser
from collections import Counter
from fractions import Fraction
from hashlib import sha256
import json
from pathlib import Path
import sys

from geometry_screen import alternatives, primitive_words
from receipt_audit import POLICIES, check, near, complete_lines, controls


DATA=Path(__file__).resolve().parents[3]/"evidence"
STUDY=DATA/"exploration/path_ticks_study"
FROZEN=STUDY/"build_frozen/src"
sys.path.insert(0,str(FROZEN/"scout_exploration/test"))
from preflight_study import Engine, _branch, _cache, evidence_digest, paired, read_nav
from scout_exploration.path_value import samples, views, union, ingress, digest
from scout_exploration.policy import _lookahead_graph, _diagnose


def pareto(routes):
    """For one start and goal keep points not dominated in ticks and proxy gain."""
    best=-1
    out=[]
    for n,g,w in sorted(routes,key=lambda r:(r[0],-r[1],r[2])):
        if g>best:
            out.append((n,g,w))
            best=g
    return out


def evaluate(e,old):
    m=e.mission
    x=json.loads(json.dumps(e.plan(),allow_nan=False))
    a=x["exploration_choice"]["route_audit"]
    menu=a["menu"]
    check(menu==old["menu"] and a["evidence_sha256"]==old["arms"][POLICIES[0]]["evidence_sha256"]
          and a["ordered"]==old["arms"][POLICIES[0]]["ordered"],"different first menu")
    root=tuple(menu["root"])
    rows=menu["first"]
    enter,entry,_=ingress(e.bridge,root)
    first,origins={},set()
    for i,(end,word,_,n,gain) in enumerate(rows):
        last,ticks,xy=samples(root,word)
        check(list(last)==end and ticks+enter==n,"unmatched first controls")
        first[i]=(xy | entry)-{root[:2]}
        origins.update(first[i])
    candidates=[]
    counts=Counter()
    for i,u,v,n,lb in alternatives(menu):
        counts["all_pairs"]+=1
        if lb>150:
            counts["excluded_by_bound"]+=1
            continue
        # Every distinct geometric trace has one representative with its
        # cheapest pivot/gear choices. Alternative sweeps are not certified.
        shapes={}
        for moving,word in primitive_words(u,v):
            if n+moving+1>150:
                continue
            end,ticks,pts=samples(u,word)
            check(end[:3]==v[:3] and n+ticks>=lb and ticks==moving+1,"malformed primitive")
            key=(pts | first[i])-{root[:2]}
            origins.update(key)
            shapes[key]=min((n+ticks,word),shapes.get(key,(151,"")))
        if shapes:
            candidates.append((i,u,v,lb,shapes))
            counts["unique_position_sets"]+=len(shapes)
        else:
            counts["no_geometric_word_in_budget"]+=1
    table=views(m,origins)
    for i,row in enumerate(rows):
        check(len(union(table,first[i]))==row[-1],"changed first-leg proxy")
    def key(z):
        i,v,ticks,gain,w=z
        end,_,margin,n,_=rows[i]
        return -Fraction(gain,ticks),n,-margin,end,bool(v)
    single=a["ordered"][0]
    shortlist=[]
    for i,u,v,lb,shapes in candidates:
        front=pareto([(n,len(union(table,xy)),w) for xy,(n,w) in shapes.items()])
        counts["nondominated_words"]+=len(front)
        best=min(([i,list(v),n,g,w] for n,g,w in front),key=key)
        shortlist.append((best,lb,front))
    shortlist.sort(key=lambda z:(key(z[0]),z[0][0],z[0][1]))
    short=shortlist[:6]
    counts["proposed"]=len(short)
    counts["changed"]=sum(best[:2] not in menu["proposed"] for best,_,__ in short)
    # The ordering above is fixed before the first call to the bounded
    # planner. Each method gets exactly the same first legs and proposals.
    approx,verified=[*a["ordered"]],[*a["ordered"]]
    probe=_lookahead_graph(e.graph)
    audit=[]
    for row,bound,front in short:
        i,v,n,g,w=row
        u=tuple(rows[i][0])
        if g:
            approx.append(row)
        leg=probe.plan(tuple(v),start=u,max_edges=12,max_hybrid=1,hybrid_cap=120,astar_cap=600)
        record=dict(first=i,start=u,goal=v,lower_ticks=bound,geometry=row,pareto=front,
                    status=leg["status"],in_original=row[:2] in menu["proposed"])
        if leg["ok"]:
            end,ticks,xy=samples(u,leg["word"])
            check(end==leg["end"] and end[:3]==tuple(v[:3]) and leg["version"]==m.version and
                  leg["start"]==u and len(controls(u,leg["word"])[1])==ticks,"invalid verified route")
            total=rows[i][3]+ticks
            check(total>=bound,"violated lower bound")
            pts=(xy|first[i])-{root[:2]}
            table.update(views(m,pts-table.keys()))
            result=[i,v,total,len(union(table,pts)),leg["word"]]
            record["verified"]=result
            counts["verified"]+=1
            if total<=150 and result[3]:
                counts["verified_ranked"]+=1
                verified.append(result)
        else:
            record["causes"]=_diagnose(m,leg)
        audit.append(record)
    def summarize(word_rows):
        ordered=sorted(word_rows,key=key)
        i=ordered[0][0]
        return dict(winner=ordered[0],end=rows[i][0],first_changed=i!=single[0],
                    best_pair=next((r for r in ordered if r[1]),None),ordered=ordered)
    return dict(version=m.version,evidence=a["evidence_sha256"],menu=a["menu_sha256"],
                original=menu["proposed"],counts=dict(counts),single=single,single_end=rows[single[0]][0],
                approximate=summarize(approx),checked=summarize(verified),trials=audit,
                frozen_checked_end=old["arms"][POLICIES[2]]["winner"]["end"])


def run(capture,trial):
    if not __debug__:
        raise ValueError("assertions required for CDR verification")
    prior=json.loads((DATA/"exploration/study_preflight.json").read_text())
    old={d["version"]:d for d in prior["decisions"]}
    info=json.loads((capture/"observations.json").read_text())
    check(info["sha256"]==prior["archive_sha256"],"wrong capture")
    for path,expected in prior["sources"].items():
        check(sha256((FROZEN/path).read_bytes()).hexdigest()==expected,"changed frozen source")
    trace=complete_lines(trial/POLICIES[0]/"feedback/trajectory.jsonl")
    e=Engine(mode="exploration",sim_prior=True,policy="pair")
    actual=iter(read_nav(capture))
    results=[]
    for i,(data,q) in enumerate(zip(paired(capture),complete_lines(capture/"trajectory.jsonl")),1):
        packet,pose,gear=data
        ref=next(actual)
        check(q["stamp_ns"]==packet["ns"]==ref["stamp_ns"]==i*100_000_000
              and near(q["odom_xyyaw"],pose),"misaligned input")
        if i<=22:
            fresh=next(trace)
            check(all(q[k]==fresh[k] for k in ("odom_xyyaw","cloud_sha256","state","signed_m","turn_rad")),
                  "old observation differs from trial")
        if q["state"]=="reached":
            check(near(pose,e.target) and e.feedback("reached"),"unconfirmed arrival")
        e.ingest(packet,pose,gear)
        if i>1 and q["state"]=="reached":
            before=_cache(e.graph)
            signature=evidence_digest(e.mission)
            expanded=evaluate(_branch(e,POLICIES[0]),old[i])
            check(before==_cache(e.graph) and signature==evidence_digest(e.mission),"mutated live branch")
            expanded["scope"]="common_trial_input" if i==22 else "old_pair_history_only"
            if i==22:
                # The command issued on v22 is archived with entity v23.
                # Compare only after this prefix's ranking is complete.
                received=next(trace)["source_status"]
                a=received["exploration_choice"]["route_audit"]
                check(received["version"]==i and a["menu"]==old[i]["menu"]
                      and expanded["evidence"]==a["evidence_sha256"]
                      and expanded["menu"]==digest(a["menu"]),"trial v22 did not match")
            results.append(expanded)
            print("v",i,expanded["counts"],expanded["single_end"],expanded["approximate"]["end"],
                  expanded["checked"]["end"],file=sys.stderr,flush=True)
        status=json.loads(json.dumps(e.plan(),allow_nan=False))
        for name in ("grid_root","word","target","decision_id","status","exploration_choice",
                     "decision_version","last_feedback","measured_cells"):
            check(status[name]==ref[name],f"old execution mismatch v{i}: {name}")
    check([r["version"] for r in results]==[22,42,62,87],"unexpected prefix count")
    return dict(scope="Fixed observed prefixes, no alternate execution",archive=info["sha256"],
                unsupported_trial_versions=[85,196,314],decisions=results)


if __name__=="__main__":
    cli=ArgumentParser(description=__doc__)
    cli.add_argument("capture",type=Path)
    cli.add_argument("trial",type=Path)
    args=cli.parse_args()
    print(json.dumps(run(args.capture,args.trial),indent=2,allow_nan=False))
