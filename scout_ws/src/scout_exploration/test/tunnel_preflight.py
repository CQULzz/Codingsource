"""CPU-only rehearsal on previous captures. No rollout, no DDS, no future labels."""
import json
from pathlib import Path

from tunnel_study import ROOT, PRIMARY, ORDER, SYSTEM, OBSERVATIONS
from tunnel_compare import lines, selection, verify_steps, check, terminal, near, sha
from preflight_study import _cache, _branch, Engine, evidence_digest
from sim_snapshots import observations
from scout_exploration.study_record import snapshot, record

SIM=ROOT/"evidence/sim"
HISTORICAL=SIM/"path_ticks.AQnGQM55"
SAMPLE=SIM/"tunnel_explorewirecmu01"


def wire(x):
    return json.loads(json.dumps(x,allow_nan=False))


def step(engine,before):
    r=engine.plan()
    t=r["stamp_ns"]
    r.update(plan_ns=t,map_ns=t)
    engine.issued_version,engine.issued_ns=r["version"],t
    return wire(r),wire(record(engine,r,before))


def menu(live,before):
    original=_cache(live.graph)
    evidence=evidence_digest(live.mission)
    arms={}
    shared=[]
    for name in ORDER:
        e=_branch(live,name)
        x,row=step(e,before)
        check(x["ok"] and row["fresh"],"not an approved new selection")
        d,commands=selection(x,name)
        check(d["first_ticks"]==len(commands) and d["menu"]==row["menu_sha256"] and
              d["evidence"]==row["evidence_sha256"]==evidence,"mismatched hook")
        check(_cache(live.graph)==original and evidence_digest(live.mission)==evidence,
              "counterfactual mutated admitted state")
        arms[name]=dict(end=d["end"],word=x["word"],ticks=d["first_ticks"],menu=d["menu"],
                        first_search_failures=len(row["first_failures"]),trials=row["raw_trials"])
        if name!=SYSTEM:
            shared.append((d["menu"],d["single_order"],_cache(e.graph),row["first_failures"],
                           row["history_before"],row["cooling_sites"]))
    check(shared[0]==shared[1]==shared[2],"different first menu, order, failures, history or cache")
    return dict(version=live.mission.version,evidence=evidence,arms=arms,common_first_cache_and_order=True)


def counterfactuals(folder):
    track=list(lines(folder/"trajectory.jsonl"))
    nav={r["result"]["version"]:r["result"] for r in lines(folder/"audit.jsonl")
         if r["topic"]=="navigation_status"}
    e=Engine(mode="exploration",sim_prior=True,policy="pair")
    menus=[]
    withdrawals=[]
    changed_carry_roots=[]
    for v,data in enumerate(observations(folder/"observations"),1):
        q=track[v-1]
        check(q["stamp_ns"]==data[0]["ns"] and near(data[1],q["odom_xyyaw"]),"unpaired data")
        if q["state"]=="reached":
            check(near(data[1],e.target) and e.feedback("reached"),"arrival")
        before=snapshot(e)
        e.ingest(*data)
        if folder==SAMPLE and (v==1 or q["state"]=="reached"):
            menus.append(menu(e,before))
        x,row=step(e,before)
        if x["grid_root"]!=nav[v]["grid_root"]:
            check(x["revalidated"] and nav[v]["revalidated"],"root changed before a new decision")
            changed_carry_roots.append(dict(version=v,old=nav[v]["grid_root"],current=x["grid_root"]))
        check(all(x[key]==nav[v][key] for key in ("version","ok","status","word","measured_pose",
              "measured_cells","scored","veto","target","decision_version","decision_id")),
              f"historical pair path or evidence differs at v{v}")
        if row["withdrawn"]:
            withdrawals.append(dict(version=v,continued=x["revalidated"],links=row["withdrawn"]))
        if folder!=SAMPLE and v>=23:
            break
    if folder==SAMPLE:
        check([z["version"] for z in menus]==[1,22,42] and v==61 and len(track)==62,"Tunnel sample")
    else:
        check(withdrawals and sum(len(z["links"]) for z in withdrawals)==2,"Indoor withdrawn sample")
    return dict(name=folder.name,matched_maps=v,entities=len(track),selections=menus,withdrawals=withdrawals,
                changed_roots_while_carrying=changed_carry_roots)


def historical(policy):
    feedback=HISTORICAL/policy/"feedback"
    track=list(lines(feedback/"trajectory.jsonl"))
    nav=[p["source_status"] for p in track[1:]]
    steps=verify_steps(track,nav,policy)
    failed=False
    try:
        terminal(feedback,track,OBSERVATIONS)
    except (FileNotFoundError,ValueError):
        failed=True
    check(failed and steps["issued_intervals"]==389 and len(steps["decisions"])==5,"missing terminal admitted")
    return dict(issued_intervals=steps["issued_intervals"],decisions=len(steps["decisions"]),
                missing_terminal_rejected=failed,trajectory_sha256=sha(feedback/"trajectory.jsonl"))


if __name__=="__main__":
    out=dict(scope="Historical offline checks only. Alternatives stop on the same map. No new trial.",
        indoor_controls={p:historical(p) for p in PRIMARY},
        tunnel=counterfactuals(SAMPLE),indoor_edges=counterfactuals(SIM/"indoor_explorewire01"))
    print(json.dumps(out,indent=2,allow_nan=False))
