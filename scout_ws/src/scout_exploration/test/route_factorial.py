"""One causal map prefix, one verified menu, several shadow rankings. Never move."""
import argparse
from copy import copy, deepcopy
import json
from pathlib import Path
from time import perf_counter_ns

from scout_navigation.engine import Engine
from scout_navigation.explore import frontier
from scout_exploration import coverage, decide
from scout_exploration.path_value import TICK, ingress, samples, union, views
from sim_snapshots import observations


def isolated_menu(m,g,bridge):
    """Share read-only evidence while isolating the shadow search and cooldowns."""
    clone = copy(g)
    for key in ("edges","solution","neighbors","previous"):
        setattr(clone,key,getattr(g,key).copy())
    live = m._scout_exploration
    try:
        m._scout_exploration = deepcopy(live)
        return decide(m,clone,policy="pair_fixed",route_audit=True,bridge=bridge)
    finally:
        m._scout_exploration = live


def audit_current(e, check_all=False, keep_decision=False):
    m,g = e.mission,e.graph
    before = coverage(m)
    record = dict(version=m.version, stamp_ns=m.ns, actual=e.measured, coverage=before,
                  on_grid=bool(e.bridge and not e.bridge["word"]),fixed_trajectory=True)
    if not e.bridge:
        return dict(record,status="unsafe_ingress")
    fixed = isolated_menu(m,g,e.bridge)
    record.update(fixed_audit=fixed.get("route_audit"),fixed_status=fixed["status"],
                  fixed_proposals=fixed.get("proposal_count",0),fixed_trials=fixed["continuation_trials"],
                  fixed_verified=fixed["verified_continuations"],fixed_ms=fixed["decision_ms"],
                  fixed_failures=fixed["failures"])
    start = perf_counter_ns()
    d = decide(m,g,route_audit=True,bridge=e.bridge)
    record.update(status=d["status"], decision_ms=round((perf_counter_ns()-start)/1.e6,3),
                  trials=d["continuation_trials"], verified=d["verified_continuations"],
                  truncated=d["continuations_truncated"], bootstrap=d["bootstrap"])
    if not d["plan"]:
        return record
    audit = d["route_audit"]
    record.update(original=d["choice"], audit=audit, failures=d["failures"],
                  continuation_checks=d["continuation_checks"], word=d["plan"]["word"],
                  candidate_count=len(d["candidates"]))
    frozen = audit["ranking"]["pair_fixed"]
    if record["on_grid"]:
        for key in ("end","next_goal","score","total_ns","predicted_union"):
            assert d["choice"][key] == frozen[key], (key,frozen,d["choice"])
    assert fixed["ports"] == d["ports"]
    assert [(r["end"],r["margin"]) for r in fixed["candidates"]] == [
        (r["end"],r["margin"]) for r in d["candidates"]]
    origins, splits = set(), 0
    rows = audit["routes_scored"] + fixed["route_audit"]["routes_scored"]
    extra_ticks,entry,_ = ingress(e.bridge,m.root)
    origins.update(entry)
    origins.add(m.root[:2])
    for row in rows:
        first = row["first_word"]
        second = row["next_word"] or ""
        p = m.layer.replay(m.root,first,audit=True)
        assert p["ok"] and p["end"] == row["first"]
        if second and not row["approximate"]:
            q = m.layer.replay(p["end"],second,audit=True)
            assert q["ok"] and q["end"][:3] == row["next_goal"][:3]
        if row["approximate"]:
            continue
        word = first+second
        _,whole,cells = samples(m.root,word)
        assert whole+int(bool(second))+extra_ticks == row["ticks"]
        origins.update(cells)
        if len(word)>1:
            split = len(first) if second else len(word)//2
            u,a,one = samples(m.root,word[:split])
            _,b,two = samples(u,word[split:])
            assert cells == one|two and a+b == whole+1
            splits += 1
    oracle = views(m,origins)
    for xy in sorted(origins)[::1 if check_all else max(1,len(origins)//8)]:
        assert oracle[xy] == frontier(m,xy)
        assert not any(x in m.seen or x in m.veto for x in oracle[xy])
    for row in rows:
        if row["approximate"]:
            continue
        word = row["first_word"]+(row["next_word"] or "")
        split = len(row["first_word"]) if row["next_word"] else len(word)//2
        u,_,one = samples(m.root,word[:split])
        _,_,two = samples(u,word[split:])
        _,_,full = samples(m.root,word)
        via = union(oracle,one) | union(oracle,two)
        assert via == union(oracle,full)
        predicted = union(oracle,(full|entry)-{m.root[:2]})
        if d["bootstrap"]:
            predicted -= oracle[m.root[:2]]
        assert len(predicted) == row["path_gain"]
    assert before == coverage(m)
    record.update(split_invariance_checks=splits,verified_origins=len(origins))
    if keep_decision:
        record["_feedback"] = d
    return record


def run(path,frames,check_all):
    e = Engine(mode="exploration",sim_prior=True)
    last = -1
    for k,(msg,pose,gear) in enumerate(observations(path),1):
        e.ingest(msg,pose,gear)
        assert e.mission.ns > last
        last = e.mission.ns
        if k in frames:
            result = audit_current(e,check_all)
            result["scene"] = path.parent.name
            print(json.dumps(result,allow_nan=False),flush=True)
        if k >= max(frames):
            return
    raise ValueError("incomplete prefix")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag",type=Path)
    parser.add_argument("--frames",nargs="+",type=int,required=True)
    parser.add_argument("--all-rays",action="store_true")
    args = parser.parse_args()
    run(args.bag,args.frames,args.all_rays)
