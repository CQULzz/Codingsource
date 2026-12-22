"""Describe the completed Indoor 390-entity study. No later study is an input.

Distinguish a cardinality comparison from a geometric inclusion certificate.
The original run did not retain all HT rasters. Missing sets remain unknown.
"""
from collections import Counter
from fractions import Fraction
from hashlib import sha256
import json
from math import dist, hypot
from pathlib import Path

from receipt_audit import POLICIES, V, audit, check, complete_lines, controls, decision
from tick_bound import lower_ticks

WS = Path(__file__).resolve().parents[3]
STUDY = WS/"evidence/exploration/path_ticks_study"
TRIAL = WS/"evidence/sim/path_ticks.AQnGQM55"
ROOT = WS/"evidence/exploration/path_ticks_receipts"
FAMILIES = ("approximation", "verification")
KINDS = ("any", "xy", "pose", "pose_gear")


def origins(start, word):
    """Independently expand the 16-heading lattice's sampled translation origins."""
    u = list(start)
    observed = set()
    for c in word:
        if c in "+-":
            u[2] = (u[2]+(1 if c == "+" else -1)) % 16
            continue
        check(c in "FR", "unknown motion")
        u[3] = (1 if c == "F" else -1)
        x, y = [a*u[3] for a in V[u[2]]]
        length = hypot(x,y)
        if length > 1.5:
            observed.add((round(u[0]+1.5*x/length), round(u[1]+1.5*y/length)))
        u[0] += x
        u[1] += y
        observed.add(tuple(u[:2]))
    check(u == controls(start, word)[0], "wrong controller endpoint")
    return u, observed


def relation(single, pair):
    """Prove inclusion only from monotonic union or a shared path with equal count."""
    t,g,sites = single
    pt,pg,psites = pair
    if t > pt or g < pg or (t == pt and g == pg):
        return "not_dominated"
    if sites >= psites:
        return "includes_by_origins"
    if g == pg and sites <= psites:
        return "equal_by_subset_and_count"
    return "unknown"


def price(a):
    menu = a["menu"]
    check(len(menu["ingress"]) == 1 and a["ingress_ticks"] == 0 and not menu["bootstrap"],
          "expected the original non-bootstrap on-grid study")
    roots = {tuple(menu["root"][:2])}
    singles = {}
    for i,(end,w,_,ticks,count) in enumerate(menu["first"]):
        actual,orig = origins(menu["root"],w)
        check(actual == end, "wrong first-leg pose")
        if ticks <= 150 and count:
            singles[i] = (ticks,count,orig-roots)
    ranked = a["ordered"]
    best,_,bt,bg,_ = ranked[0]
    check(ranked[0][1] is None and singles[best][:2] == (bt,bg), "single did not win")
    results = []
    for i,goal,t,g,word in ranked:
        if not goal:
            continue
        ft,fg,first = singles[i]
        end,tail = origins(menu["first"][i][0],word)
        sites = (first | tail)-roots
        check(end[:3] == goal[:3] and t > ft and g >= fg and bg*t > g*bt, "wrong paired order")
        dominance = {}
        for kind,n in zip(KINDS,(0,2,3,4)):
            direct = {k:s for k,s in singles.items() if menu["first"][k][0][:n] == end[:n]}
            status = {k:relation(x,(t,g,sites)) for k,x in direct.items()}
            scalar = [k for k,b in status.items() if b != "not_dominated"]
            cert = [k for k in scalar if status[k] != "unknown"]
            dominance[kind] = dict(available=list(direct), count_dominators=scalar,
                strictly_faster=[k for k in scalar if singles[k][0] < t],
                union_proof={k:status[k] for k in cert},
                set_dominated=True if cert else None if scalar else False)
        # Counts are integers. Report strict superiority separately from equality.
        needed = (bg*t)//bt + 1 - g
        check(needed >= 1 and Fraction(g+needed,t) > Fraction(bg,bt) >= Fraction(g+needed-1,t),
              "bad strict threshold")
        results.append(dict(first=i,goal=goal,end=end,first_ticks=ft,first_gain=fg,
            ticks=t,union_count=g,extra_ticks=t-ft,extra_count=g-fg,best_single=best,
            best_single_ticks=bt,best_single_gain=bg,same_first_as_winner=i==best,
            beats_own_first=g*ft>fg*t,marginal_beats_winner=(g-fg)*bt>bg*(t-ft),
            min_extra_count_to_beat_best_rate=needed,word=word,dominance=dominance))
    return results


def totals(rows):
    result = dict(ranked=len(rows),strictly_below_best_rate=len(rows),
                  same_first=sum(r["same_first_as_winner"] for r in rows),
                  better_than_own_first=sum(r["beats_own_first"] for r in rows),
                  marginal_better_than_winner=sum(r["marginal_beats_winner"] for r in rows))
    for key in KINDS:
        data = [r["dominance"][key] for r in rows]
        result[key] = dict(available=sum(bool(x["available"]) for x in data),
            dominated_by_count_time=sum(bool(x["count_dominators"]) for x in data),
            dominated_in_less_time=sum(bool(x["strictly_faster"]) for x in data),
            set_dominated=sum(x["set_dominated"] is True for x in data),
            set_unknown=sum(x["set_dominated"] is None for x in data),
            set_excluded=sum(x["set_dominated"] is False for x in data))
    return result


def load_menu(arm, proof):
    p = TRIAL/arm/"feedback/trajectory.jsonl"
    check(sha256(p.read_bytes()).hexdigest() == proof["arms"][arm]["trajectory_sha256"], "archive changed")
    result = {}
    for r in complete_lines(p):
        x = r["source_status"]
        if x and x["version"] == x["decision_version"] and not x["bootstrap"]:
            decision(x,arm)
            result[x["version"]] = x["exploration_choice"]["route_audit"]
    return result


def compute():
    proof = audit(STUDY,TRIAL)
    archived = json.loads((ROOT/"final.json").read_bytes())
    # JSON converts the audit's diagnostic tuples to lists. Compare canonical JSON.
    check(json.dumps(proof,sort_keys=True,allow_nan=False) == json.dumps(archived,sort_keys=True,allow_nan=False) and
          all(z["both_complete"] and z["common_input"] and z["first_dispatch_fork"] is None
              for z in proof["comparisons"].values()), "incompatible receipts")
    menus = [load_menu(arm,proof) for arm in POLICIES]
    check(all(set(m) == set(menus[0]) for m in menus), "unmatched choices")
    pairs = proof["paired_proposals"]["rows"]
    reports = []
    for v in menus[0]:
        one,approx,pair = [m[v] for m in menus]
        m = one["menu"]
        check(approx["menu"] == m == pair["menu"] and one["attempted_pairs"] == 0 and
              len({a["evidence_sha256"] for a in (one,approx,pair)}) == 1, "different first menus")
        outcomes = [dict(q) for q in pairs if q["version"] == v]
        for q in outcomes:
            ft = m["first"][q["first_index"]][3]
            q["lower_ticks"] = ft+lower_ticks(q["start"],q["goal"])
            check(q["lower_ticks"] <= 150 or "ranked" not in (q["approximation"],q["verification"]),
                  "admissible lower bound violated")
        raw = [(i,g,n+lower_ticks(u,g)) for i,(u,_,_,n,_) in enumerate(m["first"])
               for g in m["ports"] if dist(u[:2],g[:2])>8]
        ranked = {k:price(a) for k,a in zip(FAMILIES,(approx,pair))}
        check(len(outcomes) == len(m["proposed"]) and all(len(ranked[k]) ==
              sum(z[k]=="ranked" for z in outcomes) for k in FAMILIES), "unmatched attempts")
        reports.append(dict(version=v,menu_sha256=one["menu_sha256"],evidence_sha256=one["evidence_sha256"],
            eligible_singles=len(one["ordered"]),first_menu=m["first"],best_single=one["ordered"][0],
            separated_pairs=len(raw),strictly_over_among_all=sum(t>150 for _,_,t in raw),
            nominal_pool=m["proposal_count"],shortlist_omissions=m["proposal_count"]-len(outcomes),
            attempts=len(outcomes),strictly_over_among_offered=sum(q["lower_ticks"]>150 for q in outcomes),
            attempted=outcomes,counts={k:dict(Counter(q[k] for q in outcomes)) for k in FAMILIES},
            ranked=ranked,summary={k:totals(ranked[k]) for k in FAMILIES}))
    return dict(study_sha256=proof["study_sha256"],trial=TRIAL.name,
          trajectory_sha256={k:v["trajectory_sha256"] for k,v in proof["arms"].items()},
          scope="One shared ordinary choice per version. Excludes bootstrap. Rates are predicted counts per tick. "
                "Set certificates use the current menu only. A null set verdict lacks enough information.",
          branches=reports,counts={k:dict(Counter(q[k] for q in pairs)) for k in FAMILIES},
          summary={k:totals([z for r in reports for z in r["ranked"][k]]) for k in FAMILIES},
          lower_bound_by_status={k:dict(Counter(q[k] for r in reports for q in r["attempted"]
                                               if q["lower_ticks"]>150)) for k in FAMILIES})


if __name__ == "__main__":
    print(json.dumps(compute(),indent=2,allow_nan=False))
