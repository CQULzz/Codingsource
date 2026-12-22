"""Summarize first denials without substituting unseen executions or a final map."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

BASE=Path(__file__).resolve().parents[3]/"evidence/exploration/path_ticks_receipts"


def need(condition,message):
    if not condition:
        raise ValueError(message)


def summary(sources):
    rows=[]
    total=Counter()
    hashes={}
    for path in sources:
        data=path.read_bytes()
        hashes[path.name]=sha256(data).hexdigest()
        archive=json.loads(data)
        n=archive["observations"]
        need(n+1==archive["entities"],"unexpected final receipt")
        for choice in archive["decisions"]:
            v=choice["version"]
            atoms=choice["distinct_atoms"]
            need(len(atoms)==len({tuple(a["atom"]) for a in atoms}),"duplicate action")
            changes={k:choice[x]!=choice[y] for k,x,y in (
                ("original_menu_change","original","same_menu"),
                ("larger_menu_vs_original","original","augmented"),
                ("larger_menu_ranking_change","augmented_rate","augmented"),
                ("menu_change_at_fixed_rate","original","augmented_rate"))}
            current=Counter(choices=1,atoms=len(atoms),**changes)
            keys=Counter()
            for a in atoms:
                obs=a["reader_observations"]
                runs=a["clear_runs"]
                nxt=a["next_map"]
                end=a["next_arrival"]
                need((nxt is not None)==(v<n) and (not nxt or nxt["version"]==v+1),"wrong next map")
                need(not end or v<end["version"]<=n,"unobserved arrival")
                need((a["first_clear"] is None)==(not runs) and
                     (not runs or runs[0][0]==a["first_clear"]),"wrong first pass")
                need(all(v<l<=h<=n for l,h in runs),"outside observation window")
                if a["first_joint_recheck"]:
                    need(any(l<=a["first_joint_recheck"]<=h for l,h in runs) and a["checked_prefix"],
                         "unsupported joint pass")
                if obs:
                    need([o["version"] for o in obs]==list(range(v,n+1)),"missing reader")
                    first=next((o["version"] for o in obs if all(r["valid"] for r in o["readers"])),None)
                    need(first==a["first_direction_scores"],"wrong score recovery")
                    for r in obs[0]["readers"]:
                        keys["outside_crop" if not r["inside"] else
                             "measured_missing" if r["me"] else "unmeasured_missing"]+=1
                    current["with_reader_gap_and_next"]+=int(v<n)
                    current["reader_recovered"]+=int(first is not None)
                current["right_censored_at_issue"]+=int(v==n)
                current["with_next"]+=int(v<n)
                current["clear_next"]+=int(bool(nxt and nxt["reason"]=="ok"))
                current["clear_in_window"]+=int(bool(runs))
                current["joint_in_window"]+=int(a["first_joint_recheck"] is not None)
                current["with_arrival_map"]+=int(end is not None)
                current["clear_at_arrival"]+=int(bool(end and end["reason"]=="ok"))
                current["exact_executions"]+=int(a["executed"] is not None)
            i=choice["historical_index"]
            need(i is not None and choice["historical_word"]==choice["offers"][i]["word"],
                 "historical decision absent from menu")
            kept=[(k,choice[k],choice["offers"][choice[k]]["end"]) for k in
                  ("original","same_menu","augmented_rate","augmented","historical_index")]
            rows.append(dict(run=archive["folder"],version=v,observed_through=n,
                             flags=choice["flags_per_atom"],missing_reader_visits=dict(keys),
                             queries=choice["first_search_status"],selected=kept,
                             support_sets=len(choice["packs"]),historical_full=choice["offers"][i]["full"],
                             counts=dict(current)))
            total.update(current)
    return dict(scope="Archived pair history only. Counterfactual menus have no execution labels.",
                sha256=hashes,counts=dict(total),decisions=rows)


if __name__=="__main__":
    print(json.dumps(summary([BASE/("gap_"+n+".json") for n in
        ("frozen87","tunnel_explorewirecmu01")]),allow_nan=False,indent=2))
