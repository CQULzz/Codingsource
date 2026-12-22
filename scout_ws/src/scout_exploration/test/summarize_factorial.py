"""Summarize preselected prefixes. No pooling of snapshots as separate trials."""
import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import median


def summarize(rows, field):
    modes = ("fixed","ticks","path","path_ticks")
    report = {}
    def best(row,family,mode):
        c = row[field]["ranking"][family+"_"+mode]
        return tuple(c["end"]) if c else None
    for mode in modes:
        changes,missing = {},{}
        for name in ("frozen","fixed","rate","approx"):
            changed, absent = [], []
            for r in rows:
                label = [r["scene"],r["version"]]
                a = best(r,"pair",mode)
                if name == "frozen":
                    b = tuple(r["original"]["end"])
                elif name == "fixed":
                    b = best(r,"pair","fixed")
                else:
                    b = best(r,name,mode)
                if not a or not b:
                    absent.append(label)
                elif a != b:
                    changed.append(label)
            changes[name],missing[name] = changed,absent
        verified = [[r["scene"],r["version"]] for r in rows
                    if (r[field]["ranking"]["pair_"+mode] or {}).get("next_goal")]
        report[mode] = dict(changed=changes,unavailable=missing,selected_pairs=verified)
    score_ms = [r[field]["scoring_ms"] for r in rows]
    return dict(tables=report,score_median_ms=median(score_ms),score_max_ms=max(score_ms))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sources",nargs="+",type=Path)
    paths = parser.parse_args().sources
    all_rows = [json.loads(line) for f in paths for line in f.read_text().splitlines()]
    assert len({(r["scene"],r["version"]) for r in all_rows}) == len(all_rows)
    rows = [r for r in all_rows if r.get("audit") and r.get("fixed_audit")]
    print(json.dumps(dict(
        samples=len(all_rows),statuses=dict(Counter(x["status"] for x in all_rows)),
        comparable=len(rows),on_grid=sum(r["on_grid"] for r in rows),
        split_checks=sum(r["split_invariance_checks"] for r in rows),
        checked_positions=sum(r["verified_origins"] for r in rows),
        fixed_attempts=sum(r["fixed_trials"] for r in rows),
        fixed_verified=sum(r["fixed_verified"] for r in rows),
        fixed_wall_median_ms=median(r["fixed_ms"] for r in rows),
        fixed_wall_max_ms=max(r["fixed_ms"] for r in rows),
        common=summarize(rows,"fixed_audit"),frozen_queries=summarize(rows,"audit")),
        indent=2,allow_nan=False))
