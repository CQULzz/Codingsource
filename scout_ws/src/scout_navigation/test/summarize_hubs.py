"""Summarize paired reachability without counting rejected starts as search failures."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
import sys


def summarize(source):
    rows = list(map(json.loads,source.read_text().splitlines()))
    assert rows[0]["kind"]=="protocol" and rows[-1]["kind"]=="summary"
    cases, counts = rows[1:-1], rows[-1]["counts"]
    assert len(cases)==counts["searched"] and sum(counts.values()) == 3*64
    assert len({(r["stream"],r["version"]) for r in cases}) == len(cases)
    def key(r):
        return r["stream"]+"-"+str(r["version"])
    def profile(sub):
        metrics = {}
        for arm in ("all","unvisited","undriven","hybrid4","full_turn"):
            paths = [r["results"][arm] for r in sub]
            common = [r["results"][arm] for r in sub if all(
                r["results"][m]["ok"] for m in ("all","hybrid4","full_turn")) and r["results"][arm]["ok"]]
            solved = [s for s in paths if s["ok"]]
            metrics[arm] = dict(status=Counter(z["status"] for z in paths), returned=len(solved),
                                common_cost_count=len(common),
                                median_build_plus_query_ms=median(z["planning"]["wall_ms"]+z["build"]["wall_ms"]
                                                                  for z in paths),
                                median_query_ms=median(z["planning"]["wall_ms"] for z in paths))
            if common:
                metrics[arm]["median_nominal_cost_s_common"] = median(z["nominal_cost_s"] for z in common)
            if all("charged" in z for z in paths):
                metrics[arm]["median_precheck_build_query_ms"] = median(z["charged"]["wall_ms"] for z in paths)
                metrics[arm]["sum_precheck_build_query_ms"] = sum(z["charged"]["wall_ms"] for z in paths)
            if arm in ("hybrid4","full_turn"):
                metrics[arm]["within_2000"] = sum(z["direct_2k"] for z in paths)
            elif arm != "all":
                metrics[arm]["lost"] = [key(r) for r in sub if r["results"]["all"]["ok"] and not r["results"][arm]["ok"]]
                metrics[arm]["gained"] = [key(r) for r in sub if not r["results"]["all"]["ok"] and r["results"][arm]["ok"]]
        return dict(n=len(sub),arms=metrics)
    main = {name:profile([r for r in cases if condition(r)]) for name,condition in (
        ("all",lambda _: True), ("within_1_6m",lambda r:not r["beyond_link"]),
        ("outside_1_6m",lambda r:r["beyond_link"]))}
    return dict(source_sha256=sha256(source.read_bytes()).hexdigest(), counts=counts,
        terminal_status=Counter((r.get("terminal_proof") or {}).get("status","not_run") for r in cases),
        scope="One fixed correlated replay, endpoints preserved. No hardware or closed-loop success claim.",
        groups=main, using_undriven_interior=[key(r) for r in cases if any(
            q["undriven"] for q in r["results"]["all"]["interior"])],
        no_hub_search_succeeds_beyond_2000={arm:[key(r) for r in cases if
            r["results"]["all"]["ok"] and r["results"][arm]["ok"] and not r["results"][arm]["direct_2k"]]
            for arm in ("hybrid4","full_turn")},
        only_direct=[key(r) for r in cases if not r["results"]["all"]["ok"] and r["results"]["full_turn"]["ok"]],
        only_roadmap=[key(r) for r in cases if r["results"]["all"]["ok"] and not r["results"]["full_turn"]["ok"]])


if __name__ == "__main__":
    print(json.dumps(summarize(Path(sys.argv[1])),allow_nan=False,indent=2))
