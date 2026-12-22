"""Check paired frozen-prefix audits, preserving ties and unverified cases."""
import argparse
import json
from pathlib import Path


def compare(folder, scene, with_retreat=False):
    def rows(policy):
        with (folder / f"{scene}_{policy}.jsonl").open() as f:
            yield from map(json.loads, f)

    def menu(d):
        return [(r["end"], r["ns"], r["gain"], r["margin"]) for r in d["candidates"]]

    sources = [rows("pair"), rows("escape")]
    if with_retreat:
        sources.append(rows("retreat"))
    for a, b, *extra in zip(*sources, strict=True):
        assert a["frame"] == b["frame"] and a["measured"] == b["measured"]
        assert a["coverage"] == b["coverage"] and a["sites"] == b["sites"]
        x, y = a.get("decision", {}), b.get("decision", {})
        base, candidate = x.get("choice", {}), y.get("choice", {})
        same = bool(x and y and menu(x) == menu(y))
        evaluated = bool(same and base and candidate)
        if candidate and not y["bootstrap"]:
            assert b["escape_recheck"]["ok"] and candidate["return_verified"]
        ablation = {}
        if extra:
            r, = extra
            assert r["policy"] == "escape" and r["max_continuations"] == 0
            assert r["frame"] == a["frame"] and r["measured"] == a["measured"]
            assert r["coverage"] == a["coverage"] and r["sites"] == a["sites"]
            d = r.get("decision", {})
            retreat = d.get("choice", {})
            matched = bool(same and d and menu(d) == menu(x))
            if retreat:
                assert not retreat["next_goal"] and r["escape_recheck"]["ok"]
            ablation = dict(retreat_end=retreat.get("end"), retreat_same_menu=matched,
                            retreat_score=retreat.get("score"),
                            retreat_status=d.get("status", "unsafe_ingress"))
        yield dict(scene=scene, frame=a["frame"], stamp_ns=a["coverage"]["stamp_ns"],
                   measured_pose=a["measured"], same_menu=same, sites=a["sites"],
                   pair_status=x.get("status", "unsafe_ingress"),
                   escape_status=y.get("status", "unsafe_ingress"),
                   pair_end=base.get("end"), escape_end=candidate.get("end"),
                   changed=(base["end"] != candidate["end"]) if evaluated else None,
                   escape=candidate.get("escape"), next_end=candidate.get("next_end"),
                   return_end=b.get("escape_recheck", {}).get("end"),
                   escape_total_ns=candidate.get("total_ns"), **ablation)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("scenes", nargs="+")
    parser.add_argument("--with-retreat", action="store_true")
    args = parser.parse_args()
    for scene in args.scenes:
        for result in compare(args.folder, scene, args.with_retreat):
            print(json.dumps(result, allow_nan=False))
