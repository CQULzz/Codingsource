"""Run one policy on chronological real HT snapshots, without motion feedback."""
import argparse
import json
from math import hypot
from pathlib import Path

from scout_navigation.audit import load_packet
from scout_navigation.connect import lower
from scout_navigation.engine import Engine
from scout_navigation.explore import frontier
from scout_navigation.lattice import S
from scout_exploration import coverage
from scout_exploration.policy import MIN_STEP_M


def same_menu(m, d):
    """Independent rankings over exactly the same certified first legs."""
    at_root = frontier(m, m.root[:2]) if d["bootstrap"] else frozenset()
    views = {xy: frontier(m, xy) - at_root for xy in {p[:2] for p in d["ports"]}}
    rate, approx = [], []
    for c in d["candidates"]:
        u = c["end"]
        first = views[u[:2]]
        assert len(first) == c["gain"] and not first.intersection(m.seen | m.veto)
        tie = (c["ns"], -c["margin"], u)
        row = (-len(first)*1e9/c["ns"], *tie, ())
        rate.append(row)
        approx.append(row)
        for v in (() if d["bootstrap"] else d["ports"]):
            if hypot(v[0]-u[0], v[1]-u[1])*S <= MIN_STEP_M:
                continue
            dt = c["ns"] + lower(u, v) + d["sense_ns"]
            if dt <= d["budget_ns"]:
                approx.append((-len(first | views[v[:2]])*1e9/dt, *tie, v))
    best, projected = min(rate), min(approx)
    return dict(rate_end=best[3], rate_score=-best[0], approx_end=projected[3],
                approx_next=projected[4] or None, approx_score=-projected[0],
                first_diff_rate=best[3] != d["choice"]["end"],
                first_diff_approx=projected[3] != d["choice"]["end"])


def run(paths, policy):
    engine = Engine(mode="exploration", policy=policy)
    # Independent world-cell union of admitted input measurements. No future
    # snapshot, sensor model, or execution outcome is passed to the decision.
    measured = set()
    previous_pair = None
    for path in paths:
        packet, xyz = load_packet(path)
        engine.ingest(packet, xyz)
        x, y, cell = packet["xy"]
        x, y = int(round(x/cell))+120, int(round(y/cell))+120
        i, j = packet["me"].nonzero()
        previous_count = len(measured)
        measured.update(zip((x-i).tolist(), (y-j).tolist()))
        m = engine.mission
        counts = coverage(m)
        assert measured == m.measured_seen
        assert counts["measured_cells"] == len(measured)
        assert counts["new_cells"] == len(measured)-previous_count
        recheck = None
        if previous_pair:
            # Recheck an old hypothesis only after the next real scan arrives.
            # The result never drives selection or any execution feedback.
            recheck = m.layer.replay(previous_pair["end"], previous_pair["next_word"], audit=True)
            previous_pair = None
        status = engine.plan()
        d = engine.decision
        row = dict(source=str(path), fixed_trajectory=True, policy=policy,
                   masks=[name for name in ("me", "fresh", "ob", "hard") if name in packet],
                   coverage=counts, status=status)
        if recheck is not None:
            row["previous_follow_on_new_map"] = recheck
        if d and d["version"] == m.version:
            row["decision"] = {k: v for k, v in d.items() if k not in ("session", "plan")}
            if d["plan"]:
                p = d["plan"]
                assert p["version"] == m.version and p["start"] == m.root
                check = m.layer.replay(m.root, p["word"], audit=True)
                assert check["ok"] and check["end"] == p["end"]
                assert p["end"][:2] != m.root[:2]
                row["first_rechecked"] = True
                row["same_menu"] = same_menu(m, d)
                assert row["same_menu"] == d["choice"]["same_menu"]
                if d["choice"]["continuation"] == "verified":
                    previous_pair = d["choice"]
                for c in d["candidates"]:
                    if c["continuation"] == "verified":
                        check = m.layer.replay(c["end"], c["next_word"], audit=True)
                        assert check["ok"] and check["end"] == c["next_end"]
                        total = c["ns"] + check["ns"] + d["sense_ns"]
                        if d["policy"] == "escape":
                            back = m.layer.replay(check["end"], c["return_word"], audit=True)
                            assert back["ok"] and back["end"][:3] == m.root[:3]
                            total += back["ns"]
                        assert c["total_ns"] == total
                        assert c["next_end"][:2] != c["end"][:2]
                        row["follow_rechecked"] = row.get("follow_rechecked", 0) + 1
        else:
            assert not status["ok"]
        print(json.dumps(row, ensure_ascii=False, allow_nan=False), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--policy", default="pair")
    parser.add_argument("snapshots", type=Path, nargs="+")
    args = parser.parse_args()
    run(args.snapshots, args.policy)
