"""Check three independent Engine.plan calls on each sealed pair decision prefix.

Run with the frozen87 directory as the sole argument. No ROS graph is started.
Only the recorded pair trajectory and its terminal receipts advance history.
"""
import argparse
from copy import copy, deepcopy
from hashlib import sha256
import json
from math import dist
from pathlib import Path
import sys

# Exercise workspace source even when the sourced ROS overlay has older packages.
SRC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / p) for p in ("scout_exploration", "scout_navigation")]

from audit_capture import paired, read_nav
from compare_closed_loop import check, near
from scout_navigation.engine import Engine
from scout_navigation.terrain import world
from scout_exploration.path_value import TICK, digest, evidence_digest


ARMS = ("rate_path_ticks", "approx_path_ticks", "pair_path_ticks")
RESELECT = (1, 22, 42, 62, 87)
CACHES = ("edges", "solution", "neighbors", "previous")


def _branch(live, policy):
    """Share the admitted terrain, isolating all mutable search and decision state."""
    e = copy(live)
    e.policy = policy
    e.mission = m = copy(live.mission)
    if hasattr(m, "_scout_exploration"):
        m._scout_exploration = deepcopy(m._scout_exploration)
    m.layer = layer = copy(live.mission.layer)
    layer.m, layer.map, layer.cache = m, layer, layer.cache.copy()
    e.graph = g = copy(live.graph)
    g.m, g.layer = m, layer
    for key in CACHES + ("_bootstrap", "bootstrap_proofs"):
        if hasattr(g, key):
            setattr(g, key, deepcopy(getattr(g, key)))
    check(not e.path and not e.decision, "history must be ready for a fresh selection")
    return e


def _cache(g):
    maps = {name: getattr(g, name) for name in CACHES}
    maps["gates"] = g.layer.cache
    data = {k: sorted(v.items(), key=lambda pair: repr(pair[0])) for k, v in maps.items()}
    return dict(sha256=digest(data), counts={k: len(v) for k, v in maps.items()})


def _arm(e, evidence):
    status = e.plan()
    encoded = json.dumps(status, allow_nan=False, separators=(",", ":")).encode()
    # Re-read the wire representation to avoid relying on Python tuple identity.
    x = json.loads(encoded)
    c = x["exploration_choice"]
    a = c["route_audit"]
    menu = a["menu"]
    check(x["ok"] and x["status"] == "verified" and x["decision_status"] == "selected"
          and x["version"] == x["decision_version"] == e.mission.version
          and c["policy"] == e.policy and a["scope"] == "with_ingress", "wrong online dispatch")
    check(a["menu_sha256"] == digest(menu) and a["evidence_sha256"] == evidence
          and evidence_digest(e.mission) == evidence, "input digest mismatch")
    winner = a["ranking"][e.policy]
    check(all(c[k] == val for k, val in winner.items()), "winner differs from dispatch")
    first = menu["first"][winner["index"]]
    check(first[0] == c["end"] and first[3]*TICK == c["ns"] and first[4] == c["gain"]
          and x["word"] == e.bridge["word"] + first[1] == e.word
          and near(x["target"], world(c["end"])) and near(e.path[-1], x["target"]),
          "dispatched more or less than the ranked first leg")
    replay = e.mission.layer.replay(e.mission.root, first[1], audit=True)
    check(replay["ok"] and list(replay["end"]) == c["end"], "first leg did not replay")
    check((a["ordered"][0][:4] == [winner["index"], c["next_goal"], c["control_ticks"],
                                   c["predicted_union"]]), "first ranked route mismatch")
    proposals = len(menu["proposed"])
    check(x["continuation_trials"] == (proposals if e.policy == ARMS[2] else 0)
          and a["attempted_pairs"] == (0 if e.policy == ARMS[0] else proposals),
          "unexpected number of second-leg queries")
    return dict(status=x["status"], decision_id=x["decision_id"], status_json_bytes=len(encoded),
                menu_sha256=a["menu_sha256"], evidence_sha256=a["evidence_sha256"],
                rate=a["ranking"][ARMS[0]], winner=winner, ordered=a["ordered"],
                dispatched_word=x["word"], target=x["target"], first_replay_ok=True,
                attempts=a["attempted_pairs"], searches=x["continuation_trials"],
                verified=x["verified_continuations"], verified_in_budget=a["verified_in_budget"],
                cache=_cache(e.graph)), menu


def _preflight(e):
    before = _cache(e.graph)
    history = deepcopy(getattr(e.mission, "_scout_exploration", None))
    evidence = evidence_digest(e.mission)
    results, menus = {}, []
    for policy in ARMS:
        results[policy], menu = _arm(_branch(e, policy), evidence)
        menus.append(menu)
        check(_cache(e.graph) == before and getattr(e.mission, "_scout_exploration", None) == history
              and evidence_digest(e.mission) == evidence, "shadow changed actual pair state")
    rate = results[ARMS[0]]
    for arm, menu in zip(results.values(), menus):
        check(menu == menus[0] and arm["menu_sha256"] == rate["menu_sha256"]
              and arm["rate"] == rate["winner"] and arm["decision_id"] == rate["decision_id"],
              "different entry, menu or rate winner")
        check(arm["cache"] == rate["cache"], "speculative search changed the first-leg caches")
        check([r for r in arm["ordered"] if r[1] is None] == rate["ordered"],
              "single-leg order changed with lookahead")
    return dict(version=e.mission.version, stamp_ns=e.mission.ns, menu=menus[0], arms=results,
                common_menu_and_rate=True, first_leg_cache_equal=True, pair_history_unchanged=True)


def run(folder):
    if not __debug__:
        raise RuntimeError("paired CDR verification requires Python assertions")
    verified = json.loads((folder/"verified.json").read_text())
    info = json.loads((folder/"observations.json").read_text())
    check(verified["verified_pairs"] == info["count"] == RESELECT[-1]
          and verified["archive_sha256"] == info["sha256"] and not verified["first_differences"]
          and verified["complete_source_acks"] and verified["sweep_ok"], "unverified capture")
    engine = Engine(mode="exploration", sim_prior=True, policy="pair")
    archived = iter(read_nav(folder))
    rows = []
    with (folder/"trajectory.jsonl").open() as f:
        for i, (packet, pose, gear) in enumerate(paired(folder), 1):
            q, ref = json.loads(next(f)), next(archived)
            check(q["stamp_ns"] == packet["ns"] == ref["stamp_ns"] == i*TICK
                  and dist(q["odom_xyyaw"], pose) < 1.e-7 and ref["version"] == i, "unaligned prefix")
            if i > 1:
                check(q["source_version"] == i-1 and q["nav_ack_ns"] == q["source_plan_ns"] == (i-1)*TICK,
                      "unmatched entity acknowledgement")
            if q["state"] == "reached":
                check(engine.decision and near(pose, engine.target) and engine.feedback("reached"),
                      "unconfirmed receipt")
            engine.ingest(packet, pose, gear)
            fresh = i == 1 or q["state"] == "reached"
            check(fresh == (i in RESELECT), "unexpected decision schedule")
            if fresh:
                row = _preflight(engine)
            # Only the real pair arm owns the persistent history and carried path.
            original = json.loads(json.dumps(engine.plan(), allow_nan=False))
            for key in ("status", "grid_root", "word", "target", "decision_id", "decision_version",
                        "exploration_choice", "last_feedback", "measured_cells", "veto", "scored"):
                check(original[key] == ref[key], f"pair replay diverged at v{i} in {key}")
            if fresh:
                row["recorded_pair_end"] = ref["exploration_choice"]["end"]
                rows.append(row)
                print(f"verified v{i}", file=sys.stderr, flush=True)
    check(tuple(r["version"] for r in rows) == RESELECT, "incomplete replay")
    sources = [SRC/"scout_exploration"/"scout_exploration"/(s+".py") for s in ("policy", "path_value")]
    sources += [SRC/"scout_navigation"/"scout_navigation"/(s+".py") for s in ("engine", "roadmap")]
    return dict(scope="Offline rankings on recorded pair prefixes, no alternative execution",
                archive_sha256=info["sha256"], paired_frames=info["count"], policies=ARMS,
                sources={str(p.relative_to(SRC)): sha256(p.read_bytes()).hexdigest() for p in sources},
                matched_pair_history=True, decisions=rows)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    print(json.dumps(run(cli.parse_args().folder), ensure_ascii=False, allow_nan=False, indent=2))
