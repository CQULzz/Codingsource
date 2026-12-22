"""Export independent navigation results for the real moving replay, without ROS or CUDA.

From scout_ws: python3 -B tools/inspect_scout/plan.py single
               python3 -B tools/inspect_scout/plan.py sequence
               python3 -B tools/inspect_scout/plan.py registered
Single uses frame 48 only. Sequence uses 1,4,8,...,80 and locks the first
verified automatic target. No trajectory command is applied to the recording.
Registered uses all 64 consecutive scans with required hard and fresh masks.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

WS = Path(__file__).resolve().parents[2]
SRC = WS / "src/scout_navigation"
DATA = WS / "evidence/perception"
OUT = WS / "evidence/visual"
sys.path.insert(0, str(SRC))
from scout_navigation import lattice, world
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine, check_motion
from scout_navigation.motion import advance, angle


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(condition, error):
    if not condition:
        raise ValueError(error)


def audit_arc(edge, mission):
    require(edge["version"] == mission.version, "stale arc")
    state = edge["start"]
    checked = mission.layer.replay(state, edge["word"], audit=True)
    require(checked["ok"] and checked["end"] == edge["end"] and
            checked["ns"] == edge["ns"] and checked["prior_checks"] == 0, "arc audit")
    arc = [world(state)]
    for char in edge["word"]:
        state = lattice.next_state(state, char)
        arc.append(world(state))
    require(state == edge["end"], "arc endpoint")
    return arc


def same_pose(a, b):
    return math.dist(a[:2], b[:2]) < 1e-8 and abs(angle(a[2]-b[2])) < 1e-8


def validate(engine, row):
    mission = engine.mission
    require(row["prior_cells"] == row["prior_checks"] == 0, "unexpected prior")
    if not row["ok"]:
        require(not (engine.path or engine.hubs or engine.word), "stale path")
        return None
    require(engine.path and len(engine.path) == len(engine.word)+1 and
            same_pose(engine.path[0], engine.measured) and
            same_pose(engine.path[-1], engine.target), "path endpoints")
    state = engine.measured
    for idx, cmd in enumerate(engine.bridge["actions"], 1):
        require(check_motion(mission.layer, state, cmd)[0] == "ok", "ingress audit")
        state = advance(state, cmd)
        require(same_pose(state, engine.path[idx]), "ingress mismatch")
    require(same_pose(state, world(mission.root)), "discontinuous ingress")
    result = engine.result
    proof = mission.layer.replay(mission.root, result["word"], audit=True)
    require(proof["ok"] and proof["end"] == result["end"] and
            proof["ns"] == result["ns"] and not proof["prior_checks"], "route audit")
    require(math.isclose(row["path_m"], sum(math.dist(a[:2], b[:2])
            for a, b in zip(engine.path, engine.path[1:])), abs_tol=5.1e-6), "distance")
    return proof


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("single", "single_goal", "sequence", "registered"))
    args = parser.parse_args()
    single = args.mode in ("single", "single_goal")
    registered = args.mode == "registered"
    dataset = "registered" if registered else "moving"
    goal = f"0.08,4.36,{math.pi/2}" if args.mode == "single_goal" else "auto"
    frames = (48,) if single else (1, *range(4, 81, 4))
    if registered:
        frames = range(1, 65)
    engine = Engine(goal, sim_prior=False)
    code = {str(Path(mod.__file__).relative_to(WS)): sha(Path(mod.__file__))
            for name, mod in tuple(sys.modules.items())
            if name == "scout_navigation" or name.startswith("scout_navigation.")}
    code[str(Path(__file__).resolve().relative_to(WS))] = sha(Path(__file__).resolve())
    dest = OUT / (args.mode + ".jsonl")
    OUT.mkdir(parents=True, exist_ok=True)
    locked = None
    with (DATA / f"{dataset}.jsonl").open() as log, dest.open("w") as dst:
        header = json.loads(next(log))
        prev_ns = -1
        for frame in frames:
            # Stop exactly at this scan. Never inspect a later observation for goal selection.
            for line in log:
                record = json.loads(line)
                require(prev_ns < record["ns"] and record["frame"] <= frame, "scan order")
                require(not registered or record["frame"] == frame, "nonconsecutive scan")
                prev_ns = record["ns"]
                if record["frame"] == frame:
                    break
            else:
                raise ValueError(f"missing scan {frame}")
            path = DATA / dataset / f"frame_{frame:04}.npz"
            packet, root = load_packet(path)
            require(int(packet["ns"]) == record["ns"] and
                    np.array_equal(root, record["root_m"]), "timestamp or pose mismatch")
            require(int(packet["me"].sum()) == record["measured"] and
                    int((packet["me"] & packet["v"]).sum()) == record["scored"] and
                    int(packet["ob"].sum()) == record["obstacles"], "map mismatch")
            if registered:
                for name, parent in (("hard", "ob"), ("fresh", "me")):
                    require(name in packet and packet[name].dtype.kind == "b" and
                            packet[name].shape == packet[parent].shape and
                            not (packet[name] & ~packet[parent]).any() and
                            int(packet[name].sum()) == record[name], f"invalid {name} mask")
            request = engine.goal
            engine.ingest(packet, root)
            row = engine.plan()
            require(row["stamp_ns"] == record["ns"] and
                    np.array_equal(row["measured_pose"][:3], root), "planner sync")
            proof = validate(engine, row)
            graph = engine.graph
            good = [e for e in graph.edges.values() if e["ok"]]
            arcs = [audit_arc(e, engine.mission) for e in good]
            require(len(arcs) == row["good_arcs"] and
                    len(graph.unvisited) == row["unvisited_sites"], "graph summary")
            if not single and row["ok"] and locked is None:
                locked = frame
                engine.goal = tuple(engine.target)
            if registered:
                # Native arrays decrease along both map axes. Keep output in integer world cells.
                x, y = (round(float(a) / lattice.S) + 120 for a in packet["xy"][:2])
                i, j = np.nonzero(packet["me"])
                measured = set(zip((x-i).tolist(), (y-j).tolist()))
                veto = measured & engine.mission.veto
                require(not (veto & engine.mission.direct) and
                        measured - veto <= engine.mission.direct, "direct/veto overlap")
                row.update(hard=record["hard"], fresh=record["fresh"], veto_on_me=sorted(veto))
            row.update(frame=frame, archive=dataset + "/" + path.name, bag=header["bag"],
                       mode=args.mode, requested_goal=request, locked_at=locked,
                       file_sha256=sha(path), code_sha256=code, route_audit=proof,
                       path=engine.path, waypoints=engine.hubs, site_count=row["sites"],
                       sites=list(graph.sites.values()), unvisited=sorted(graph.unvisited),
                       arcs=arcs, feedback=graph.feedback, arc_words=[e["word"] for e in good],
                       arc_methods=[e["method"] for e in good])
            print(json.dumps(row, allow_nan=False, separators=(",", ":")), file=dst, flush=True)
            print(frame, row["status"], row["target"], row["path_m"], row["site_count"],
                  row["unvisited_sites"], row["good_arcs"], row["changes"], flush=True)


if __name__ == "__main__":
    main()
