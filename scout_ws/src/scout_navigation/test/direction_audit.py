"""Controlled score ablation on chronological real HT observations.

The proposed routes never drive the recorded vehicle. Each alternative keeps
the same vehicle model, evidence masks, search budgets and requested pose.
"""
import argparse
from hashlib import sha256
from inspect import signature
import json
from pathlib import Path

import numpy as np

from readers import enumerate_readers
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine, swept_cells
from scout_navigation.lattice import S
from scout_navigation.motion import centre
from scout_navigation.roadmap import Roadmap


def inspect_route(arm, engine, reference):
    d = engine.result
    if not d["ok"]:
        return dict(available=False, reason=d["status"], why=d.get("why"),
                    stats=d.get("stats"), ingress_failure=engine.why)
    m = reference.mission
    cells, keys, failures, asymmetric = set(), set(), [], []
    for i, (a, b, cmd) in enumerate(zip(engine.path, engine.path[1:], engine.word)):
        readers = set()
        body = swept_cells((a, b), cmd, readers)
        independent = enumerate_readers(a, b, cmd)
        assert readers == independent, (arm, i, readers ^ independent)
        assert all(xy in m.direct and xy not in m.veto for xy in body)
        cells.update(body)
        for x, y, k, threshold in sorted(independent):
            key = (x, y, k, threshold)
            if key in keys:
                continue
            keys.add(key)
            assert (x,y) in m.direct and centre(key) in m.direct
            raw = m.scores[x,y]
            minimum, maximum = int(np.argmin(raw)), int(np.argmax(raw))
            details = dict(index=i, command=cmd, start=a, end=b, front_cell=[x, y],
                           front_m=[x*S, y*S], centre_cell=centre(key), channel=k,
                           direction_deg=45*k, threshold=threshold/100,
                           selected=float(raw[k]), lowest_channel=minimum,
                           highest_channel=maximum, all_scores=raw.tolist())
            if float(raw[k]) < threshold/100:
                failures.append(details)
            elif float(raw[minimum]) < threshold/100:
                asymmetric.append(details)
    if arm != "maximum":
        assert not failures, f"Unexpected directional violation in {arm}"
    physical = m.layer.gates(keys)[0] == "ok"
    assert physical == (not failures)
    return dict(available=True, word=engine.word, trajectory=engine.path,
                swept_measured_cells=len(cells), directional_gates=len(keys),
                independent_readers_matched=True,
                original_direction_test_passed=physical,
                chosen_pass_other_direction_fails=len(asymmetric), original_failures=len(failures),
                different_direction_examples=asymmetric[:3], violation_examples=failures[:3])


def run(paths, goal):
    # The automatic selector is a separate, causal source of one common goal.
    # No search, failure, or solution cache from it can enter any measured arm.
    selector = Engine("auto") if goal == "auto" else None
    arms = {k: Engine("" if selector else goal) for k in ("directional", "minimum", "maximum")}
    first_goal = None if selector else 1
    hashes, success, events = [], [], []
    for page, f in enumerate(paths, 1):
        source, xyz = load_packet(f)
        hashes.append(sha256(f.read_bytes()).hexdigest())
        if selector and first_goal is None:
            selector.ingest(source, xyz)
            if selector.plan()["auto_locked"]:
                first_goal = page
                for e in arms.values():
                    e.goal = selector.goal
        table, audit = {}, {}
        for key, e in arms.items():
            packet = source.copy()
            if key != "directional":
                scalar = (np.min if key == "minimum" else np.max)(source["s"], axis=0)
                packet["s"] = np.broadcast_to(scalar, source["s"].shape)
            e.ingest(packet, xyz)
            row = e.plan()
            table[key] = {k: row.get(k) for k in (
                "status","ok","stats","word","path_m","path_poses","connectors",
                "measured_pose","requested_goal","planned_end","grid_root",
                "direct","scored","veto","why","sites","poses","prior_cells")}
            witness = inspect_route(key, e, arms["directional"])
            audit[key] = witness
            assert not row["prior_cells"]
            for field in ("direct", "scored", "veto", "measured_pose", "requested_goal"):
                assert row.get(field) == table["directional"][field]
            if row["ok"]:
                assert np.allclose(row["planned_end"], row["requested_goal"], rtol=0., atol=1e-8)
        events.append(dict(version=page, stamp_ns=e.mission.ns,
                           status={k:row["status"] for k,row in table.items()}))
        if any(item["ok"] for item in table.values()) or f == paths[-1]:
            success.append(dict(archive=f.name, version=e.mission.version, stamp_ns=e.mission.ns,
                                results=table, original_ht_audit=audit))
    return dict(scope="fixed recorded trajectory, no physical safety or superiority claim",
                input_files=len(paths), input_hashes=hashes, goal=goal,
                first_goal_page=first_goal, common_goal=arms["directional"].goal,
                chronological_status=events,
                budgets={k:v.default for k,v in signature(Roadmap.plan).parameters.items()
                         if k in ("max_edges", "max_hybrid", "hybrid_cap", "astar_cap")},
                witnessed_pages=success)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("files", nargs="+", type=Path)
    p.add_argument("--goal", default="0.08,4.36,1.5707963267948966")
    a = p.parse_args()
    print(json.dumps(run(a.files, a.goal), allow_nan=False, indent=2))
