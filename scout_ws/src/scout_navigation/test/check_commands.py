"""Cross-check already recorded simulation commands. No planner or controller is started."""
import argparse
from collections import Counter
import json
from math import cos, dist, sin
from pathlib import Path
import sqlite3

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path as Route
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from scout_navigation.engine import check_motion, quantize, support_counts, swept_cells
from scout_navigation.motion import advance, angle, centre, geometry, name
from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_navigation.terrain import Mission
from readers import enumerate_readers


def events(directory):
    kinds = {"/scout/odom": Odometry, "/scout/ht": GridMap,
             "/scout/navigation_status": String, "/scout/path": Route}
    partial = {}
    for db in sorted(directory.glob("*.db3")):
        conn = sqlite3.connect(db.resolve().as_uri()+"?mode=ro", uri=True)
        try:
            for topic, data in conn.execute(
                    """SELECT topics.name, messages.data FROM messages JOIN topics
                       ON topics.id=messages.topic_id WHERE topics.name IN (?,?,?,?)
                       ORDER BY messages.timestamp,messages.id""", tuple(kinds)):
                cls = kinds[topic]
                record = deserialize_message(data, cls)
                if cls == String:
                    record = json.loads(record.data)
                    ns = record["stamp_ns"]
                else:
                    ns = stamp_ns(record.header)
                group = partial.setdefault(ns, {})
                assert cls not in group, f"duplicate {topic} @ {ns}"
                group[cls] = record
                if len(group) == 4:
                    yield ns, partial.pop(ns)
        finally:
            conn.close()


def verify(directory):
    m, previous, old_cmd = None, None, None
    stats = Counter()
    first_measured = None
    for ns, group in events(directory):
        grid, od, route, row = (group[cls] for cls in (GridMap, Odometry, Route, String))
        measured = xytheta(od.pose.pose)
        assert grid.header.frame_id == od.header.frame_id == route.header.frame_id == "map"
        assert row["plan_ns"] == row["stamp_ns"] == ns
        assert od.child_frame_id == "base_footprint"
        if previous is not None:
            assert ns == m.ns + 100_000_000, "missed an observation"
            # The completed motion must have been allowed on the map which
            # actually issued it, before ingesting the newly taken scan.
            delta = dist(measured[:2], previous[:2])
            yaw = angle(measured[2]-previous[2])
            ds = ((measured[0]-previous[0])*cos(previous[2])
                  +(measured[1]-previous[1])*sin(previous[2]))
            action = (ds, 0.) if delta > 1.e-8 else (0., yaw)
            end = advance((*previous, 0), action)
            assert dist(end[:2], measured[:2]) < 1.e-7 and abs(angle(end[2]-measured[2])) < 1.e-7
            if delta > 1.e-8 or abs(yaw) > 1.e-8:
                assert old_cmd and name(action) == old_cmd[0]
                assert delta <= old_cmd[1]+1.e-7 and abs(yaw) <= old_cmd[2]+1.e-7
                assert check_motion(m.layer, (*previous, 0), action)[0] == "ok"
                body, gates = geometry((0.,0.), (*previous,0), action)
                expected = enumerate_readers(previous, measured, old_cmd[0])
                assert expected <= gates, (ns, expected-gates)
                stats["independently_checked_execution_gates"] += len(expected)
                counts = support_counts(m, body, "")
                assert not counts["unsupported_cells"] and not counts["hard_cells"]
                stats["moving_steps"] += 1
                stats["angle_rad"] += abs(yaw)
                stats["distance_m"] += delta
                if counts["prior_cells"]:
                    stats["steps_using_prior_support"] += 1
                else:
                    stats["steps_fully_measured"] += 1
                    if first_measured is None:
                        first_measured = ns
                stats["scored_gate_reads"] += sum(k[:2] in m.scores for k in gates)
                stats["prior_gate_reads"] += sum(k[:2] not in m.scores for k in gates)
            else:
                stats["stationary_steps"] += 1
        previous = measured
        root = (*quantize(measured), 0)
        if m is None:
            m = Mission("verify", root, sim_prior=True, start_xy=(0., 0.))
        m.ingest_ht(decode_grid(grid), task=m.task, parent=m.version, root=root)
        assert row["version"] == m.version
        assert row["measured_cells"] == len(m.measured_seen)
        poses = [xytheta(p.pose) for p in route.poses]
        old_cmd = None
        assert len(poses) == row["path_poses"]
        assert bool(poses) == row["ok"]
        stats["matched_pages"] += 1
        if not poses:
            stats["withdrawn_or_empty"] += 1
            continue
        assert dist(poses[0][:2], measured[:2]) < 1.e-7
        assert abs(angle(poses[0][2]-measured[2])) < 1.e-7
        word = row["word"]
        keys = set()
        body = swept_cells(poses, word, keys)
        expected = set()
        for a,b,c in zip(poses, poses[1:], word):
            expected.update(enumerate_readers(a,b,c))
        assert expected <= keys, (ns, expected-keys)
        stats["independently_checked_plan_gates"] += len(expected)
        assert all(q in m.layer.support for q in body)
        assert all(key[:2] in m.layer.support and centre(key) in m.layer.support for key in keys)
        assert m.layer.gates(keys)[0] == "ok"
        stats["checked_paths"] += 1
        if len(poses) > 1:
            old_cmd = (word[0], dist(poses[0][:2], poses[1][:2]),
                       abs(angle(poses[0][2]-poses[1][2])))
    if not m:
        raise ValueError("No matched simulator observations")
    return dict(source=directory.parent.name, through_ns=m.ns, final_pose=previous,
                first_fully_measured_step_ns=first_measured,
                coverage_cells=len(m.measured_seen), **stats)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    print(json.dumps(verify(parser.parse_args().directory), allow_nan=False))
