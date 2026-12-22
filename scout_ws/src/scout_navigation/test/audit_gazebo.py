"""Re-evaluate recorded simulator inputs against the current stack, without a controller."""
import argparse
import json
from pathlib import Path
import sqlite3
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scout_navigation.engine import Engine
from scout_navigation.messages import decode_grid, stamp_ns, xytheta


def inputs(directory):
    dbs = sorted(directory.glob("*.db3"))
    if not dbs:
        raise ValueError("no sqlite3 observations")
    pairs = {}
    for db in dbs:
        conn = sqlite3.connect(db.resolve().as_uri()+"?mode=ro", uri=True)
        try:
            query = """SELECT topics.name, messages.data FROM messages JOIN topics
                       ON topics.id=messages.topic_id WHERE topics.name IN ('/scout/odom','/scout/ht')
                       ORDER BY messages.timestamp,messages.id"""
            for topic, data in conn.execute(query):
                cls = Odometry if topic == "/scout/odom" else GridMap
                msg = deserialize_message(data, cls)
                ns = stamp_ns(msg.header)
                pair = pairs.setdefault(ns, {})
                pair[cls] = msg
                if len(pair) == 2:
                    yield pairs.pop(ns)
        finally:
            conn.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--goal", required=True)
    args = parser.parse_args()
    engine = Engine(args.goal, sim_prior=True)
    for pair in inputs(args.directory):
        od, grid = pair[Odometry], pair[GridMap]
        v = od.twist.twist.linear.x
        engine.ingest(decode_grid(grid), xytheta(od.pose.pose),
                      gear=(1 if v>0 else -1) if abs(v)>.025 else None)
        result = engine.plan()
        result["source"] = "recorded_simulation_no_control"
        print(json.dumps(result, allow_nan=False), flush=True)
