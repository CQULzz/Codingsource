"""ROS contract check on archived GPU observations, including RViz's goal message."""
import argparse
from array import array
import json
from pathlib import Path as File
import time
import numpy as np
import rclpy
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray, Header, MultiArrayDimension, String
from visualization_msgs.msg import MarkerArray

from scout_navigation.audit import load_packet
from scout_navigation.messages import stamped, xytheta, stamp_ns
from scout_navigation.node import reliable


def wrap(packet, root):
    h = Header(frame_id="map")
    h.stamp.sec, h.stamp.nanosec = divmod(int(packet["ns"]), 10**9)
    od = Odometry(header=h, child_frame_id="base_footprint")
    od.pose.pose = stamped(h, root, 0.).pose
    out = GridMap(header=h)
    out.info.resolution = .04
    out.info.length_x = out.info.length_y = 241*.04
    out.info.pose.orientation.w = 1.
    out.info.pose.position.x, out.info.pose.position.y = map(float, packet["xy"][:2])
    layers = [(k, packet[k]) for k in ("h", "ph", "me", "v", "ob", "hard", "fresh") if k in packet]
    layers.extend((f"s{i}", a) for i, a in enumerate(packet["s"]))
    for key, a in layers:
        layer = Float32MultiArray()
        layer.layout.dim = [MultiArrayDimension(label="column_index", size=241, stride=241**2),
                            MultiArrayDimension(label="row_index", size=241, stride=241)]
        layer.data = array("f", np.asarray(a.T, dtype="<f4").tobytes())
        out.layers.append(key)
        out.data.append(layer)
    return out, od


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("files", nargs="+", type=File)
    p.add_argument("--goal", help="send an interactive goal after the first page")
    args = p.parse_args()
    rclpy.init()
    n = rclpy.create_node("scout_navigation_contract_reader")
    try:
        ht = n.create_publisher(GridMap, "/scout/ht", reliable())
        odo = n.create_publisher(Odometry, "/scout/odom", reliable())
        cmd = n.create_publisher(PoseStamped, "/goal_pose", 1)
        incoming = {}
        for name, kind in [("navigation_status", String), ("path", Path),
                           ("roadmap", MarkerArray), ("actions", String)]:
            n.create_subscription(kind, "/scout/"+name,
                                  lambda msg, key=name: incoming.update({key: msg}), reliable())

        def wait(until):
            start = time.monotonic()
            while not until():
                if time.monotonic()-start > 30:
                    raise TimeoutError(f"Missing ROS output. Received {list(incoming)}")
                rclpy.spin_once(n, timeout_sec=.1)
        wait(lambda: all(t.get_subscription_count() for t in (ht, odo, cmd)))

        def check(label):
            wait(lambda: len(incoming) == 4)
            record = json.loads(incoming["navigation_status"].data)
            controls = json.loads(incoming["actions"].data)
            route = incoming["path"]
            xyz = [xytheta(v.pose) for v in route.poses]
            assert stamp_ns(route.header) == stamp_ns(grid.header) == record["stamp_ns"]
            assert len(xyz) == record["path_poses"]
            assert len(xyz) == (len(controls["word"])+1 if controls["ok"] else 0)
            if xyz:
                assert np.allclose(xyz[0], root, rtol=0., atol=1e-8)
            record.update(input=label, route=xyz, markers=[
                (v.ns, len(v.points)) for v in incoming["roadmap"].markers])
            print(json.dumps(record, allow_nan=False), flush=True)
            incoming.clear()
        for i, src in enumerate(args.files):
            packet, root = load_packet(src)
            grid, odom = wrap(packet, root)
            odo.publish(odom)
            ht.publish(grid)
            check(src.name)
            if i == 0 and args.goal:
                cmd.publish(stamped(grid.header, tuple(map(float, args.goal.split(","))), 0.))
                check("interactive_goal")
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
