"""One ROS process owns the mission, goals, roadmap, and replanning."""
import json
from collections import OrderedDict
from math import isfinite

import rclpy
from geometry_msgs.msg import PoseStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Header, String
from visualization_msgs.msg import MarkerArray

from .engine import Engine
from .messages import decode_grid, markers, observed, path, stamp_ns, stamped, xytheta


def reliable(depth=1, durable=True):
    return QoSProfile(depth=depth, durability=(DurabilityPolicy.TRANSIENT_LOCAL
                                              if durable else DurabilityPolicy.VOLATILE))


def record(row):
    return String(data=json.dumps(row, allow_nan=False, separators=(",", ":")))


class Planner(Node):
    def __init__(self):
        super().__init__("scout_planner")
        def param(name, default):
            return self.declare_parameter(name, default).value
        self.frame = param("frame_id", "map")
        self.sim = param("sim_prior", False)
        self.e = Engine(param("default_goal", ""), sim_prior=self.sim,
                        mode=param("mode", "navigation"), policy=param("policy", "pair"),
                        search_profile=param("search_profile", "baseline"),
                        prefix_profile=param("prefix_profile", "progress"),
                        update_profile=param("update_profile", "full"),
                        scanner_profile=param("scanner_profile", ""),
                        recovery_profile=param("recovery_profile", "none"),
                        terminal_profile=param("terminal_profile", "none"))
        if self.e.terminal_profile == "evidence" and self.context.get_domain_id() != 77:
            raise ValueError("terminal evidence requires the local AEDE simulation domain 77")
        if self.e.prefix_profile == "sensor" and self.context.get_domain_id() != 77:
            raise ValueError("sensor requires the local AEDE simulation domain 77")
        self.maps, self.odoms = OrderedDict(), OrderedDict()
        self.last = -1
        self.header = None
        self.z = 0.
        self.out = {key: self.create_publisher(kind, "/scout/"+key, reliable()) for key, kind in [
            ("path", Path), ("global_path", Path), ("trajectory", Path),
            ("observed", OccupancyGrid), ("untraversed", OccupancyGrid), ("roadmap", MarkerArray), ("goal", PoseStamped),
            ("exploration_targets", MarkerArray), ("actions", String), ("navigation_status", String)]}
        self.create_subscription(GridMap, "/scout/ht", self.grid, reliable(3))
        self.create_subscription(Odometry, "/scout/odom", self.odom, reliable(64, not self.sim))
        self.create_subscription(PoseStamped, param("goal_topic", "/goal_pose"), self.goal, 5)
        if self.sim:
            self.create_subscription(String, "/scout/execution_status", self.execution, reliable(8))
        self.get_logger().info(f"Waiting for matched GridMap and odometry, frame={self.frame} "
                               f"mode={self.e.mode} search_profile={self.e.search_profile} sim_prior={self.sim}")

    def grid(self, msg):
        self.join(msg, self.maps, 3)

    def odom(self, msg):
        self.join(msg, self.odoms, 160)

    def join(self, msg, cache, limit):
        ns = stamp_ns(msg.header)
        if ns <= self.last:
            return
        cache[ns] = msg
        while len(cache) > limit:
            cache.popitem(last=False)
        if ns not in self.maps or ns not in self.odoms:
            return
        grid, odom = self.maps.pop(ns), self.odoms.pop(ns)
        self.last = ns
        self.header = Header(frame_id=self.frame, stamp=grid.header.stamp)
        try:
            if grid.header.frame_id != self.frame or odom.header.frame_id != self.frame:
                raise ValueError("HT and odometry must both use the configured map frame")
            if odom.child_frame_id != "base_footprint":
                raise ValueError("expected a measured base_footprint pose")
            measured = xytheta(odom.pose.pose)
            self.z = odom.pose.pose.position.z
            v = odom.twist.twist.linear.x
            gear = (1 if v > 0. else -1) if isfinite(v) and abs(v) > .025 else None
            self.e.ingest(decode_grid(grid), measured, gear=gear)
            self.publish()
        except (ValueError, KeyError, RuntimeError, ImportError, AssertionError) as exc:
            self.reject(exc)

    def execution(self, msg):
        try:
            event = json.loads(msg.data)
            self.e.feedback(event["state"], int(event["path_stamp_ns"]),
                            event.get("source_version", event.get("version")))
        except (ValueError, KeyError, TypeError, ImportError) as exc:
            self.get_logger().error(f"Execution feedback rejected: {exc}")

    def goal(self, msg):
        try:
            if msg.header.frame_id != self.frame:
                raise ValueError("goal must be in "+self.frame)
            self.e.goal = xytheta(msg.pose)
            self.e.target_locked = False
            self.e.mode = "navigation"
            if self.sim and self.e.path:
                self.e.feedback("invalidated")
            if self.e.mission and self.e.mission.ns == self.last:
                self.publish()
        except (ValueError, KeyError, RuntimeError, ImportError, AssertionError) as exc:
            # Invalid user input cancels a previous goal, including a queued
            # automatic selection. It may never silently resume on the next scan.
            self.e.mode, self.e.goal, self.e.target = "navigation", "", None
            self.e.target_locked = False
            if self.header:
                self.reject(exc)
            else:
                self.get_logger().error(f"Invalid goal: {exc}")

    def issue_header(self):
        if self.sim:
            # The map timestamp is retained separately even if the clock has advanced.
            now = self.get_clock().now()
            if self.get_parameter("use_sim_time").value and now.nanoseconds >= self.last:
                return Header(frame_id=self.frame, stamp=now.to_msg())
        return self.header

    def reject(self, exc):
        self.get_logger().error(str(exc))
        self.e.path, self.e.hubs, self.e.word = [], [], ""
        self.e.issued_ns = self.e.issued_version = None
        h = self.issue_header()
        row = dict(status="input_rejected", why=str(exc), ok=False, stamp_ns=self.last,
                   search_profile=self.e.search_profile,
                   plan_ns=stamp_ns(h), version=self.e.mission.version if self.e.mission else 0,
                   word="", path_poses=0)
        for k in ("path", "global_path"):
            self.out[k].publish(Path(header=h))
        self.out["actions"].publish(record(row))
        self.out["navigation_status"].publish(record(row))

    def publish(self):
        e, h = self.e, self.header
        row = e.plan()
        issue = self.issue_header()
        row.update(map_ns=self.last, plan_ns=stamp_ns(issue))
        e.issued_ns, e.issued_version = stamp_ns(issue), e.mission.version
        roadmap, candidates = markers(h, e, self.z+.13)
        self.out["observed"].publish(observed(h, e.mission, self.z-.02))
        self.out["untraversed"].publish(observed(h, e.mission, self.z+.01, undriven=True))
        self.out["trajectory"].publish(path(h, e.trajectory, self.z+.06))
        self.out["roadmap"].publish(roadmap)
        self.out["exploration_targets"].publish(candidates)
        if e.target is not None:
            self.out["goal"].publish(stamped(h, e.target, self.z+.15))
        self.out["global_path"].publish(path(issue, e.hubs, self.z+.16))
        self.out["actions"].publish(record({k: row[k] for k in
                                             ("stamp_ns", "plan_ns", "version", "ok", "word")}))
        self.out["path"].publish(path(issue, e.path, self.z))
        self.out["navigation_status"].publish(record(row))
        self.get_logger().info(f"v{row['version']} t={self.last} {row['status']}, "
                               f"{row['sites']} hubs, {row['path_poses']} poses, "
                               f"{row['map_ms']:.0f}+{row['planner_ms']:.0f} ms")


def main(args=None):
    rclpy.init(args=args)
    node = Planner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
