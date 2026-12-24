"""One ROS process owns the mission, goals, roadmap, and replanning."""
import json
from collections import OrderedDict
from math import isfinite
from time import perf_counter

import rclpy
from geometry_msgs.msg import PoseStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.serialization import serialize_message
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray

from . import grid_backend
from .engine import Engine, swept_cells
from .handoff import Handoff, check_options
from .messages import (RoadmapBuffer, RouteBuffer, TrajectoryBuffer, decode_grid, markers,
                       observed, path, prior_marker, stamp_ns, stamped, xytheta)


def reliable(depth=1, durable=True):
    return QoSProfile(depth=depth, durability=(DurabilityPolicy.TRANSIENT_LOCAL
                                              if durable else DurabilityPolicy.VOLATILE))


def record(row):
    return String(data=json.dumps(row, allow_nan=False, separators=(",", ":")))


class DispatchError(Exception):
    """A writer may already have delivered a command. Never issue a replacement ACK."""


def prepared(out, messages):
    """Check every key, ROS type and serialization before registering a dispatch."""
    batch = []
    for key, msg in messages.items():
        writer = out[key]
        if not isinstance(msg, getattr(writer, "msg_type", type(msg))):
            raise TypeError("wrong ROS message type for " + key)
        payload = serialize_message(msg)
        # A Humble publisher accepts serialized CDR. Other transports keep
        # the typed message interface. Never serialize again after dispatch.
        batch.append((key, writer, payload if type(writer) is Publisher else msg))
    return batch


def replay_revision(node):
    """Number output sets separately when multiple requests use the same map."""
    if getattr(node, "_sent_map", None) == node.last:
        return node._view_revision + 1
    return 0


def dispatch(node, batch, log=None):
    """Transport errors are fatal. A partial publication cannot be rolled back."""
    if getattr(node, "handoff", None) and getattr(node, "_sent_map", None) == node.last:
        raise DispatchError(f"duplicate exploration dispatch for map {node.last}")
    if not node.sim:
        node._view_revision = replay_revision(node)
    node._sent_map = node.last
    try:
        for key, writer, message in batch:
            writer.publish(message)
        if log is not None:
            key = "log"
            node.get_logger().info(log)
    except Exception as exc:
        node._uncertain_map = node.last
        error = f"Dispatch failed at {key} on map {node.last}. Delivery may be partial, stopping without reissue"
        try:
            node.get_logger().error(error)
        finally:
            raise DispatchError(error) from exc


class Planner(Node):
    def __init__(self):
        super().__init__("scout_planner")
        def param(name, default):
            return self.declare_parameter(name, default).value
        self.frame = param("frame_id", "map")
        self.sim = param("sim_prior", False)
        goal, mode = param("default_goal", ""), param("mode", "navigation")
        options = dict(sim_prior=self.sim, mode=mode, policy=param("policy", "pair"),
                       search_profile=param("search_profile", "baseline"),
                       prefix_profile=param("prefix_profile", "progress"),
                       update_profile=param("update_profile", "full"),
                       scanner_profile=param("scanner_profile", ""),
                       recovery_profile=param("recovery_profile", "none"),
                       terminal_profile=param("terminal_profile", "none"))
        self.relay_profile = param("relay_profile", "off")
        incremental_low = param("incremental_low", False)
        if type(incremental_low) is not bool:
            raise ValueError("incremental_low must be a bool")
        if incremental_low:
            if (self.sim is not True or self.context.get_domain_id() != 77
                    or self.get_parameter("use_sim_time").value is not True
                    or self.relay_profile != "off"):
                raise ValueError("incremental_low requires ordinary AEDE domain 77 with simulated time")
            options.update(incremental_low=True, aede_scene=param("aede_scene", ""))
        exploration = self.sim and mode == "exploration"
        return_profile = param("return_profile", "progress")
        if exploration and options["prefix_profile"] != "progress":
            raise ValueError("exploration requires prefix_profile:=progress, use return_profile for timed return")
        delay = check_options(param("return_after_s", "0"), self.relay_profile,
                              exploration=exploration, policy=options["policy"],
                              return_profile=return_profile, scene=param("return_scene", ""),
                              search=options["search_profile"], update=options["update_profile"], goal=goal)
        if (delay or self.relay_profile != "off") and (
                self.context.get_domain_id() != 77 or not self.get_parameter("use_sim_time").value):
            raise ValueError("exploration handoff requires local AEDE domain 77 and simulated time")
        self.handoff = (Handoff(delay, return_profile)
                        if exploration and self.context.get_domain_id() == 77 else None)
        if self.relay_profile == "off":
            self.e = Engine(goal, **options)
        else:
            from scout_exploration.runtime import make_engine
            self.e = make_engine(goal, relay_profile=self.relay_profile, **options)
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
        # Only the real publisher receives immutable pre-serialized bytes.
        # Typed transports and tests may retain earlier message objects.
        self._route_buffer = RouteBuffer() if type(self.out["path"]) is Publisher else None
        self._trajectory_buffer = (TrajectoryBuffer() if type(self.out["trajectory"]) is Publisher
                                   else None)
        self._roadmap_buffer = (RoadmapBuffer() if type(self.out["roadmap"]) is Publisher
                                else None)
        self.create_subscription(GridMap, "/scout/ht", self.grid, reliable(3))
        self.create_subscription(Odometry, "/scout/odom", self.odom, reliable(64, not self.sim))
        self.create_subscription(PoseStamped, param("goal_topic", "/goal_pose"), self.goal, 5)
        if self.sim:
            self.create_subscription(String, "/scout/execution_status", self.execution, reliable(8))
        # Subscriptions already exist. Prepare the static geometry before
        # spinning so the first usable site cannot stall a live map callback.
        started = perf_counter()
        grid_backend.prepare_geometry()
        setup_ms = (perf_counter() - started)*1000
        self.get_logger().info(f"Waiting for matched GridMap and odometry, frame={self.frame} "
                               f"mode={self.e.mode} search_profile={self.e.search_profile} sim_prior={self.sim} "
                               f"grid_backend={'native' if grid_backend.ops is not None else 'python'} "
                               f"geometry_setup_ms={setup_ms:.2f}")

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
            if self.sim and getattr(self, "handoff", None):
                self.handoff.on_map(self.e, height=self.z)
            self.publish()
        except (ValueError, KeyError, RuntimeError, ImportError, AssertionError, TypeError, OverflowError) as exc:
            self.reject(exc)

    def execution(self, msg):
        try:
            event = json.loads(msg.data)
            if getattr(self, "relay_profile", "off") != "off":
                if (not isinstance(event, dict) or type(event.get("path_stamp_ns")) is not int
                        or type(event.get("source_version")) is not int):
                    # Path may precede ACK. An unbound status cannot authorize a relay.
                    return
                self.e.feedback(event["state"], event["path_stamp_ns"], event["source_version"])
            else:
                self.e.feedback(event["state"], int(event["path_stamp_ns"]),
                                event.get("source_version", event.get("version")))
        except (ValueError, KeyError, TypeError, ImportError) as exc:
            self.get_logger().error(f"Execution feedback rejected: {exc}")

    def goal(self, msg):
        try:
            if msg.header.frame_id != self.frame:
                raise ValueError("goal must be in "+self.frame)
            target = xytheta(msg.pose)
            if self.sim and getattr(self, "handoff", None):
                self.handoff.request(self.e, target)
                return
            self.e.manual_goal(target)
            if self.sim and self.e.path:
                self.e.feedback("invalidated")
            if self.e.mission and self.e.mission.ns == self.last:
                self.publish()
        except (ValueError, KeyError, RuntimeError, ImportError, AssertionError, TypeError, OverflowError) as exc:
            # Invalid user input cancels a previous goal, including a queued
            # automatic selection. It may never silently resume on the next scan.
            if self.sim and getattr(self, "handoff", None):
                self.handoff.request(self.e, "", str(exc))
                self.get_logger().error(f"Invalid goal: {exc}")
                return
            self.e.manual_goal("")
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
        if getattr(self, "_uncertain_map", None) == self.last:
            raise DispatchError(f"cannot retract a partial dispatch on map {self.last}") from exc
        self.get_logger().error(str(exc))
        if self.sim and getattr(self, "handoff", None):
            self.e.interrupt_exploration("input_rejected")
        self.e.path, self.e.hubs, self.e.word = [], [], ""
        self.e.issued_ns = self.e.issued_version = None
        h = self.issue_header()
        row = dict(status="input_rejected", why=str(exc), ok=False, stamp_ns=self.last,
                   search_profile=self.e.search_profile,
                   plan_ns=stamp_ns(h), version=self.e.mission.version if self.e.mission else 0,
                   word="", path_poses=0)
        if self.sim and getattr(self, "handoff", None):
            self.handoff.annotate(row)
        refusal = record(row)
        messages = dict(path=Path(header=h), global_path=Path(header=h), actions=refusal)
        if getattr(self, "_roadmap_visible", False):
            # The last measured track is historical evidence. Clear only the proposed geometry.
            for topic in ("roadmap", "exploration_targets"):
                messages[topic] = MarkerArray(markers=[Marker(header=h, action=Marker.DELETEALL)])
        if not self.sim:
            if self.e.mission and self.e.mission.ns == self.last:
                row.update(map_ns=self.last, replay_revision=replay_revision(self))
            else:
                row["unmatched_input"] = True
        messages["navigation_status"] = record(row) if not self.sim else refusal
        dispatch(self, prepared(self.out, messages))
        self._roadmap_visible = False

    def publish(self):
        e, h = self.e, self.header
        row = e.plan()
        issue = self.issue_header()
        row.update(map_ns=self.last, plan_ns=stamp_ns(issue))
        if self.sim and getattr(self, "handoff", None):
            self.handoff.annotate(row, e.mission)
        if not self.sim:
            row["replay_revision"] = replay_revision(self)
        geometry = getattr(self, "_roadmap_buffer", None)
        roadmap, candidates = (geometry.update(h, e, self.z+.13) if geometry is not None
                               else markers(h, e, self.z+.13))
        if self.sim and row.get("prior_cells"):
            # The body envelope and directional readers have different support tests.
            body = swept_cells(e.path, e.word) if row.get("swept_prior_cells") else ()
            mark = prior_marker(h, e.mission, self.z+.18, body)
            roadmap.markers.append(mark)
            row["prior_sweep_marked"] = len(mark.points)
        history = getattr(self, "_trajectory_buffer", None)
        trajectory = (history.update(h, e.trajectory, self.z+.06) if history is not None
                      else path(h, e.trajectory, self.z+.06))
        messages = dict(observed=observed(h, e.mission, self.z-.02),
                        untraversed=observed(h, e.mission, self.z+.01, undriven=True),
                        trajectory=trajectory, roadmap=roadmap,
                        exploration_targets=candidates)
        if e.target is not None:
            messages["goal"] = stamped(h, e.target, self.z+.15)
        route = getattr(self, "_route_buffer", None)
        local_path = route.update(issue, e.path, self.z) if route is not None else path(issue, e.path, self.z)
        messages.update(global_path=path(issue, e.hubs, self.z+.16),
                        actions=record({k: row[k] for k in ("stamp_ns", "plan_ns", "version", "ok", "word")}),
                        path=local_path, navigation_status=record(row))
        log = (f"v{row['version']} t={self.last} {row['status']}, "
               f"{row['sites']} hubs, {row['path_poses']} poses, "
               f"{row['map_ms']:.0f}+{row['planner_ms']:.0f} ms")
        batch = prepared(self.out, messages)
        e.issued_ns, e.issued_version = stamp_ns(issue), e.mission.version
        bind = getattr(e, "bind_issue", None)
        if bind is not None:
            bind(e.issued_ns, e.issued_version)
        dispatch(self, batch, log)
        self._roadmap_visible = True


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
