"""Observe ROS output on the wire. Each JSON line is an independently received event."""
import json
import math
from pathlib import Path
import signal
import time

from geometry_msgs.msg import PoseStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import MarkerArray


def position(p):
    return [p.x, p.y, p.z]


def yaw(q):
    return math.atan2(2. * (q.w*q.z + q.x*q.y), 1. - 2. * (q.y*q.y + q.z*q.z))


def event(msg):
    out = {}
    if hasattr(msg, "header"):
        h = msg.header
        out.update(frame=h.frame_id, stamp_ns=h.stamp.sec * 10**9 + h.stamp.nanosec)
    if isinstance(msg, PointCloud2):
        out["points"] = msg.height * msg.width
    elif isinstance(msg, GridMap):
        out.update(layers=list(msg.layers), resolution=msg.info.resolution,
                   center=position(msg.info.pose.position))
        arrays = {name: np.asarray(layer.data) for name, layer in zip(msg.layers, msg.data)}
        for name in ("me", "ph", "v", "ob", "hard", "fresh"):
            if name in arrays:
                out[name] = int((arrays[name] > 0.5).sum())
        names = [f"s{i}" for i in range(8)]
        if all(name in arrays for name in names):
            scores = np.stack([arrays[name] for name in names])
            mask = np.isfinite(scores).all(axis=0)
            if "v" in arrays:
                mask &= arrays["v"] > 0.5
            if "ph" in arrays:
                mask &= arrays["ph"] > 0.5
            if "ob" in arrays:
                mask &= arrays["ob"] < 0.5
            out["all_eight_valid"] = int(mask.sum())
            out["direction_varies"] = int((np.ptp(scores[:, mask], axis=0) > 1e-5).sum())
    elif isinstance(msg, Odometry):
        out["xyz"] = position(msg.pose.pose.position)
        out["yaw"] = yaw(msg.pose.pose.orientation)
    elif isinstance(msg, PoseStamped):
        out["xyz"] = position(msg.pose.position)
        out["yaw"] = yaw(msg.pose.orientation)
    elif isinstance(msg, OccupancyGrid):
        out["marked_cells"] = int(np.count_nonzero(np.asarray(msg.data) == 100))
    elif isinstance(msg, MarkerArray):
        out["markers"] = [{"ns": m.ns, "type": m.type, "points": len(m.points)}
                          for m in msg.markers if m.action == m.ADD]
    elif isinstance(msg, RosPath):
        out["poses"] = len(msg.poses)
        if msg.poses:
            xyz = np.asarray([position(p.pose.position) for p in msg.poses])
            out.update(start=xyz[0].tolist(), end=xyz[-1].tolist(),
                       start_yaw=yaw(msg.poses[0].pose.orientation), end_yaw=yaw(msg.poses[-1].pose.orientation),
                       length_xy_m=float(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1).sum()))
    elif isinstance(msg, String):
        out["result"] = json.loads(msg.data)
    return out


class Audit(Node):
    def __init__(self):
        super().__init__("scout_audit")
        path = self.declare_parameter("output_file", "scout_audit.jsonl").value
        self.file = Path(path).open("x", encoding="utf-8", buffering=1) if path else None
        self.overlay = self.vehicle = None
        self.garage = self.declare_parameter("garage_display", False).value
        if self.declare_parameter("show_overlay", False).value:
            from rviz_2d_overlay_msgs.msg import OverlayText
            self.overlay = self.create_publisher(OverlayText, "/scout/coverage_display",
                                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            from scout_bringup.mission_display import MeasuredHistory, MissionDisplay
            self.display = MissionDisplay(self.declare_parameter("replay_display", False).value, self.garage)
            self.history = MeasuredHistory()
            self.chart = self.chart_timer = None
            self.chart_readers = 0
            self.repaint = False
            self.coverage = self.create_publisher(OverlayText, "/scout/measured_history",
                                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.highlight = self.create_publisher(MarkerArray, "/scout/selected_leg",
                                                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            if not self.garage:
                from scout_bringup.vehicle_display import VehicleView
                self.vehicle = VehicleView(self.display.replay)
                durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.body_pub = self.create_publisher(MarkerArray, "/scout/measured_vehicle", durable)
                self.goal_pub = self.create_publisher(MarkerArray, "/scout/current_goal", durable)
        qos = QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name, msg_type in (
            ("points", PointCloud2), ("elevation", PointCloud2), ("ht", GridMap),
            ("odom", Odometry), ("path", RosPath), ("global_path", RosPath),
            ("goal", PoseStamped), ("roadmap", MarkerArray), ("navigation_status", String),
            ("execution_status", String), ("exploration_targets", MarkerArray),
            ("untraversed", OccupancyGrid),
        ):
            # Body and translation annotations must use measured odometry, never a path.
            if not self.file and name not in ("navigation_status", "global_path") and not (name == "odom" and self.vehicle):
                continue
            self.create_subscription(msg_type, "/scout/" + name,
                                     lambda msg, topic=name: self.report(topic, msg),
                                     8 if name in ("points", "odom") else qos)
        if self.file:
            self.create_subscription(PoseStamped, "/goal_pose", lambda msg: self.report("goal_pose", msg), 1)

    def show_vehicle(self, result):
        if result is not None:
            body, goal = result
            self.body_pub.publish(body)
            self.goal_pub.publish(goal)

    def show_status(self, state):
        from rviz_2d_overlay_msgs.msg import OverlayText
        if self.vehicle:
            self.show_vehicle(self.vehicle.decide(state))
        lines = self.display.lines(state)
        text = "\n".join("  " + line for line in lines)
        ready = state.get("ok") or state["status"] == "waiting_goal"
        color = ColorRGBA(r=.89, g=.97, b=1., a=1.) if ready else ColorRGBA(r=1., g=.84, b=.63, a=1.)
        msg = OverlayText(action=OverlayText.ADD, width=328, height=23*len(lines)+9,
                          horizontal_distance=12, vertical_distance=12,
                          horizontal_alignment=OverlayText.LEFT, vertical_alignment=OverlayText.TOP,
                          font="Noto Sans CJK SC", text_size=10.5, line_width=1, text=text,
                          fg_color=color, bg_color=ColorRGBA(r=.035, g=.075, b=.13, a=.93))
        self.overlay.publish(msg)
        had_history = bool(self.history.samples)
        self.history.update(state)
        if had_history or self.history.samples:
            chart = OverlayText(
                action=OverlayText.ADD if self.history.samples else OverlayText.DELETE,
                width=350, height=106, horizontal_distance=12, vertical_distance=12,
                horizontal_alignment=OverlayText.RIGHT, vertical_alignment=OverlayText.BOTTOM,
                font="DejaVu Sans Mono", text_size=10., line_width=1, text=self.history.chart(),
                fg_color=ColorRGBA(r=.56, g=.98, b=.84, a=1.), bg_color=msg.bg_color)
            self.chart = chart if self.history.samples else None
            self.coverage.publish(chart)
            if self.chart_timer is None:
                from rclpy.clock import Clock, ClockType
                self.chart_timer = self.create_timer(.3, self.refresh_chart,
                                                     clock=Clock(clock_type=ClockType.STEADY_TIME))

    def refresh_chart(self):
        # On first draw the bottom-right anchor can be evaluated before the
        # texture has its final size. Repaint once for a newly attached viewer,
        # even while paused. Never replay a status or add a history sample.
        readers = self.coverage.get_subscription_count() if self.chart is not None else 0
        if readers and self.repaint:
            self.coverage.publish(self.chart)
        self.repaint = readers > self.chart_readers
        self.chart_readers = readers

    def report(self, topic, msg):
        row = {"received_ns": time.time_ns(), "topic": topic}
        if self.vehicle and topic == "odom":
            self.show_vehicle(self.vehicle.observe(msg))
            if not self.file:
                return
        if self.overlay and topic == "global_path":
            from scout_bringup.mission_display import selected_leg
            self.highlight.publish(selected_leg(msg))
            if not self.file:
                return
        try:
            row.update(event(msg))
            if topic == "navigation_status" and self.overlay:
                self.show_status(row["result"])
            line = json.dumps(row, allow_nan=False, ensure_ascii=False)
        except (ValueError, TypeError) as exc:
            line = json.dumps({"topic": topic, "error": str(exc)})
            self.get_logger().error(line)
        if self.file:
            self.file.write(line + "\n")


def main():
    # In Humble a SIGINT raised inside take_message() can interrupt the CDR to
    # Python conversion. Request a stop, finish this callback and close the
    # context from the executor thread. A conversion error still propagates.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = executor = None
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = Audit()
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)
        while not stopping and node.context.ok():
            executor.spin_once(timeout_sec=.1)
    except ExternalShutdownException:
        if rclpy.ok():
            raise
    finally:
        try:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                if node.file:
                    node.file.close()
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown(uninstall_handlers=False)
        finally:
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
