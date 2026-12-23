#!/usr/bin/env python3
"""Execute one guarded motion per fresh, verified Gazebo measurement."""
import hashlib
import json
import math
import os
import re
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

STEP = 100_000_000
BASE = 'scout_sim/base_footprint'
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def wrap(angle):
    return math.remainder(angle, math.tau)


def planar(p):
    q, t = p.orientation, p.position
    if (not all(map(math.isfinite, (q.x, q.y, q.z, q.w, t.x, t.y, t.z))) or
            abs(q.x) + abs(q.y) > 1.e-4 or abs(math.hypot(q.z, q.w) - 1.) > 1.e-4):
        raise ValueError('non-planar pose or invalid quaternion')
    return (t.x, t.y, wrap(2 * math.atan2(q.z, q.w)))


def next_motion(pose, route, index, speed, turn_rate):
    """Visit waypoints in sequence. Never skip a same-position yaw or a reversal."""
    x, y, yaw = pose
    while index < len(route):
        tx, ty, target = route[index]
        dx, dy = tx - x, ty - y
        remaining = math.hypot(dx, dy)
        if remaining > 1.e-5:
            bearing = math.atan2(dy, dx)
            reverse = math.cos(target - bearing) < 0
            error = wrap(bearing - yaw + (math.pi if reverse else 0.))
            if abs(error) < 1.e-6:
                return index, (-1 if reverse else 1) * min(speed * .1, remaining), 0.
        else:
            error = wrap(target - yaw)
            if abs(error) < 1.e-6:
                index += 1
                continue
        return index, 0., math.copysign(min(turn_rate * .1, abs(error)), error)
    return index, 0., 0.


class Execution(Node):
    def __init__(self, session):
        super().__init__('scout_path_executor', namespace=session)
        self.scene = os.environ['SCOUT_SCENE']
        trace_dir = os.getenv('SCOUT_SIM_TRACE_DIR')
        self.trace = (open(os.path.join(trace_dir, 'trajectory.jsonl'), 'x', buffering=1)
                      if trace_dir else None)
        self.plan = None
        self.sync = self.declare_parameter('sync_nav', False).value
        self.trace_status = self.trace is not None and self.sync and os.getenv('SCOUT_SIM_TRACE_RECEIPTS') == '1'
        for key, default in [('speed', .6), ('turn_rate', 1.2), ('step_period', .1),
                             ('max_path_age', 3.), ('feedback_timeout', 3.), ('nav_timeout', 30.)]:
            value = self.declare_parameter(key, default).value
            if not math.isfinite(value) or value <= 0:
                raise ValueError(key)
            setattr(self, key, value)
        if self.speed > 1. or self.turn_rate > math.pi / 2:
            raise ValueError('speed or turn_rate exceeds Scout simulator limits')
        self.step = self.create_publisher(JointTrajectory, 'planar_trajectory', 2)
        self.entity = self.create_client(GetEntityState, 'get_entity_state')
        self.odom_pub = self.create_publisher(Odometry, '/scout/odom', LATCH)
        # The planner ACK can precede delivery to the audit reader. Retain
        # a bounded cloud history for DDS retransmission, never for motion.
        cloud_qos = QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL) if self.sync else LATCH
        self.cloud_pub = self.create_publisher(PointCloud2, '/scout/points', cloud_qos)
        self.tf = TransformBroadcaster(self)
        self.status_pub = self.create_publisher(String, '/scout/execution_status', LATCH)
        self.route, self.index, self.path_time = [], 0, -1
        self.measured = self.clock_ns = 0
        self.pose, self.entity_pose = None, None
        self.state, self.reason = 'idle', 'awaiting_path'
        self.feedback = {}
        self.ack = -1
        self.ok = None
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'state_estimation', lambda m: self.recv('odom', m), 2)
        self.create_subscription(PointCloud2, 'registered_scan', lambda m: self.recv('points', m), 2)
        self.create_subscription(String, 'refusal', self.refused, 4)
        self.create_subscription(Path, '/scout/path', self.on_path, LATCH)
        if self.sync:
            self.create_subscription(String, '/scout/navigation_status', self.on_nav, LATCH)

    def report(self):
        data = dict(scene=self.scene, state=self.state, reason=self.reason, stamp_ns=self.measured,
                    path_stamp_ns=self.path_time, waypoint=self.index, entity_xyyaw=self.entity_pose,
                    nav_ack_ns=self.ack, sync_nav=self.sync)
        # Path and status arrive on different topics. Never attribute an old
        # plan version to a new path that arrived before its acknowledgement.
        if (self.plan and self.ack == self.path_time == self.plan.get('stamp_ns')
                and self.plan.get('plan_ns', self.ack) == self.ack
                and type(self.plan.get('version')) is int):
            data['source_version'] = self.plan['version']
        self.status_pub.publish(String(data=json.dumps(data, separators=(',', ':'), allow_nan=False)))

    def clear(self, state, reason):
        self.route = []
        self.state, self.reason = state, reason
        self.report()

    def on_clock(self, m):
        self.clock_ns = ns(m.clock)

    def recv(self, key, m):
        if key in self.feedback or ns(m.header.stamp) != self.measured + STEP or m.header.frame_id != 'map':
            raise RuntimeError('duplicate or mistimed ' + key)
        self.feedback[key] = m

    def refused(self, msg):
        raise RuntimeError('Gazebo refused a step: ' + msg.data)

    def on_nav(self, msg):
        try:
            info = json.loads(msg.data)
            if self.measured and info['stamp_ns'] == self.measured:
                if not isinstance(info.get('ok'), bool):
                    raise ValueError('missing or invalid navigation verdict')
                self.ack, self.ok = self.measured, info['ok']
                self.plan = info
                if self.ok is False:
                    self.clear('stopped', 'navigation_not_ready')
        except (ValueError, TypeError, KeyError):
            self.ack, self.ok = -1, None
            self.clear('rejected', 'invalid_navigation_status')

    def on_path(self, msg):
        stamp = ns(msg.header.stamp)
        if self.pose is None:  # discard any transient sample from before this launch
            return
        if not msg.poses:
            self.path_time = stamp
            self.clear('stopped', 'empty_path')
            return
        age = self.measured - stamp
        if (stamp <= 0 or age < 0 or age > self.max_path_age * 1.e9 or
                (self.sync and age != 0) or stamp < self.path_time):
            self.clear('rejected', 'stale_or_future_path')
            return
        try:
            if msg.header.frame_id != 'map' or any(item.header.frame_id not in ('map', '') for item in msg.poses):
                raise ValueError('path must be in map')
            route = [planar(item.pose) for item in msg.poses]
            if self.route == route and self.state == 'tracking':
                self.path_time = stamp
                return
            if len(route) > 1 and math.dist(self.pose[:2], route[0][:2]) > .25:
                raise ValueError('path start is detached from current pose')
            self.route, self.path_time = route, stamp
            self.index = 1 if len(route) > 1 and math.dist(self.pose[:2], route[0][:2]) < 1.e-5 and abs(wrap(self.pose[2] - route[0][2])) < 1.e-5 else 0
            self.state, self.reason = 'tracking', 'path_received'
            self.report()
        except ValueError as ex:
            self.clear('rejected', str(ex))

    def wait(self, condition, seconds, label):
        until = time.monotonic() + seconds
        while not condition():
            if not rclpy.ok():
                raise ExternalShutdownException()
            left = until - time.monotonic()
            if left <= 0:
                raise TimeoutError(label)
            rclpy.spin_once(self, timeout_sec=min(.05, left))

    def matched(self):
        return (self.step.get_subscription_count() == 1 and self.entity.service_is_ready()
                and all(self.count_publishers(name) == 1 for name in
                        ('state_estimation', 'registered_scan', 'refusal', '/clock')))

    def pipeline_ready(self):
        def listeners(topic):
            return {info.node_name for info in self.get_subscriptions_info_by_topic(topic)}
        return ('scout_perception' in listeners('/scout/points') and
                {'scout_perception', 'scout_planner'} <= listeners('/scout/odom') and
                'scout_planner' in listeners('/scout/ht') and
                self.count_publishers('/scout/navigation_status') == 1 and
                self.count_publishers('/scout/path') == 1)

    def physical(self, stamp):
        request = GetEntityState.Request(name='scout_lab', reference_frame='world')
        future = self.entity.call_async(request)
        self.wait(future.done, self.feedback_timeout, 'entity readback')
        result = future.result()
        if not result.success or result.header.frame_id != 'world' or ns(result.header.stamp) != stamp:
            raise RuntimeError('missing or mistimed Gazebo world pose')
        return result.state.pose

    def move(self, distance, angle):
        if not self.matched() or self.count_publishers('planar_trajectory') != 1:
            raise RuntimeError('simulation participants changed')
        cmd = JointTrajectory()
        cmd.header.frame_id = BASE
        cmd.header.stamp.sec, cmd.header.stamp.nanosec = divmod(self.measured, 10**9)
        cmd.joint_names = ['signed_distance_m', 'yaw_rad']
        point = JointTrajectoryPoint(positions=[distance, angle])
        point.time_from_start.nanosec = STEP
        cmd.points = [point]
        target = self.measured + STEP
        receipt = (self.plan if self.trace_status and self.plan and
                   self.plan.get('stamp_ns') == self.ack == self.measured else None)
        self.step.publish(cmd)
        self.wait(lambda: len(self.feedback) == 2 and self.clock_ns == target,
                  self.feedback_timeout, f'no complete feedback for {target}, clock={self.clock_ns}')
        actual = self.physical(target)
        od, cloud = self.feedback.pop('odom'), self.feedback.pop('points')
        self.pose, self.entity_pose = planar(od.pose.pose), planar(actual)
        if (math.dist(self.pose[:2], self.entity_pose[:2]) > 2.e-7 or
                abs(wrap(self.pose[2] - self.entity_pose[2])) > 2.e-7 or
                abs(od.pose.pose.position.z - actual.position.z) > 2.e-7 or
                od.child_frame_id != BASE or not cloud.width or cloud.point_step != 40):
            raise RuntimeError('Gazebo pose or rolling scan failed validation')
        self.measured = target
        if self.trace:
            row = dict(stamp_ns=target, x=actual.position.x, y=actual.position.y,
                       z=actual.position.z, yaw=self.entity_pose[2], odom_xyyaw=self.pose,
                       wall_ns=time.time_ns(), state=self.state, reason=self.reason,
                       signed_m=distance, turn_rad=angle, points=cloud.width,
                       cloud_sha256=hashlib.sha256(cloud.data).hexdigest(),
                       source_plan_ns=self.path_time, nav_ack_ns=self.ack,
                       source_version=(self.plan or {}).get('version'))
            if self.trace_status:
                # Keep the actual accepted status beside its resulting body pose.
                # A missed observer callback must not cancel or authorize any step.
                row['source_status'] = receipt
            self.trace.write(json.dumps(row, separators=(',', ':'), allow_nan=False) + '\n')
        od.child_frame_id = 'base_footprint'
        tr = TransformStamped(header=od.header, child_frame_id=od.child_frame_id)
        pos = od.pose.pose.position
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = pos.x, pos.y, pos.z
        tr.transform.rotation = od.pose.pose.orientation
        self.tf.sendTransform(tr)
        self.odom_pub.publish(od)
        self.cloud_pub.publish(cloud)
        self.report()

    def run(self):
        self.wait(self.matched, 120., 'AEDE plugin discovery')
        self.physical(0)
        self.get_logger().info(f'{self.scene} Gazebo ready, private channel {self.get_namespace()}')
        if self.sync:
            self.wait(self.pipeline_ready, max(120., self.nav_timeout), 'perception/navigation discovery')
            self.get_logger().info('Perception and planner subscriptions matched, releasing first scan')
        while rclpy.ok():
            d = a = 0.
            if self.route:
                self.index, d, a = next_motion(self.pose, self.route, self.index, self.speed, self.turn_rate)
                if self.index == len(self.route):
                    self.clear('reached', 'all_waypoints')
            started = time.monotonic()
            self.move(d, a)
            if self.sync:
                try:
                    self.wait(lambda: self.ack == self.measured and
                              (self.ok is False or self.path_time == self.measured),
                              self.nav_timeout, 'no same-stamp navigation acknowledgement')
                except TimeoutError as err:
                    self.clear('stopped', str(err))
            due = started + self.step_period
            while time.monotonic() < due and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=max(0., due - time.monotonic()))
            if self.sync and (self.ack != self.measured or self.path_time != self.measured or self.ok is not True):
                self.route = []


def main():
    session = os.environ.get('SCOUT_GAZEBO_SESSION', '')
    if (os.environ.get('ROS_DOMAIN_ID') != '77' or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or not re.fullmatch('/scout_sim/run_[0-9a-f]{16}', session)):
        raise SystemExit('Must be launched with the local scout_sim server on domain 77')
    rclpy.init()
    node = Execution(session)
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as ex:
        if rclpy.ok():
            node.clear('fault', str(ex))
            raise
    finally:
        if node.trace:
            node.trace.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
