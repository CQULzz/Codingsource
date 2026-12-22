#!/usr/bin/env python3
"""Garage-only execution adapter. Start via the private local domain-79 launcher."""
import hashlib
import json
import math
import os
from pathlib import Path
import re
import runpy
import time

import numpy as np

HERE = Path(__file__).resolve().parent
SESSION = os.getenv('SCOUT_GAZEBO_SESSION', '')


def require_session(session):
    if (os.getenv('ROS_DOMAIN_ID') != '79' or os.getenv('ROS_LOCALHOST_ONLY') != '1'
            or os.getenv('ROS_DISCOVERY_SERVER') or os.getenv('SCOUT_SCENE') != 'garage'
            or os.getenv('SCOUT_GAZEBO_SESSION') != session
            or not re.fullmatch('/scout_sim/run_[0-9a-f]{16}', session)):
        raise SystemExit('Requires the private local Garage Gazebo session on domain 79')


if __name__ == '__main__':
    require_session(SESSION)

# Reuse the live source without importing its domain-specific main() or writing
# to the active five-package workspace. No plugin or terrain code is imported.
base = runpy.run_path(str(HERE.parents[1] / 'src/scout_sim/scripts/execute_path.py'))
Execution, STEP, BASE = base['Execution'], base['STEP'], base['BASE']
next_motion, wrap = base['next_motion'], base['wrap']
rclpy, ExternalShutdownException = base['rclpy'], base['ExternalShutdownException']

TABLE = ('/mnt/data/lzz/Scout_project/home/lzz/Documents/Codex/2026-12-13/'
         'a-b-top1-top6-3/work/night_1215/env/qcap_in_q2/scenario/rays.bin')
TABLE_HASH = '2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662'
RAY = np.dtype([('id', '<u4'), ('off', '<u4'), ('o', '<f8', 3), ('d', '<f8', 3)])
HIT = np.dtype([('xyz', '<f4', 3), ('id', '<u4'), ('off', '<u4'),
                ('o', '<f4', 3), ('range', '<f8')])
FIELDS = [(name, 4*i, 8 if i == 8 else 6 if i in (3, 4) else 7, 1)
          for i, name in enumerate(('x', 'y', 'z', 'beam_id', 'offset_ns',
                                    'origin_x', 'origin_y', 'origin_z', 'range'))]


def calibration():
    raw = Path(os.getenv('GARAGE_RAYS', TABLE)).read_bytes()
    if hashlib.sha256(raw).hexdigest() != TABLE_HASH:
        raise ValueError('unexpected Helios calibration')
    rays = np.frombuffer(raw, dtype=RAY)
    by_id = np.zeros(57600, dtype=RAY)
    by_id['off'] = STEP  # masked, never a valid offset
    by_id[rays['id']] = rays
    return by_id


def unpack(pose):
    """Map position, unit quaternion, RPY and rotation matrix of the tread frame."""
    t, q = pose.position, pose.orientation
    p, quat = (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, p + quat)) or abs(math.hypot(*quat) - 1.) > 1.e-7:
        raise ValueError('invalid 3D pose or non-unit quaternion')
    x, y, z, w = quat
    rot = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                    [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                    [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    if rot[2, 2] <= 0:
        raise ValueError('inverted or singular Scout pose')
    rpy = (math.atan2(rot[2, 1], rot[2, 2]),
           math.atan2(-rot[2, 0], math.hypot(rot[0, 0], rot[1, 0])),
           math.atan2(rot[1, 0], rot[0, 0]))
    return p, quat, rpy, rot


def validate_cloud(cloud, table, start, end):
    fields = [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields]
    if (fields != FIELDS or cloud.height != 1 or not 9 <= cloud.width <= 48845
            or cloud.point_step != HIT.itemsize or cloud.is_bigendian
            or cloud.row_step != cloud.width * HIT.itemsize or len(cloud.data) != cloud.row_step):
        raise ValueError('invalid rolling Helios packet layout or count')
    hits = np.frombuffer(cloud.data, dtype=HIT)
    ids, off, xyz, origins, ranges = (hits[k] for k in ('id', 'off', 'xyz', 'o', 'range'))
    if (ids[-1] >= len(table) or off[-1] >= STEP or np.any(ids[1:] <= ids[:-1])
            or np.any(off[1:] <= off[:-1]) or not np.array_equal(table['off'][ids], off)):
        raise ValueError('invalid, masked, duplicated or mistimed beam')
    if (not np.isfinite(xyz).all() or not np.isfinite(origins).all()
            or not np.all((ranges >= .2) & (ranges <= 15.))):
        raise ValueError('non-finite coordinates or out-of-range return')
    # This checks all wire lengths and the moving optical centre against its
    # calibrated endpoint chord. The independent DAE audit checks first hits.
    lengths = np.linalg.norm(xyz.astype(float) - origins, axis=1)
    residual = float(np.max(np.abs(lengths - ranges)))
    wire_tol = max(1.e-5, 2*np.finfo(np.float32).eps * float(np.max(np.abs(xyz))))
    if residual > wire_tol:
        raise ValueError(f'wire range mismatch {residual:g} m')
    local = table['o'][ids]
    a = local @ start[3].T + start[0]
    b = local @ end[3].T + end[0]
    expected = a + (b-a) * (off[:, None] / STEP)
    deviation = float(np.max(np.linalg.norm(origins - expected, axis=1)))
    # 10 mm allows the chord sagitta of a pivot and variation in terrain
    # normal within a moving 100 ms frame. A stationary scan has no sagitta.
    moving = math.dist(start[0], end[0]) > 1.e-7 or np.max(np.abs(start[3]-end[3])) > 1.e-7
    if deviation > (.01 if moving else max(2.e-5, wire_tol)):
        raise ValueError(f'optical centre outside calibrated motion band {deviation:g} m')
    beams = [[*h['xyz'].tolist(), int(h['id']), int(h['off']), *h['o'].tolist(), float(h['range'])]
             for h in hits[np.linspace(0, len(hits)-1, 9, dtype=int)]]
    return dict(beams=beams, max_wire_error_m=residual, max_origin_chord_error_m=deviation)


class Sample:
    """Optional short sensor bag for perception. Never replayed into the tracker."""
    def __init__(self):
        import rosbag2_py as bag
        from rclpy.serialization import serialize_message
        self.serialize = serialize_message
        target = Path(os.environ['SCOUT_SIM_TRACE_DIR']) / 'sample'
        if target.exists():
            raise FileExistsError(target)
        self.writer = bag.SequentialWriter()
        self.writer.open(bag.StorageOptions(uri=str(target), storage_id='sqlite3'),
                         bag.ConverterOptions('cdr', 'cdr'))
        for name, kind in [('/scout/odom', 'nav_msgs/msg/Odometry'),
                           ('/scout/points', 'sensor_msgs/msg/PointCloud2')]:
            self.writer.create_topic(bag.TopicMetadata(name=name, type=kind, serialization_format='cdr'))
        self.frames = 0
        self.limit = int(os.environ['GARAGE_SAMPLE_FRAMES'])

    def append(self, t, od, cloud):
        if self.writer is not None:
            self.writer.write('/scout/odom', self.serialize(od), t)
            self.writer.write('/scout/points', self.serialize(cloud), t)
            self.frames += 1
            if self.frames == self.limit:
                self.close()

    def close(self):
        if self.writer is not None:
            self.writer.close()
            self.writer = None


class GarageExecution(Execution):
    def __init__(self, session):
        require_session(session)
        self.probe = os.getenv('GARAGE_PROBE') == '1'
        self.hold = os.getenv('GARAGE_HOLD') == '1'
        self.stop_at_goal = os.getenv('GARAGE_STOP_AT_GOAL') == '1'
        self.limit = int(os.getenv('GARAGE_MAX_FRAMES', '0'))
        self.shift = (float(os.environ['GARAGE_X']), float(os.environ['GARAGE_Y']))
        if self.limit < 0 or not all(map(math.isfinite, self.shift)):
            raise ValueError('invalid Garage frame limit or world translation')
        self.table = calibration()
        self.actual = self.leg_start = self.probe_origin = None
        super().__init__(session)
        if self.get_namespace() != session or self.step.topic_name != session + '/planar_trajectory':
            raise RuntimeError('unexpected remapping of private simulation channel')
        if self.probe and (self.sync or self.stop_at_goal):
            raise ValueError('probe requires independent mode without navigation')
        if self.stop_at_goal and not self.sync:
            self.create_subscription(base['String'], '/scout/navigation_status',
                                     self.on_nav, base['LATCH'])
        self.sample = Sample() if int(os.getenv('GARAGE_SAMPLE_FRAMES', '0')) > 0 else None
        self.display = None
        if os.getenv('GARAGE_VISUALS'):
            from display import VehicleDisplay
            self.display = VehicleDisplay(self, os.environ['GARAGE_VISUALS'])

    def on_path(self, msg):
        if not self.probe:
            super().on_path(msg)

    def move(self, distance, angle):
        if not self.matched() or self.count_publishers('planar_trajectory') != 1:
            raise RuntimeError('simulation participants changed')
        if self.sync:
            for topic in ('/scout/path', '/scout/navigation_status', '/scout/odom', '/scout/points', '/scout/ht'):
                if self.count_publishers(topic) != 1:
                    raise RuntimeError('expected a single publisher on '+topic)
            if distance or angle:
                if (not self.plan or self.plan.get('plan_ns') != self.measured
                        or self.plan.get('stamp_ns') != self.measured or self.ok is not True
                        or self.path_time != self.measured or type(self.plan.get('version')) is not int):
                    raise RuntimeError('unauthorized movement or mismatched map version')
        if self.probe and any(self.count_publishers(k) for k in ('/scout/path', '/scout/navigation_status')):
            raise RuntimeError('probe cannot run with a planner or path publisher')
        cmd = base['JointTrajectory']()
        cmd.header.frame_id = BASE
        cmd.header.stamp.sec, cmd.header.stamp.nanosec = divmod(self.measured, 10**9)
        cmd.joint_names = ['signed_distance_m', 'yaw_rad']
        point = base['JointTrajectoryPoint'](positions=[float(distance), float(angle)])
        point.time_from_start.nanosec = STEP
        cmd.points = [point]
        target = self.measured + STEP
        self.step.publish(cmd)
        self.wait(lambda: len(self.feedback) == 2 and self.clock_ns == target,
                  self.feedback_timeout, f'no complete feedback for {target}')
        actual = unpack(self.physical(target))
        od, cloud = self.feedback.pop('odom'), self.feedback.pop('points')
        observed = unpack(od.pose.pose)
        pos, quat, rpy, _ = actual
        pos_err = math.dist(pos, observed[0])
        q_err = min(math.dist(quat, observed[1]), math.dist(quat, [-v for v in observed[1]]))
        if pos_err > 2.e-7 or q_err > 1.e-7 or od.child_frame_id != BASE:
            raise RuntimeError(f'Gazebo/odom mismatch xyz={pos_err:g} quaternion={q_err:g}')
        stats = validate_cloud(cloud, self.table, self.actual, actual)
        if self.probe:
            if distance and float((np.asarray(pos) - self.actual[0]) @ self.actual[3][:, 0]) * distance <= 0.:
                raise RuntimeError('probe translation made no measured progress in the commanded direction')
            if angle and wrap(rpy[2] - self.actual[2][2]) * angle <= 0.:
                raise RuntimeError('probe pivot made no measured progress in the commanded direction')
        self.measured, self.actual = target, actual
        self.pose = (*observed[0][:2], observed[2][2])
        self.entity_pose = (*pos[:2], rpy[2])
        if self.trace:
            row = dict(stamp_ns=target, x=pos[0]+self.shift[0], y=pos[1]+self.shift[1],
                       z=pos[2], roll=rpy[0], pitch=rpy[1], yaw=rpy[2], map_x=pos[0], map_y=pos[1],
                       odom_xyyaw=self.pose, odom_xyz=observed[0], odom_xyzw=observed[1],
                       entity_xyzw=quat, position_error_m=pos_err, quaternion_error=q_err,
                       wall_ns=time.time_ns(), state=self.state, reason=self.reason,
                       signed_m=distance, turn_rad=angle, points=cloud.width,
                       cloud_sha256=hashlib.sha256(cloud.data).hexdigest(),
                       source_plan_ns=self.path_time, nav_ack_ns=self.ack,
                       source_version=(self.plan or {}).get('version'), **stats)
            self.trace.write(json.dumps(row, separators=(',', ':'), allow_nan=False) + '\n')
        od.child_frame_id = 'base_footprint'
        tr = base['TransformStamped'](header=od.header, child_frame_id=od.child_frame_id)
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = observed[0]
        tr.transform.rotation = od.pose.pose.orientation
        if self.sample:
            self.sample.append(target, od, cloud)
        self.tf.sendTransform(tr)
        self.odom_pub.publish(od)
        self.cloud_pub.publish(cloud)
        if self.display:
            self.display.publish(od, observed[3])
        self.report()

    def probe_motion(self):
        """Drive relative test commands using measured signed progress on each leg."""
        if not self.measured:
            return 0., 0.
        if self.probe_origin is None:
            self.probe_origin = self.leg_start = self.actual
        commands = (('forward', .6, 0.), ('right', 0., -math.pi/2),
                    ('across', .4, 0.), ('reverse_across', -.4, 0.),
                    ('left', 0., math.pi/2), ('reverse', -.6, 0.))
        while self.index < len(commands):
            name, distance, turn = commands[self.index]
            self.state, self.reason = 'tracking', 'probe_' + name
            p, _, rpy, rot = self.leg_start
            if distance:
                progress = float((np.asarray(self.actual[0]) - p) @ rot[:, 0])
                remaining = distance - progress
                if abs(remaining) > 1.e-5:
                    return math.copysign(min(abs(remaining), self.speed * .1), remaining), 0.
            else:
                remaining = wrap(rpy[2] + turn - self.actual[2][2])
                if abs(remaining) > 1.e-6:
                    return 0., math.copysign(min(abs(remaining), self.turn_rate * .1), remaining)
            self.index += 1
            self.leg_start = self.actual
        if (math.dist(self.actual[0], self.probe_origin[0]) > .001 or
                abs(wrap(self.actual[2][2] - self.probe_origin[2][2])) > 1.e-5):
            raise RuntimeError('independent probe did not return to its measured start')
        self.clear('reached', 'probe_complete')
        return None

    def motion(self):
        if self.probe:
            return self.probe_motion()
        if not self.route:
            return 0., 0.
        # Project the speed limit horizontally, then convert the remaining
        # horizontal path distance back to a signed surface displacement.
        cosine = math.cos(self.actual[2][1])
        self.index, projected, angle = next_motion(self.pose, self.route, self.index,
                                                   self.speed * cosine, self.turn_rate)
        if self.index == len(self.route):
            self.clear('reached', 'all_waypoints')
        return projected / cosine, angle

    def at_goal(self):
        return (self.stop_at_goal and self.ack == self.measured and self.ok is True
                and (self.plan or {}).get('at_final_goal') is True)

    def finish(self, reason):
        if self.sync:
            # Allow the independent ROS subscriber to drain the terminal frame
            # while Gazebo remains paused. No extra command or observation.
            until = time.monotonic() + .45
            while rclpy.ok() and time.monotonic() < until:
                rclpy.spin_once(self, timeout_sec=.025)
        if self.sample:
            self.sample.close()
        message = 'GARAGE_DONE ' + json.dumps(dict(reason=reason, stamp_ns=self.measured,
              frames=self.measured//STEP, map_xyz=self.actual[0], rpy=self.actual[2],
              nav_ack_ns=self.ack, at_final_goal=self.at_goal(),
              hold=self.hold, sample_frames=self.sample.frames if self.sample else 0), allow_nan=False)
        if self.trace:
            self.trace.flush()
            with Path(self.trace.name).with_name('finish.log').open('x') as stream:
                print(message, file=stream)
        print(message, flush=True)
        if self.hold:
            # No callbacks or new commands in this terminal state. DDS serves
            # transient-local data while the paused world remains at this stamp.
            self.route = []
            self.get_logger().info('Garage stopped. Press Ctrl+C in the launch terminal to exit.')
            while rclpy.ok():
                time.sleep(.2)

    def run(self):
        self.wait(self.matched, 120., 'AEDE Garage plugin discovery')
        self.actual = unpack(self.physical(0))
        self.get_logger().info(f'Garage ready, private channel {self.get_namespace()}')
        if self.sync:
            self.wait(self.pipeline_ready, max(120., self.nav_timeout), 'perception/navigation discovery')
        while rclpy.ok():
            command = self.motion()
            if command is None:
                return self.finish('probe_complete')
            started = time.monotonic()
            self.move(*command)
            if self.sync:
                try:
                    self.wait(lambda: (self.ack == self.measured and
                              (self.ok is False or self.path_time == self.measured)),
                              self.nav_timeout, 'no same-stamp navigation acknowledgement')
                except TimeoutError as err:
                    self.clear('stopped', str(err))
            if self.at_goal():
                return self.finish('at_final_goal')
            if self.limit and self.measured // STEP >= self.limit:
                return self.finish('frame_limit')
            due = started + self.step_period
            while time.monotonic() < due and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=max(0., due - time.monotonic()))
            if self.at_goal():
                return self.finish('at_final_goal')
            if self.sync and (self.ack != self.measured or self.path_time != self.measured or self.ok is not True):
                self.route = []


def main():
    require_session(SESSION)
    rclpy.init()
    node = None
    try:
        node = GarageExecution(SESSION)
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        if node and rclpy.ok():
            node.clear('fault', str(exc))
        raise
    finally:
        if node:
            if node.sample:
                node.sample.close()
            if node.trace:
                node.trace.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
