#!/usr/bin/env python3
"""Exercise one map-frame path against the isolated live Scout Gazebo bridge."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

HALF_PI = math.pi / 2
ROUTE = [(0., 0., 0.), (.8, 0., 0.), (.8, 0., HALF_PI),
         (.8, .35, HALF_PI), (.8, .15, HALF_PI)]
POS_TOL = .05
YAW_TOL = .08


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def planar_error(pose, goal):
    return (math.hypot(pose[0] - goal[0], pose[1] - goal[1]),
            abs(math.remainder(pose[3] - goal[2], math.tau)))


def close(pose, goal):
    distance, angle = planar_error(pose, goal)
    return distance <= POS_TOL and angle <= YAW_TOL


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def decode_pose(position, rotation):
    q = [rotation.x, rotation.y, rotation.z, rotation.w]
    p = [position.x, position.y, position.z]
    require(all(map(math.isfinite, p + q)) and abs(math.hypot(*q) - 1.) < 1.e-5,
            'invalid position or quaternion')
    return p, q


def cloud_sample(cloud):
    names = ('x', 'y', 'z', 'beam_id', 'offset_ns', 'origin_x', 'origin_y', 'origin_z', 'range')
    fields = [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields]
    expected = [(name, 4*i, 8 if i == 8 else 6 if i in (3, 4) else 7, 1)
                for i, name in enumerate(names)]
    require(cloud.header.frame_id == 'map' and cloud.point_step == 40 and
            cloud.height == 1 and 0 < cloud.width <= 48845 and not cloud.is_bigendian
            and cloud.row_step == len(cloud.data) == cloud.width * 40 and fields == expected,
            'unexpected registered Scout scan layout or frame')
    return {'points': cloud.width, 'sha256': hashlib.sha256(cloud.data).hexdigest()}


def exercise(node, args, report):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    path_pub = node.create_publisher(RosPath, '/scout/path', latched)
    pending = {}
    samples = report['samples']
    counts = report['received']
    last_stamp = -1
    latest_odom = -1
    state = None
    reached_after = None
    stopped = []
    sent = False
    stage = 1
    finished = False

    def status(msg):
        nonlocal state, reached_after
        value = json.loads(msg.data)['state']
        if state != value:
            report['status_transitions'].append(msg.data)
            state = value
        if value in ('fault', 'rejected'):
            raise RuntimeError(msg.data)
        if sent and value == 'reached' and reached_after is None:
            reached_after = max(last_stamp, latest_odom)

    def publish(stamp):
        nonlocal sent
        path = RosPath()
        path.header.frame_id = 'map'
        path.header.stamp.sec, path.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        for x, y, a in ROUTE:
            item = PoseStamped()
            item.header = path.header
            item.pose.position.x = x
            item.pose.position.y = y
            item.pose.orientation.z = math.sin(a / 2)
            item.pose.orientation.w = math.cos(a / 2)
            path.poses.append(item)
        path_pub.publish(path)
        sent = True
        report['path_stamp_ns'] = stamp

    def accept(t, k, value):
        nonlocal last_stamp, stage, finished
        counts[k] += 1
        if t <= last_stamp:
            return
        row = pending.setdefault(t, {})
        row[k] = value
        if len(pending) > 64:
            pending.pop(min(pending))
        if len(row) != 3:
            return
        last_stamp = t
        pending.pop(t, None)
        p, q, v, w = row['odom']
        pt, qt = row['tf']
        diff = max(math.dist(p, pt), min(math.dist(q, qt), math.dist(q, [-x for x in qt])))
        report['max_tf_component_norm_error'] = max(diff, report['max_tf_component_norm_error'])
        require(diff < 1.e-5, 'TF and odometry differ at the same stamp')
        counts['matched'] += 1
        x, y, z, qw = q
        yaw = math.atan2(2 * (qw*z + x*y), 1 - 2 * (y*y + z*z))
        pose = p + [yaw]
        frame = dict(stamp_ns=t, xyz_yaw=pose, v_w=[v, w], **row['cloud'])
        report['last'] = frame
        still = abs(v) < 1.e-6 and abs(w) < 1.e-6
        if not sent:
            if state == 'idle' and path_pub.get_subscription_count() > 0 and t == latest_odom:
                require(still and close(pose, ROUTE[0]), 'expected stationary Scout at the origin')
                samples['initial'] = frame
                publish(t)
            return
        if stage < 4 and close(pose, ROUTE[stage]):
            name = ('', 'straight', 'turned', 'forward_y')[stage]
            samples[name] = frame
            stage += 1
        if stage == 4 and v < -1.e-5 and pose[1] < samples['forward_y']['xyz_yaw'][1]:
            samples.setdefault('reverse', frame)
        if reached_after is not None and t > reached_after:
            if still and close(pose, ROUTE[-1]):
                stopped.append(frame)
                if len(stopped) == 2:
                    samples['stopped'] = stopped[0]
                    samples['post_stop'] = frame
                    finished = True
            else:
                stopped.clear()

    def odom(msg):
        nonlocal latest_odom
        require((msg.header.frame_id, msg.child_frame_id) == ('map', 'base_footprint'),
                'unexpected odometry parent or child')
        t = ns(msg.header.stamp)
        latest_odom = max(latest_odom, t)
        pose, twist = msg.pose.pose, msg.twist.twist
        accept(t, 'odom', (*decode_pose(pose.position, pose.orientation), twist.linear.x, twist.angular.z))

    def tf(msg):
        for tr in msg.transforms:
            if (tr.header.frame_id, tr.child_frame_id) == ('map', 'base_footprint'):
                accept(ns(tr.header.stamp), 'tf', decode_pose(tr.transform.translation, tr.transform.rotation))

    def scan(msg):
        accept(ns(msg.header.stamp), 'cloud', cloud_sample(msg))

    node.create_subscription(String, '/scout/execution_status', status, latched)
    node.create_subscription(Odometry, '/scout/odom', odom, 10)
    node.create_subscription(PointCloud2, '/scout/points', scan, 10)
    node.create_subscription(TFMessage, '/tf', tf, 100)
    deadline = time.monotonic() + args.timeout
    while not finished:
        require(time.monotonic() < deadline, f'timeout, state={state}, next stage={stage}')
        rclpy.spin_once(node, timeout_sec=.25)
    a, b = stopped
    d, angle = planar_error(b['xyz_yaw'], ROUTE[-1])
    report['goal_error'] = dict(m=d, rad=angle)
    checks = report['checks']
    states = [json.loads(raw)['state'] for raw in report['status_transitions']]
    checks.update(ordered_turn_and_forward=stage == 4,
                  measured_reverse='reverse' in samples,
                  tracking_and_arrival='tracking' in states and 'reached' in states,
                  new_scan_after_motion=samples['initial']['sha256'] != b['sha256'],
                  two_fresh_stationary_frames=b['stamp_ns'] > a['stamp_ns'] > reached_after
                  and math.dist(a['xyz_yaw'], b['xyz_yaw']) < 1.e-6,
                  goal=d <= POS_TOL and angle <= YAW_TOL)
    require(all(checks.values()), 'failed checks: ' + ', '.join(k for k, v in checks.items() if not v))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', required=True, choices=('indoor', 'tunnel'))
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--timeout', type=float, default=180., help='wall seconds including discovery')
    args = parser.parse_args()
    if os.getenv('ROS_DOMAIN_ID') != '77' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        parser.error('requires ROS_DOMAIN_ID=77 and ROS_LOCALHOST_ONLY=1')
    import rclpy
    report = dict(scene=args.scene, ok=False, route_xyyaw=ROUTE, samples={}, checks={},
                  received=dict(odom=0, tf=0, cloud=0, matched=0),
                  max_tf_component_norm_error=0., status_transitions=[])
    rclpy.init(args=[])
    node = rclpy.create_node('verify_scout_sim')
    try:
        exercise(node, args, report)
        report['ok'] = True
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        print(report['error'], file=sys.stderr)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    print(f"{args.scene} ok={report['ok']} matched={report['received']['matched']} {args.output}")
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
