#!/usr/bin/env python3
"""Read-only Garage CDR window. Capture into a NEW directory, or --verify CAPTURE RUN."""
import argparse
from collections import Counter, defaultdict
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

STEP = 100_000_000
WINDOW = range(167, 174)
TOPICS = ('ht', 'path', 'odom', 'navigation_status', 'execution_status')
EXEC = 'execution_status'
NAV = 'navigation_status'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def write_new(path, value):
    raw = (json.dumps(value, allow_nan=False, indent=2) + '\n').encode()
    temp = path.with_suffix('.partial')
    with temp.open('xb') as stream:
        stream.write(raw)
    os.link(temp, path)
    temp.unlink()


def interfaces():
    from grid_map_msgs.msg import GridMap
    from nav_msgs.msg import Odometry, Path as RosPath
    from std_msgs.msg import String
    return dict(zip(TOPICS, (GridMap, RosPath, Odometry, String, String), strict=True))


def header_ns(h):
    return h.stamp.sec * 10**9 + h.stamp.nanosec


def stamp_of(topic, msg):
    if topic not in (NAV, EXEC):
        require(msg.header.frame_id == 'map', 'unexpected frame on ' + topic)
        stamp = header_ns(msg.header)
    else:
        row = json.loads(msg.data)
        stamp = row['stamp_ns']
        if topic == NAV:
            require(type(row['version']) is int and row['version'] * STEP == stamp
                    and row['plan_ns'] == stamp, 'inconsistent navigation version or plan stamp')
        else:
            require(row['scene'] == 'garage' and row['sync_nav'] is True, 'unexpected execution source')
    require(type(stamp) is int and stamp >= 0 and stamp % STEP == 0, 'invalid stamp on ' + topic)
    return stamp


def filename(v, topic, index):
    return f'v{v:03d}_{topic}_{index:02d}.cdr.gz'


def coverage(records):
    counts = Counter((r['version'], r['topic']) for r in records)
    missing = [f'v{v}:{topic}' for v in WINDOW for topic in TOPICS if not counts[v, topic]]
    duplicate = [f'v{v}:{topic}' for (v, topic), n in counts.items() if topic != EXEC and n > 1]
    return dict(missing=missing, duplicates=duplicate,
                counts={str(v): {t: counts[v, t] for t in TOPICS} for v in WINDOW})


def local_only():
    require(os.getenv('ROS_DOMAIN_ID') == '79' and os.getenv('ROS_LOCALHOST_ONLY') == '1',
            'set ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1')
    for key in ('ROS_DISCOVERY_SERVER', 'CYCLONEDDS_URI', 'ROS_STATIC_PEERS',
                'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        require(not os.getenv(key), 'external DDS configuration forbidden: ' + key)
    require(os.getenv('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp') == 'rmw_cyclonedds_cpp',
            'requires local Cyclone DDS')
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'


def capture(folder):
    local_only()
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from rclpy.signals import SignalHandlerOptions
    types = interfaces()
    folder.mkdir(mode=0o700, parents=False, exist_ok=False)
    records, boundary, last = [], {}, {}
    counts = Counter()
    stop = None
    failure = None
    deadline = None
    node = executor = None

    def request_stop(signum, _frame):
        nonlocal stop
        stop = signal.Signals(signum).name

    def receive(topic, raw):
        nonlocal deadline
        wall_ns = time.time_ns()
        msg = deserialize_message(raw, types[topic])
        stamp = stamp_of(topic, msg)
        v = stamp // STEP
        require(v >= last.get(topic, 0), 'time reversed on ' + topic)
        last[topic] = v
        if v >= WINDOW.stop:
            boundary.setdefault(topic, v)
            if topic == NAV and deadline is None:
                deadline = time.monotonic() + 4.
        if v not in WINDOW:
            return
        counts[v, topic] += 1
        n = counts[v, topic]
        name = filename(v, topic, n)
        data = gzip.compress(raw, compresslevel=2, mtime=0)
        with (folder / name).open('xb') as output:
            output.write(data)
        row = dict(version=v, stamp_ns=stamp, topic=topic, index=n, file=name, received_ns=wall_ns,
                   cdr_bytes=len(raw), cdr_sha256=digest(raw), gzip_sha256=digest(data))
        records.append(row)
        journal.write(json.dumps(row, separators=(',', ':')) + '\n')

    def callback(topic):
        def on_message(raw):
            receive(topic, raw)
        return on_message

    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        with (folder / 'records.jsonl').open('x', buffering=1) as journal:
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            node = Node('garage_ingress_capture', use_global_arguments=False, enable_rosout=False,
                        start_parameter_services=False)
            executor = SingleThreadedExecutor(context=node.context)
            executor.add_node(node)
            for topic, kind in types.items():
                qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=(DurabilityPolicy.VOLATILE if topic == 'odom'
                                             else DurabilityPolicy.TRANSIENT_LOCAL))
                node.create_subscription(kind, '/scout/' + topic, callback(topic), qos, raw=True)
            ready = dict(ready=True, pid=os.getpid(), domain=79, localhost_only=True,
                         versions=list(WINDOW), topics=['/scout/' + t for t in TOPICS],
                         started_ns=time.time_ns(), script_sha256=digest(Path(__file__).read_bytes()))
            write_new(folder / 'ready.json', ready)
            print('READY', folder, flush=True)
            while stop is None and node.context.ok():
                executor.spin_once(timeout_sec=.15)
                # A later sample on the execution stream seals all earlier callbacks on that
                # same reliable writer, including the second status after receiving a path.
                if boundary.get(NAV) and boundary.get(EXEC) and not coverage(records)['missing']:
                    stop = 'window_closed'
                elif deadline is not None and time.monotonic() >= deadline:
                    stop = 'incomplete_after_v174'
    except Exception as exc:
        failure = f'{type(exc).__name__}: {exc}'
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
    report = coverage(records)
    ok = bool(not failure and not report['missing'] and not report['duplicates']
              and boundary.get(EXEC) and boundary.get(NAV) and stop != 'incomplete_after_v174')
    summary = dict(ok=ok, stop=stop, failure=failure, first_later_version=boundary,
                   samples=len(records), records_sha256=digest((folder / 'records.jsonl').read_bytes()),
                   **report)
    write_new(folder / 'summary.json', summary)
    return summary


def pose_values(p):
    xyz = [p.position.x, p.position.y, p.position.z]
    q = p.orientation
    quat = [q.x, q.y, q.z, q.w]
    require(all(map(math.isfinite, xyz + quat)) and abs(math.hypot(*quat)-1.) < 1e-7,
            'invalid pose')
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1.-2*(q.y*q.y+q.z*q.z))
    return xyz, quat, yaw


def check_path(msg, original, nav, measured):
    stamp = header_ns(msg.header)
    require(len(msg.poses) == original['poses'] == nav['path_poses'], 'path count mismatch')
    if not msg.poses:
        require(nav['ok'] is False and not nav['word']
                and not set(original).intersection(('start', 'end', 'next_xy', 'next_yaw')),
                'empty path conflicts with approval or recorded poses')
        return dict(poses=0, first_four_xyz_yaw=[], end_xyz_yaw=None, length_xy_m=0.)
    require(nav['ok'] is True and len(nav['word'])+1 == len(msg.poses),
            'nonempty route without matching approval')
    poses = []
    for item in msg.poses:
        require(item.header.frame_id == 'map' and header_ns(item.header) == stamp,
                'path pose header mismatch')
        xyz, quat, yaw = pose_values(item.pose)
        require(xyz[2] == measured[2] and quat[:2] == [0., 0.], 'invalid planar path pose')
        poses.append([*xyz, yaw])
    require(poses[0][:3] == original['start'] and math.dist(poses[0][:3], measured) < 1.e-5
            and poses[-1][:3] == original['end']
            and poses[0][3] == original['start_yaw'] and poses[-1][3] == original['end_yaw'],
            'path endpoint mismatch')
    if len(poses) >= 2:
        require(poses[1][:2] == original['next_xy'] and poses[1][3] == original['next_yaw'],
                'path successor mismatch')
    length = math.fsum(math.dist(a[:2], b[:2]) for a,b in zip(poses, poses[1:]))
    require(abs(length-original['length_xy_m']) < 1.e-10, 'path length mismatch')
    for i, (a,b,c) in enumerate(zip(poses, poses[1:], nav['word'])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        da = math.remainder(b[3]-a[3], math.tau)
        if c in 'FR':
            along = dx*math.cos(a[3])+dy*math.sin(a[3])
            across = -dx*math.sin(a[3])+dy*math.cos(a[3])
            valid = abs(da) < 1.e-9 and abs(across) < 1.e-9 and (along > 0 if c == 'F' else along < 0)
        else:
            valid = c in '+-' and math.hypot(dx, dy) < 1.e-10 and (da > 0 if c == '+' else da < 0)
        require(valid, f'path action {i} inconsistent with {c}')
    return dict(poses=len(poses), first_four_xyz_yaw=poses[:4], end_xyz_yaw=poses[-1], length_xy_m=length)


def original_rows(run):
    expected, traces = defaultdict(list), {}
    hashes = {}
    for filename in ('navigation.jsonl', 'trajectory.jsonl'):
        data = (run / filename).read_bytes()
        hashes[filename] = digest(data)
        for line in data.splitlines():
            row = json.loads(line)
            if filename == 'trajectory.jsonl':
                stamp = row['stamp_ns']
                if stamp // STEP in WINDOW or stamp == WINDOW.stop * STEP:
                    require(stamp not in traces, 'duplicate trajectory stamp')
                    traces[stamp] = row
            elif row['topic'] in TOPICS:
                topic = row['topic']
                key = row['result'] if topic in (NAV, EXEC) else row
                stamp = key['stamp_ns']
                if stamp // STEP in WINDOW:
                    expected[stamp, topic].append(key)
    return expected, traces, hashes


def verify(folder, run):
    ready = json.loads((folder / 'ready.json').read_bytes())
    summary = json.loads((folder / 'summary.json').read_bytes())
    require(ready['ready'] and ready['domain'] == 79 and ready['localhost_only'] is True
            and ready['versions'] == list(WINDOW)
            and ready['topics'] == ['/scout/' + t for t in TOPICS], 'invalid ready record')
    raw_log = (folder / 'records.jsonl').read_bytes()
    records = [json.loads(line) for line in raw_log.splitlines()]
    require(digest(raw_log) == summary['records_sha256'] and len(records) == summary['samples'],
            'changed records.jsonl')
    cov = coverage(records)
    require(summary['ok'] and not cov['missing'] and not cov['duplicates']
            and all(summary[k] == value for k,value in cov.items())
            and all(summary['first_later_version'].get(k,0) >= WINDOW.stop for k in (NAV, EXEC)),
            f"incomplete capture: {cov}, stop={summary['stop']}, failure={summary['failure']}")
    original, traces, hashes = original_rows(run)
    from rclpy.serialization import deserialize_message, serialize_message
    types = interfaces()
    captured, files = defaultdict(list), set()
    for row in records:
        v, topic, index = row['version'], row['topic'], row['index']
        require(v in WINDOW and topic in TOPICS and row['stamp_ns'] == v*STEP,
                'record outside the requested window')
        name = filename(v, topic, index)
        require(name == row['file'] and name not in files and index == len(captured[v, topic])+1,
                'invalid sequence or filename: ' + name)
        files.add(name)
        compressed = (folder / name).read_bytes()
        require(digest(compressed) == row['gzip_sha256'], 'compressed SHA mismatch: ' + name)
        raw = gzip.decompress(compressed)
        require(len(raw) == row['cdr_bytes'] and digest(raw) == row['cdr_sha256'],
                'CDR length or SHA mismatch: ' + name)
        msg = deserialize_message(raw, types[topic])
        require(stamp_of(topic, msg) == v*STEP, 'CDR timestamp mismatch: ' + name)
        captured[v,topic].append((msg,row))
    require(files == {p.name for p in folder.glob('*.cdr.gz')}, 'unindexed CDR files')
    frames = []
    for v in WINDOW:
        stamp = v*STEP
        for topic in TOPICS:
            require(len(original[stamp, topic]) == len(captured[v,topic]) > 0,
                    f'v{v} {topic}: capture and original counts differ')
        def single(topic):
            return captured[v,topic][0][0], original[stamp,topic][0]
        def check(flag, text):
            require(flag, f'v{v}: {text}')
        ht, h = single('ht')
        raw_sha = captured[v,'ht'][0][1]['cdr_sha256']
        # The existing independent audit hashes its serialization of the ROS message.
        # A raw DDS CDR may differ in padding. Keep and verify both digests separately.
        canonical = digest(serialize_message(ht))
        check(canonical == h['ht_sha256'], 'GridMap reserialization differs from original HT hash')
        check(ht.header.frame_id == h['frame'] and list(ht.layers) == h['layers']
              and ht.info.resolution == h['resolution']
              and [ht.info.pose.position.x,ht.info.pose.position.y,ht.info.pose.position.z] == h['center'],
              'HT metadata mismatch')
        nav_msg, nav = single(NAV)
        check(json.loads(nav_msg.data) == nav and nav.get('map_ns', stamp) == stamp,
              'navigation status mismatch')
        od, o = single('odom')
        xyz, quat, yaw = pose_values(od.pose.pose)
        tr = traces[stamp]
        check(od.child_frame_id == 'base_footprint' and od.header.frame_id == o['frame']
              and xyz == o['xyz'] == tr['odom_xyz'] and quat == o['xyzw'] == tr['odom_xyzw']
              and yaw == o['yaw'] and ('measured_pose' not in nav or [*xyz[:2],yaw] == nav['measured_pose'][:3])
              and [*xyz[:2],yaw] == tr['odom_xyyaw'], 'odometry mismatch')
        check(math.dist(xyz,[tr['map_x'],tr['map_y'],tr['z']]) <= 2.e-7
              and abs(math.remainder(yaw-tr['yaw'], math.tau)) < 1.e-7, 'entity/odometry mismatch')
        path, p = single('path')
        check(path.header.frame_id == p['frame'], 'path frame mismatch')
        route = check_path(path, p, nav, xyz)
        statuses = [json.loads(msg.data) for msg, _ in captured[v,EXEC]]
        check(statuses == original[stamp,EXEC], 'execution status order or payload mismatch')
        check(all(s['entity_xyyaw'] == [tr['map_x'],tr['map_y'],tr['yaw']] for s in statuses),
              'execution entity mismatch')
        def matches_feedback(s):
            source_matches = (s.get('source_version') == tr['source_version'] or
                              ('source_version' not in s and tr['signed_m'] == tr['turn_rad'] == 0.))
            return (s['path_stamp_ns'] == tr['source_plan_ns'] and s['nav_ack_ns'] == tr['nav_ack_ns']
                    and source_matches and s['state'] == tr['state'] and s['reason'] == tr['reason'])
        check(any(map(matches_feedback, statuses)), 'missing motion feedback status')
        following = traces[stamp+STEP]
        acknowledged = (following['source_version'] == v and following['source_plan_ns'] == stamp
                        and following['nav_ack_ns'] == stamp)
        moving = following['signed_m'] != 0. or following['turn_rad'] != 0.
        if moving:
            check(nav['ok'] is True and acknowledged, 'movement without same-version authorization')
        else:
            check(math.dist(xyz, following['odom_xyz']) < 2.e-7
                  and abs(math.remainder(yaw-following['odom_xyyaw'][2], math.tau)) < 1.e-7,
                  'stationary command contradicts feedback')
        frames.append(dict(version=v, stamp_ns=stamp, ht_sha256=canonical, raw_ht_sha256=raw_sha,
                           execution_messages=len(statuses), path=route, status=nav['status'],
                           approved=nav['ok'], next_plan_acknowledged=acknowledged,
                           ingress=nav.get('ingress'), word=nav['word'], odom_xyz_yaw=[*xyz,yaw],
                           next_signed_m=following['signed_m'], next_turn_rad=following['turn_rad']))
    return dict(ok=True, samples=len(records), records_sha256=digest(raw_log), original_sha256=hashes,
                frames=frames, scope='Archived messages, trajectory and acknowledgements only.')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--verify', action='store_true', help='read capture and original run offline')
    cli.add_argument('folder', type=Path)
    cli.add_argument('run', nargs='?', type=Path)
    args = cli.parse_args()
    if args.verify != (args.run is not None):
        cli.error('use NEW_DIRECTORY or --verify CAPTURE_DIRECTORY ORIGINAL_RUN_DIRECTORY')
    try:
        result = verify(args.folder, args.run) if args.verify else capture(args.folder)
    except Exception as exc:
        result = dict(ok=False, error=f'{type(exc).__name__}: {exc}')
    print(json.dumps(result, allow_nan=False, ensure_ascii=False, indent=2), flush=True)
    return 0 if result['ok'] else 2


if __name__ == '__main__':
    sys.exit(main())
