"""Bounded study controller. The installed study script is assembled by stage.py.
No ROS context or world is constructed by importing this module.
"""
from hashlib import sha256
import json
import math
import os
from pathlib import Path as FilePath
import time

TICK = 100_000_000


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def file_hash(path):
    h = sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def durable(f):
    f.flush()
    os.fsync(f.fileno())


def save_once(path, value):
    tmp = path.with_name('.' + path.name + '.writing')
    with tmp.open('x') as f:
        json.dump(value, f, allow_nan=False, indent=2)
        f.write('\n')
        durable(f)
    # Hard link gives atomic no-overwrite publication, including when read concurrently.
    os.link(tmp, path)
    tmp.unlink()
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def same_pose(a, b, tol=2.e-7):
    return (len(a) >= 3 and len(b) >= 3 and math.dist(a[:2], b[:2]) <= tol and
            abs(math.remainder(a[2]-b[2], math.tau)) <= tol)


def check_report(r, t, pose, poses):
    require(isinstance(r,dict) and type(r.get('ok')) is bool and
            type(r.get('version')) is int and r['version']*TICK == t and
            all(type(r.get(k)) is int and r[k] == t for k in ('stamp_ns','plan_ns','map_ns')),
            'missing, stale, or mismatched navigation report')
    require(r.get('status') != 'input_rejected' and same_pose(r['measured_pose'], pose),
            'navigation input error or wrong measured pose')
    require(type(poses) is int and poses >= 0 and r.get('path_poses') == poses
            and (poses > 0) == r['ok'], 'verdict/path mismatch')


class Budget:
    def __init__(self, count):
        require(type(count) is int and count >= 2, 'invalid observation count')
        self.limit = count
        self.published = self.frames = 0
        self.locked = False
        self.receipt = None

    def authorize(self, measured, distance, angle):
        require(not self.locked and self.published == self.frames < self.limit and
                measured == self.frames*TICK, 'duplicate, mistimed or post-budget step')
        require(math.isfinite(distance) and math.isfinite(angle) and abs(distance) <= .0600000001
                and abs(angle) <= .1200000001 and not (distance and angle), 'invalid step')
        if measured:
            require(self.receipt and self.receipt['stamp_ns'] == measured, 'no current receipt')
            require(self.receipt['ok'] or not (distance or angle), 'motion after refusal')
        else:
            require(not (distance or angle), 'first readback must be stationary')
        # A failed publish/readback is fatal. It never consumes a second permission.
        self.receipt = None
        self.published += 1
        self.locked = self.published == self.limit

    def readback(self, measured):
        require(self.frames+1 == self.published and measured == self.published*TICK,
                'missing or extra entity readback')
        self.frames += 1

    def accept(self, measured, pose, report, poses):
        require(self.frames == self.published > 0 and self.frames*TICK == measured
                and self.receipt is None, 'unexpected or duplicate response')
        check_report(report, measured, pose, poses)
        self.receipt = report

    def terminal(self, raw_status, pose, entity, path_poses, session, trajectory):
        require(self.locked and self.frames == self.published == self.limit and self.receipt
                and self.receipt == json.loads(raw_status), 'terminal receipt unavailable')
        t = self.limit*TICK
        check_report(self.receipt, t, pose, path_poses)
        require(same_pose(pose, entity), 'terminal entity mismatch')
        return dict(session=session, locked=True, motion_issued=False, frames=self.frames,
                    intervals=self.frames-1, published_steps=self.published, stamp_ns=t,
                    nav_ack_ns=t, source_version=self.limit, source_plan_ns=t,
                    source_status=self.receipt, source_status_raw=raw_status,
                    source_status_sha256=sha256(raw_status.encode()).hexdigest(),
                    entity_xyyaw=entity, odom_xyyaw=pose, path_poses=path_poses,
                    trajectory_sha256=file_hash(trajectory), wall_ns=time.time_ns())


def bounded(Execution, next_motion, planar, ns, ros):
    """Use the frozen executor's path validation, real control law and world readback."""
    class StudyExecution(Execution):
        def __init__(self, session):
            self.gate = Budget(int(os.environ['SCOUT_SIM_OBSERVATION_LIMIT']))
            self.session = session
            self.path_msg = self.status_raw = None
            super().__init__(session)
            self.folder = FilePath(self.trace.name).parent
            require(self.trace_status and self.sync and self.get_namespace() == session and
                    self.step.topic_name == session+'/planar_trajectory' and
                    self.speed == .6 and self.turn_rate == 1.2 and self.step_period == .1 and
                    self.nav_timeout == 120. and self.feedback_timeout == 3., 'study settings mismatch')
            self.outgoing = (self.folder/'published_feedback.jsonl').open('x', buffering=1)

        def log_execution(self, data):
            self.outgoing.write(json.dumps(data, allow_nan=False, separators=(',',':'))+'\n')

        def on_path(self, msg):
            require(self.measured and ns(msg.header.stamp) == self.measured
                    and self.path_msg is None and msg.header.frame_id == 'map', 'unexpected Path')
            self.path_msg = msg
            if not self.gate.locked:
                super().on_path(msg)
                require(self.path_time == self.measured and self.state != 'rejected', 'Path rejected')
            else:
                for item in msg.poses:
                    require(item.header.frame_id in ('map',''), 'invalid terminal path frame')
                    planar(item.pose)

        def on_nav(self, msg):
            require(self.measured and self.status_raw is None and
                    json.loads(msg.data)['stamp_ns'] == self.measured, 'unexpected navigation ACK')
            self.status_raw = msg.data
            if not self.gate.locked:
                super().on_nav(msg)

        def pipeline_ready(self):
            topics = ('/scout/ht','/scout/odom','/scout/path','/scout/navigation_status',
                      '/scout/actions','/scout/execution_status')
            return super().pipeline_ready() and all(
                any(s.node_name == 'scout_study_recorder' for s in self.get_subscriptions_info_by_topic(k))
                for k in topics)

        def move(self, distance, angle):
            if self.measured:
                require(self.ack == self.path_time == self.measured and
                        self.plan == self.gate.receipt and self.ok is self.plan['ok'],
                        'step does not match accepted receipt')
            require(all(self.count_publishers(k) == 1 for k in ('/scout/ht','/scout/odom','/scout/path',
                        '/scout/navigation_status','/scout/points')), 'study participants changed')
            self.gate.authorize(self.measured, distance, angle)
            self.path_msg = self.status_raw = None
            super().move(distance, angle)
            self.gate.readback(self.measured)

        def finish(self):
            # All motion is already latched off. Do not call next_motion, report or clear.
            actual = planar(self.physical(self.measured))
            require(self.clock_ns == self.measured and same_pose(actual, self.entity_pose), 'terminal pose changed')
            durable(self.trace)
            durable(self.outgoing)
            path = self.folder/'terminal.json'
            row = self.gate.terminal(self.status_raw, self.pose, actual, len(self.path_msg.poses),
                                     self.session, FilePath(self.trace.name))
            row['published_feedback_sha256'] = file_hash(FilePath(self.outgoing.name))
            save_once(path, row)
            seal = self.folder/'seal.json'
            self.wait(seal.is_file, 300., 'terminal archive confirmation timeout')
            ack = json.loads(seal.read_bytes())
            require(ack['session'] == self.session and ack['terminal_sha256'] == file_hash(path)
                    and ack['trajectory_sha256'] == row['trajectory_sha256'] and ack['complete'] is True
                    and self.measured == self.clock_ns == self.gate.limit*TICK,
                    'invalid archive confirmation')
            require(same_pose(planar(self.physical(self.measured)), actual), 'movement after terminal receipt')
            save_once(self.folder/'closed.json', dict(session=self.session, stamp_ns=self.measured,
                published_steps=self.gate.published, seal_sha256=file_hash(seal), locked=True))
            self.outgoing.close()

        def run(self):
            self.wait(self.matched, 120., 'AEDE plugin discovery')
            self.physical(0)
            self.wait(self.pipeline_ready, 120., 'study participants not matched')
            while ros.ok():
                d = a = 0.
                if self.route:
                    self.index, d, a = next_motion(self.pose, self.route, self.index, self.speed, self.turn_rate)
                    if self.index == len(self.route):
                        self.clear('reached', 'all_waypoints')
                started = time.monotonic()
                self.move(d, a)
                self.wait(lambda: self.status_raw is not None and self.path_msg is not None,
                          self.nav_timeout, 'missing same-stamp navigation or Path')
                self.gate.accept(self.measured, self.pose, json.loads(self.status_raw), len(self.path_msg.poses))
                if self.gate.locked:
                    return self.finish()
                require(self.plan == self.gate.receipt and (self.ok is False or self.route),
                        'accepted command unavailable')
                due = started+self.step_period
                while time.monotonic() < due and ros.ok():
                    ros.spin_once(self, timeout_sec=max(0., due-time.monotonic()))
                if self.ok is not True:
                    self.route = []

    return StudyExecution
