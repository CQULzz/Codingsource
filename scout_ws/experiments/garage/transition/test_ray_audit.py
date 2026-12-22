"""Read-only CPU checks for the Garage crest ray verifier.

Only archived odometry/points and optional original contact-regression samples.
No ROS runtime. The old bags have NO genuine one-millisecond readbacks.
"""
import argparse
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import struct
import time

import numpy as np
from scipy.spatial.transform import Rotation

from ray_audit import (COUNT, CPU_SHA256, GARAGE_HASH, LIMITS, TABLE_HASH, TICK, RayAudit,
                       firing_poses, packet, require, rotate)

HERE = Path(__file__).resolve().parent
E = HERE.parents[2]/'evidence/garage'
BAGS = {
    'flat': ((40., 34.), 3, '04ea1e22b611d47aade97bdc1df5d51e97759210d08c50d3350a538bde29277c'),
    'slope': ((40., 39.), 3, 'fd069bf445760fac8c2a6c988ff2f3adb4441c948b6e51b875bb6c36d6c3d2bb'),
    'nav36_02': ((40., 39.), 20, 'd0642c149ab74c7472d1a7399a44938055fc5db3082a5bb40bdfa2bba15ecc29'),
}


def odometry(raw, ts, xy):
    require(len(raw) == 724 and raw[:4] == b'\0\1\0\0' and
            struct.unpack_from('<iII', raw, 4) == (*divmod(ts, 10**9), 4) and
            raw[16:39] == b'map\0\x0f\0\0\0base_footprint\0', 'invalid_archive_odom')
    xyz = np.array(struct.unpack_from('<3d', raw, 44))
    quat = np.array(struct.unpack_from('<4d', raw, 68))
    twist = np.array(struct.unpack_from('<6d', raw, 388))
    require(abs(np.linalg.norm(quat)-1.) < 1e-8 and np.isfinite([*xyz, *twist]).all(),
            'invalid_archive_pose')
    return np.r_[xyz+np.r_[xy, 0.], Rotation.from_quat(quat).as_euler('xyz')], twist


def check_samples(tag):
    xy, n, expected = BAGS[tag]
    path = E/tag/'sample/sample_0.db3'
    require(sha256(path.read_bytes()).hexdigest() == expected, 'wrong_bag')
    data = {}
    with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as db:
        for topic, ts, raw in db.execute("SELECT t.name, m.timestamp, m.data FROM messages m "
                                         "JOIN topics t ON t.id=m.topic_id "
                                         "WHERE t.name IN ('/scout/points','/scout/odom')"):
            require((ts, topic) not in data, 'duplicate_sensor_message')
            data[ts, topic] = raw
    require(len(data) == 2*n, 'unpaired_messages')
    audit = RayAudit(xy)
    frames, negative = [], {}
    try:
        fractions = audit.table['off'][:, None].astype(float) / TICK
        prev = None
        for i in range(n):
            ts = (i+1)*TICK
            od = data[ts, '/scout/odom']
            blob = data[ts, '/scout/points']
            end, twist = odometry(od, ts, xy)
            if prev is None:
                require(np.linalg.norm(twist) <= 1e-8 and np.linalg.norm(end[:2]-xy) < 1e-8,
                        'first_scan_not_stationary')
                prev = end
            require(np.linalg.norm(end[3:]-prev[3:]) < 1e-8 and np.linalg.norm(twist[1:]) < 1e-8,
                    'not_constant_attitude')
            delta = end[:3]-prev[:3]
            require(np.linalg.norm(delta-.1*Rotation.from_euler('xyz',end[3:]).apply(twist[:3])) < 1e-8,
                    'not_consistent_with_constant_translation')
            # Direct interpolation of the two 100 ms endpoints, never passed to the
            # measured-readback API as if they were 101 simulator observations.
            firing = prev + fractions*(end-prev)
            hits, payload_sha = packet(blob, ts)
            report = audit._verify(firing, hits)
            frames.append(dict(stamp_ns=ts, cloud_sha256=payload_sha, cdr_sha256=sha256(blob).hexdigest(),
                               odom_cdr_sha256=sha256(od).hexdigest(), **report))
            if tag == 'flat' and i == 0:
                # Corrupt only private in-memory copies for negative controls.
                for k, now, body in [('missing_cloud',ts,None),('missing_1ms',ts,blob),
                                     ('wrong_time',2*ts,blob),('truncated',ts,blob[:-1])]:
                    trial = audit.frame(now, None, body)
                    require(not trial['ok'], 'invalid input accepted')
                    negative[k] = trial['error']
                sample = hits.copy()
                sample['o'][0,0] += .001
                sample['off'][1] += 1
                fail = audit._verify(firing, sample[0:-1])
                require(all(k in fail['flag_counts'] for k in ('origin_m','wrong_offset_ns','missing_return')),
                        'mutated hits accepted')
                negative['altered_origin_time_and_missing_hit'] = fail['first_flags']
            prev = end
    finally:
        audit.close()
    return dict(ok=all(f['ok'] for f in frames), source=tag, frames=frames,
                db3_sha256=expected, shift_xy=xy, controls=negative,
                pose_source='legacy_constant_translation_100ms_odometry_only', measured_1ms=False)


def check_cpu(path):
    """No lidar was recorded during the CPU-only wheel contact regression."""
    with np.load(path, allow_pickle=False) as f:
        poses, timestamps = f['poses'], f['stamps']
    require(poses.shape == (12001, 6) and np.array_equal(timestamps, np.arange(12001)*1000000),
            'expected 12000 original 1 ms contact increments')
    from audit_beams import calibration
    table, _ = calibration()
    offsets = table['off']
    index = np.unique(np.r_[0, np.arange(0, len(table), 113), len(table)-1])
    largest, largest_dir, chord_sag = 0., 0., 0.
    for i in range(0, 12000, 100):
        window = poses[i:i+101]
        predicted = firing_poses(window, offsets)
        origins = predicted[:, :3]+rotate(table['o'], predicted)
        dirs = rotate(table['d'], predicted)
        t = offsets[index]/1e6
        j = np.floor(t).astype(int)
        # Independent time-domain interpolation with an unwrapped yaw branch.
        p = window.copy()
        p[:,5] = np.unwrap(p[:,5])
        expected = np.stack([np.interp(t, np.arange(101), p[:,k]) for k in range(6)], axis=1)
        R = Rotation.from_euler('xyz',expected[:,3:])
        error = origins[index]-expected[:,:3]-R.apply(table['o'][index])
        derror = dirs[index]-R.apply(table['d'][index])
        largest = max(largest, float(np.linalg.norm(error,axis=1).max()))
        largest_dir = max(largest_dir, float(np.linalg.norm(derror,axis=1).max()))
        f = (t/100.)[:,None]
        chord = ((1-f)*(p[0,:3]+Rotation.from_euler('xyz',p[0,3:]).apply(table['o'][index]))+
                 f*(p[-1,:3]+Rotation.from_euler('xyz',p[-1,3:]).apply(table['o'][index])))
        chord_sag = max(chord_sag, float(np.linalg.norm(origins[index]-chord,axis=1).max()))
    return dict(ok=max(largest,largest_dir)<1.e-11, scope='CPU contact-only calibration interpolation '
                'check, no Gazebo, no recorded sensor returns and no generated cloud.',
                contact_sha256=sha256(path.read_bytes()).hexdigest(),steps=12000,windows=120,
                calibrated_offsets_evaluated=120*len(table),scipy_cross_checks=120*len(index),
                max_origin_m=largest,max_direction_chord=largest_dir,peak_100ms_chord_difference_m=chord_sag)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contact-only', type=Path)
    args = parser.parse_args()
    if args.contact_only:
        report = check_cpu(args.contact_only)
    else:
        cases = [check_samples(k) for k in BAGS]
        frames = [f for q in cases for f in q['frames']]
        report = dict(ok=all(c['ok'] for c in cases), archives=cases, frames=len(frames),
                      emitted=sum(f['emitted'] for f in frames), hits=sum(f['hits'] for f in frames),
                      nonreturns=sum(f['nonreturns'] for f in frames), limits=LIMITS,
                      mesh_sha256=GARAGE_HASH, table_sha256=TABLE_HASH, cpu_sha256=CPU_SHA256,
                      overlap='Archived bags may overlap. Counts include repetitions.',
                      measured_substep_cloud_validation=False)
    report.update(source_sha256={p:sha256((HERE/p).read_bytes()).hexdigest()
                                 for p in ('ray_audit.py','test_ray_audit.py')})
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
