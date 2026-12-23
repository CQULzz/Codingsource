"""Offline paired Orin test. No ROS nodes, command publishers or simulation step."""
import argparse
from contextlib import closing
from itertools import islice
import json
from pathlib import Path
import sqlite3

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from scout_perception import bag, messages, recording, runtime


def simulation_frames(path):
    with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as con:
        pending = {}
        last_ns = -1
        types = {'/scout/points': PointCloud2, '/scout/odom': Odometry}
        sql = ('SELECT name,data FROM messages JOIN topics ON topics.id=messages.topic_id '
               'WHERE name IN (?,?) ORDER BY timestamp,messages.id')
        for name, payload in con.execute(sql, tuple(types)):
            msg = deserialize_message(payload, types[name])
            ns = bag.time_ns(msg)
            pair = pending.setdefault(ns, {})
            if ns <= last_ns or name in pair:
                raise ValueError(f"Repeated or unordered input: {name} at {ns}")
            pair[name] = msg
            if len(pair) == 2:
                if min(pending) != ns:
                    raise ValueError(f"Missing simulation input before {ns}")
                last_ns = ns
                pc = pair['/scout/points']
                pose = pair['/scout/odom'].pose.pose
                del pending[ns]
                yield ns, bag.xyz(pc), bag.matrix(pose.orientation, pose.position), None, messages.origins(pc)


def real_frames(name, path):
    for scan, base, lidar, _, _ in recording.frames(name, path):
        yield bag.time_ns(scan), bag.xyz(scan), base, lidar, None


def same(label, left, right):
    a, b = np.asarray(left), np.asarray(right)
    if a.shape != b.shape or a.dtype != b.dtype or a.tobytes() != b.tobytes():
        raise RuntimeError(f"Mismatch at {label}")


def capture_stats(fusion):
    # Keep the returned GPU array for comparison outside the timed region.
    original = fusion.fuse

    def wrapped(*args, **kwargs):
        fusion.last_stats = original(*args, **kwargs)
        return fusion.last_stats

    return wrapped


def compare(name, path, count, warmup, weights):
    from scout_perception.gpu import Pipeline
    sim = name in ('indoor', 'garage')
    streams = simulation_frames(path) if sim else real_frames(name, recording.validate(name, path))
    models = [Pipeline(runtime.RAW, weights, simulation=sim,
                       terrain_profile='local_plane' if name == 'garage' else 'flat',
                       compute_profile=profile) for profile in ('reference', 'optimized')]
    if sim:
        for model in models:
            fusion = model.mapper.deterministic_fusion
            fusion.fuse = capture_stats(fusion)
    samples = []
    for index, (ns, xyz, base, lidar, origins) in enumerate(islice(streams, count)):
        records = [None, None]
        # Two independent map histories, identical input, alternate the first caller.
        for j in (index % 2, 1-index % 2):
            records[j] = models[j].step(ns, xyz, base, lidar, origins=origins)
        (a, cloud_a, old), (b, cloud_b, new) = records
        if a.keys() != b.keys():
            raise RuntimeError(f"Fields differ at {ns}")
        for key in a:
            same((ns, key), a[key], b[key])
        if not sim:
            same((ns, 'cloud'), cloud_a, cloud_b)
        else:
            same((ns, 'fusion_stats'), *(m.mapper.deterministic_fusion.last_stats.get() for m in models))
            left, right = [m.mapper.deterministic_fusion.audit121 for m in models]
            for k in range(6):
                same((ns, 'ray', k), left[k].get(), right[k].get())
        for key in ('elevation_map', 'normal_map', 'observation_stamps', 'new_map'):
            same((ns, key), *(getattr(m.mapper, key).get() for m in models))
        samples.append([[r[k] for k in ('map_ms', 'ht_ms', 'pipeline_ms')] for r in (old, new)])
        print(json.dumps(dict(source=name, frame=index+1, ns=ns, timings=samples[-1])), flush=True)
    if len(samples) != count:
        raise RuntimeError(f"Only {len(samples)} of {count} requested frames")
    values = np.array(samples[warmup:])
    print(json.dumps(dict(source=name, matched=count, excluded_from_timing=warmup,
                          columns=['map_ms', 'ht_ms', 'pipeline_ms'],
                          order=['reference', 'optimized'],
                          median=np.median(values, axis=0).tolist(),
                          mean=values.mean(axis=0).tolist(),
                          p95=np.percentile(values, 95, axis=0).tolist())), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', choices=['september', 'october', 'indoor', 'garage'])
    parser.add_argument('path', type=Path, help='Real bag directory or simulation SQLite bag file')
    parser.add_argument('--weights', type=Path, default=runtime.WEIGHTS)
    parser.add_argument('--frames', type=int, required=True)
    parser.add_argument('--warmup', type=int, default=3)
    args = parser.parse_args()
    if not 0 <= args.warmup < args.frames:
        parser.error('expected 0 <= warmup < frames')
    compare(args.source, args.path, args.frames, args.warmup, args.weights)
