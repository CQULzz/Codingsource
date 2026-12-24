"""Offline paired Orin test. No ROS nodes, command publishers or simulation step."""
import argparse
from contextlib import closing
from importlib import util
from itertools import islice
import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Header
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


def reference_package(directory):
    """Execute an explicitly supplied, trusted, separately extracted Python package."""
    name = "_scout_perception_reference"
    spec = util.spec_from_file_location(name, directory / "__init__.py")
    module = util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    from _scout_perception_reference import gpu, messages as transport
    return gpu.Pipeline, transport


def capture_events(fusion):
    """Keep T119 buffer references only. Sentinel slots have undefined payloads."""
    original = fusion.kernels['emit_rays']

    def wrapped(grid, block, args):
        original(grid, block, args)
        fusion.event_buffers = args[-4:]

    fusion.kernels['emit_rays'] = wrapped


def event_values(fusion):
    import cupy as cp
    cells, upper, decrement, inflation = fusion.event_buffers
    ids = cp.flatnonzero(cells < fusion.width**2)
    del fusion.event_buffers
    return (ids, cells[ids], upper[ids], decrement[ids], inflation[ids])


def serialized(transport, ns, packet, cloud):
    header = Header(frame_id='map')
    header.stamp.sec, header.stamp.nanosec = divmod(int(ns), 10**9)
    yield serialize_message(transport.grid(header, packet))
    yield serialize_message(transport.elevation(header, packet))
    if cloud is not None:
        yield serialize_message(transport.cloud(header, cloud))


def diagnostics(row):
    return {k: v for k, v in row.items() if not k.endswith(('_ms', '_bytes'))}


def compare(name, path, count, warmup, weights, reference=None, check_events=False):
    from scout_perception.gpu import Pipeline
    sim = name in ('indoor', 'garage')
    streams = simulation_frames(path) if sim else real_frames(name, recording.validate(name, path))
    other, transport = reference_package(reference) if reference else (Pipeline, messages)
    profiles = ('optimized' if reference else 'reference', 'optimized')
    models = [cls(runtime.RAW, weights, simulation=sim,
                  terrain_profile='local_plane' if name == 'garage' else 'flat',
                  compute_profile=profile) for cls, profile in zip((other, Pipeline), profiles)]
    fusions = [model.mapper.deterministic_fusion for model in models]
    for fusion in fusions:
        fusion.fuse = capture_stats(fusion)
        if check_events and not sim:
            capture_events(fusion)
    event_count = 0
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
        if diagnostics(old) != diagnostics(new):
            raise RuntimeError(f"Non-timing diagnostics differ at {ns}")
        if not sim:
            same((ns, 'cloud'), cloud_a, cloud_b)
        if list(serialized(transport, ns, a, cloud_a)) != list(serialized(messages, ns, b, cloud_b)):
            raise RuntimeError(f"ROS serialized bytes differ at {ns}")
        same((ns, 'fusion_stats'), *(f.last_stats.get() for f in fusions))
        if sim or check_events:
            left, right = [f.audit121 if sim else event_values(f) for f in fusions]
            event_count += len(left[1 if sim else 0])
            for k in range(6 if sim else 5):
                same((ns, 'ray', k), left[k].get(), right[k].get())
        for key in ('elevation_map', 'normal_map', 'observation_stamps', 'new_map', 'last_bins'):
            same((ns, key), *(getattr(m.mapper, key).get() for m in models))
        samples.append([[r[k] for k in ('map_ms', 'ht_ms', 'pipeline_ms')] for r in (old, new)])
        print(json.dumps(dict(source=name, frame=index+1, ns=ns, timings=samples[-1])), flush=True)
    if len(samples) != count:
        raise RuntimeError(f"Only {len(samples)} of {count} requested frames")
    values = np.array(samples[warmup:])
    print(json.dumps(dict(source=name, matched=count, excluded_from_timing=warmup,
                          columns=['map_ms', 'ht_ms', 'pipeline_ms'],
                          order=['previous_optimized' if reference else 'reference', 'optimized'],
                          matched_ray_events=event_count if sim or check_events else None,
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
    parser.add_argument('--reference-package', type=Path,
                        help='trusted previous package directory, compare its optimized profile')
    parser.add_argument('--check-events', action='store_true',
                        help='retain and compare recorded T119 ray events outside the timed region')
    args = parser.parse_args()
    if not 0 <= args.warmup < args.frames:
        parser.error('expected 0 <= warmup < frames')
    compare(args.source, args.path, args.frames, args.warmup, args.weights,
            args.reference_package, args.check_events)
