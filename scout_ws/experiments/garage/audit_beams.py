#!/usr/bin/env python3
"""Offline Helios spot-check against the original Garage mesh, with no ROS or GPU.

Run python3 -B audit_beams.py trajectory.jsonl. Exit 0 means the sampled hits
passed, 1 means a discrepancy, and 2 means incomplete data or a setup failure.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import runpy
import subprocess
import sys

import numpy as np

from audit_pose import GARAGE, GARAGE_HASH, TICK, load_mesh, read_poses, rotation

ARCHIVE = Path('/mnt/data/lzz/Scout_project/home/lzz/Documents/Codex/2026-12-13/a-b-top1-top6-3')
SPATIAL = ARCHIVE / 'outputs/coverage_lab/spatial'
TABLE = ARCHIVE / 'work/night_1215/env/qcap_in_q2/scenario/rays.bin'
TABLE_HASH = '2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662'
RAY = np.dtype([('id', '<u4'), ('off', '<u4'), ('o', '<f8', 3), ('d', '<f8', 3)])
# Origin and direction include wire float32 rounding and a 100 ms pose approximation.
# Range also includes DAE loader precision and the amplification at grazing incidence.
LIMITS = dict(origin_m=2.e-5, direction_rad=3.e-5, wire_length_m=1.e-5,
              first_hit_m=.002, wire_first_hit_m=.002)


def calibration():
    data = TABLE.read_bytes()
    if sha256(data).hexdigest() != TABLE_HASH:
        raise ValueError('unexpected Helios beam calibration')
    table = np.frombuffer(data, dtype=RAY)
    lookup = np.full(57600, -1, dtype=int)
    lookup[table['id']] = np.arange(len(table))
    return table, lookup


def firing_pose(start, end, fraction, turn):
    """Reconstruct the scan from consecutive measured poses, independently of the plugin."""
    delta = end - start
    delta[3:] = np.arctan2(np.sin(delta[3:]), np.cos(delta[3:]))
    p = start + fraction * delta
    if not turn:
        return p[:3], rotation(p)
    # On a continuous planar grade the normal stays fixed during a pivot. The
    # horizontal projection of the forward axis must still have the measured yaw.
    n = rotation(start)[:, 2]
    f = np.array([math.cos(p[5]), math.sin(p[5]), 0.])
    f[2] = -(n @ f) / n[2]
    f /= np.linalg.norm(f)
    return p[:3], np.column_stack((f, np.cross(n, f), n))


def sample(row, table, lookup):
    data = row['beams']
    if (not isinstance(data, list) or not data or
            any(not isinstance(b, list) or len(b) != 9 or
                not all(type(v) in (float, int) and math.isfinite(v) for v in b) for b in data)):
        raise ValueError('need nonempty finite 9-field beam samples')
    a = np.array(data, dtype=float)
    ids = a[:, 3]
    if (np.any((ids < 0) | (ids >= len(lookup)) | (ids != np.floor(ids)))
            or len(set(ids)) != len(ids)):
        raise ValueError('invalid or duplicate beam id')
    idx = lookup[ids.astype(int)]
    if np.any(idx < 0):
        raise ValueError('sample contains a masked beam')
    if np.any((a[:, 8] < .2) | (a[:, 8] > 15.)):
        raise ValueError('range outside 0.2 to 15 m')
    return a, table[idx]


def audit(raw, mesh):
    poses, times = read_poses(raw)
    if times[0] != TICK:
        raise ValueError('expected first stationary scan to end at 100 ms')
    rows = [json.loads(s) for s in raw.splitlines() if s.strip()]
    table, lookup = calibration()
    origin_xy = poses[0, :2]
    shift = np.r_[origin_xy, 0.]
    counts, failures = Counter(), Counter()
    peaks = dict.fromkeys(LIMITS, 0.)
    examples = []
    bad = 0
    offset_min, offset_max = TICK, 0
    max_end_error = max_normal_change = 0.
    for i, (row, end) in enumerate(zip(rows, poses, strict=True)):
        stamp = times[i]
        xy = np.array([row['map_x'], row['map_y']], dtype=float)
        if not np.isfinite(xy).all() or np.linalg.norm(xy + origin_xy - end[:2]) > 2.e-7:
            raise ValueError(f'{stamp}: map translation mismatch')
        start = poses[max(0, i-1)]
        turning = abs(math.remainder(end[5] - start[5], math.tau)) > 2.e-7
        moving = np.linalg.norm(end[:3] - start[:3]) > 2.e-7
        if turning and moving:
            raise ValueError(f'{stamp}: combined translation and pivot not supported')
        mode = 'pivot' if turning else ('travel' if moving else 'static')
        try:
            a, spec = sample(row, table, lookup)
        except ValueError as exc:
            raise ValueError(f'{stamp}: {exc}') from exc
        counts[mode] += len(a)
        offset_min = min(offset_min, int(spec['off'].min()))
        offset_max = max(offset_max, int(spec['off'].max()))
        normal_change = np.linalg.norm(rotation(start)[:, 2] - rotation(end)[:, 2])
        max_normal_change = max(max_normal_change, float(normal_change))
        # Always use the actual calibration offsets. A corrupted packet must not
        # change the independent prediction even when its offset is numeric.
        predicted = [firing_pose(start, end, int(t)/TICK, turning) for t in spec['off']]
        positions, rotations = map(np.stack, zip(*predicted))
        origins = positions + np.einsum('nij,nj->ni', rotations, spec['o'])
        directions = np.einsum('nij,nj->ni', rotations, spec['d'])
        received = a[:, 5:8] + shift
        ray = a[:, :3] - a[:, 5:8]
        length = np.linalg.norm(ray, axis=1)
        if (length < 1.e-9).any():
            raise ValueError(f'{stamp}: degenerate world hit')
        unit = ray / length[:, None]
        # Cast independently from both the reconstructed firing pose and the wire
        # vector. Closest hit starts at zero, so near-field occluders are retained.
        dist, ids = mesh.cast(origins, directions, 0., 15.)
        wire, wids = mesh.cast(received, unit, 0., 15.)
        error = dict(origin_m=np.linalg.norm(origins - received, axis=1),
                     direction_rad=np.arctan2(np.linalg.norm(np.cross(unit, directions), axis=1),
                                              np.sum(unit * directions, axis=1)),
                     wire_length_m=np.abs(length - a[:, 8]), first_hit_m=np.abs(dist - a[:, 8]),
                     wire_first_hit_m=np.abs(wire - a[:, 8]))
        if moving or turning:
            frozen = end[:3] + spec['o'] @ rotation(end).T
            max_end_error = max(max_end_error, float(np.linalg.norm(frozen - received, axis=1).max()))
        for key, values in error.items():
            peaks[key] = max(peaks[key], float(values[np.isfinite(values)].max(initial=0.)))
        for j in range(len(a)):
            flags = [key for key, values in error.items()
                     if not np.isfinite(values[j]) or values[j] > LIMITS[key]]
            if spec['off'][j] != a[j, 4]:
                flags.append('offset_ns')
            if flags:
                failures.update(flags)
                bad += 1
                if len(examples) < 8:
                    examples.append(dict(stamp_ns=stamp, mode=mode, beam_id=int(a[j, 3]),
                                         offset_ns=a[j, 4], expected_offset_ns=int(spec['off'][j]),
                                         range_m=a[j, 8], face=int(ids[j]), wire_face=int(wids[j]),
                                         flags=flags, errors={k: float(v[j]) if np.isfinite(v[j])
                                                              else None for k, v in error.items()}))
    return dict(ok=bad == 0, frames=len(rows), checked_hits=sum(counts.values()),
                hits_by_motion=dict(counts), offset_span_ns=[offset_min, offset_max],
                flagged_hits=bad, flags=dict(failures), first_flags=examples,
                max_finite_errors=peaks, limits=LIMITS, max_normal_change_chord=max_normal_change,
                max_origin_error_if_frozen_at_scan_end_m=max_end_error,
                mesh_sha256=GARAGE_HASH, table_sha256=TABLE_HASH,
                trajectory_sha256=sha256(raw).hexdigest(),
                scope='Sampled returned beams only. CPU first hits on the native DAE. '
                      '100 ms endpoint reconstruction assumes constant-rate travel or '
                      'a fixed surface normal during a pivot. Missing beams are not audited.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path)
    args = parser.parse_args()
    try:
        raw = args.trajectory.read_bytes()
        # The archive wrapper compiles raycast.cpp in a short-lived temporary
        # directory. It uses neither the running plugin nor a Gazebo mesh dump.
        mesh = runpy.run_path(str(SPATIAL / '__init__.py'))['Mesh'](load_mesh(GARAGE))
        try:
            report = audit(raw, mesh)
        finally:
            mesh.close()
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0 if report['ok'] else 1
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, OverflowError,
            subprocess.CalledProcessError) as exc:
        print(json.dumps(dict(ok=False, error=str(exc))))
        return 2


if __name__ == '__main__':
    sys.exit(main())
