#!/usr/bin/env python3
"""Offline AEDE sweep audit. Never import scene truth in a planner.

Usage: python3 check_sweep.py gazebo_mesh.f64 measured.jsonl
Each map-frame base_footprint record is [x,y,z,yaw] (m, rad), a mapping
with those keys, or {"stamp_ns": ..., "xyz_yaw": [x,y,z,yaw]}.
Supply a JSON list, JSONL, or a report containing a full "trajectory" list.
Record every odometry tick. Sparse milestone samples cannot verify a run.
Exit 0 = no flags, 1 = possible conflict or ground anomaly, 2 = invalid input.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np


# Outer prism covers the Scout box, four wheel cylinders and sensor mast.
# Ignore the lowest 5 mm for tread contact. Ground checks are separate.
HALF = np.array([.465, .350])
RADIUS = float(np.linalg.norm(HALF))
BOTTOM, TOP = .005, 1.0
GROUND_TOL = .02
STEP = .015
EPS = 1.e-9
WHEELS = np.array([(x, y + dy) for x in (.249, -.249)
                   for y in (-.29153, .29153) for dy in (-.05, 0., .05)])


def poses(raw):
    try:
        rows = json.loads(raw)
    except json.JSONDecodeError:
        rows = [json.loads(line) for line in raw.splitlines() if line.strip()]
    if isinstance(rows, dict):
        rows = rows['trajectory']
    if not isinstance(rows, list) or len(rows) < 2:
        raise ValueError('need at least two measured poses, including the initial pose')
    points, times = [], []
    for row in rows:
        stamp = None
        if isinstance(row, dict):
            stamp = row.get('stamp_ns')
            row = row['xyz_yaw'] if 'xyz_yaw' in row else [row[k] for k in ('x', 'y', 'z', 'yaw')]
        if (not isinstance(row, list) or len(row) != 4 or
                not all(type(x) in (int, float) and math.isfinite(x) for x in row)):
            raise ValueError('expected four finite numeric fields x, y, z, yaw')
        points.append(row)
        times.append(stamp)
    timed = any(t is not None for t in times)
    if timed and (not all(type(t) is int and t >= 0 for t in times) or
                  any(t - s != 100_000_000 for s, t in zip(times, times[1:]))):
        raise ValueError('need all consecutive 100 ms odometry stamps, no gaps or duplicates')
    path = np.array(points, dtype=np.float64)
    if np.ptp(path[:, 2]) > 1.e-6:
        raise ValueError('expected fixed-height planar Scout poses')
    return path, times if timed else None


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def triangle_box(tri, half):
    """Triangle vs origin-centred 3D box SAT. Touching counts as overlap."""
    keep = np.all((tri.min(axis=1) <= half + EPS) & (tri.max(axis=1) >= -half - EPS), axis=1)
    if not keep.any():
        return keep
    t = tri[keep]
    edges = np.roll(t, -1, axis=1) - t
    # Three box normals were tested above. Remaining axes: triangle normal
    # and the nine edge cross-products. Parallel (zero) axes cannot separate.
    axes = [np.cross(edges[:, 0], edges[:, 1])]
    axes.extend(np.cross(edges[:, j], axis) for j in range(3) for axis in np.eye(3))
    overlap = np.ones(len(t), dtype=bool)
    for axis in axes:
        radius = np.abs(axis) @ (half + EPS)
        projected = np.einsum('ijk,ik->ij', t, axis)
        overlap &= (projected.min(axis=1) <= radius) & (projected.max(axis=1) >= -radius)
    keep[keep] = overlap
    return keep


def swept_box(tri, first, last, depth=0):
    """Enclose the whole continuous interval, including rotating corners."""
    centre = .5 * (first + last)
    rot = rotation(centre[3])
    # Any corner travels at most this chord from its mid-yaw position.
    pad = 2. * RADIUS * math.sin(.25 * abs(last[3] - first[3]))
    xy = HALF + pad + .5 * np.abs((last[:2] - first[:2]) @ rot)
    hz = .5 * (TOP - BOTTOM + abs(last[2] - first[2]))
    centre[2] += .5 * (TOP + BOTTOM)
    local = tri - centre[:3]
    local[:, :, :2] = local[:, :, :2] @ rot
    flags = triangle_box(local, np.array([xy[0], xy[1], hz]))
    # A marginal overlap may come solely from rotation padding. Bisect
    # ambiguous intervals until that extra allowance is below 0.5 mm.
    if pad > .0005 and flags.any() and depth < 5:
        middle = .5 * (first + last)
        candidates = tri[flags]
        flags[flags] = (swept_box(candidates, first, middle, depth + 1) |
                        swept_box(candidates, middle, last, depth + 1))
    return flags


def ground(tri, pose):
    """Highest surface under each left/centre/right tyre-width probe."""
    xy = WHEELS @ rotation(pose[3]).T + pose[:2]
    a = tri[:, 0]
    u, v = tri[:, 1] - a, tri[:, 2] - a
    normal = np.cross(u, v)
    valid = np.abs(normal[:, 2]) > 1.e-13
    if not valid.any():
        return xy, np.full(len(xy), np.nan)
    a, u, v, det = a[valid], u[valid], v[valid], normal[valid, 2]
    dx, dy = (xy[:, None, :] - a[:, :2]).transpose(2, 0, 1)
    s = (dx * v[:, 1] - dy * v[:, 0]) / det
    t = (dy * u[:, 0] - dx * u[:, 1]) / det
    dz = a[:, 2] + s * u[:, 2] + t * v[:, 2] - pose[2]
    inside = (s >= -EPS) & (t >= -EPS) & (s + t <= 1. + EPS) & (dz <= .20)
    best = np.max(np.where(inside, dz, -np.inf), axis=1)
    best[~np.isfinite(best)] = np.nan
    return xy, best


def audit(mesh, path, times):
    lo, hi = mesh.min(axis=1), mesh.max(axis=1)
    collisions = missing = uneven = probes = intervals = 0
    least = greatest = None
    examples = {}
    cache = None
    length = total_turn = 0.
    for i, (start, end) in enumerate(zip(path, path[1:])):
        delta = end - start
        delta[3] = math.remainder(delta[3], math.tau)
        d, angle = float(np.linalg.norm(delta[:2])), abs(delta[3])
        if times and (d > .100001 or angle > math.pi / 20 + 1.e-6):
            raise ValueError(f'segment {i} exceeds the 100 ms Scout motion limits')
        if d > 1.e-6 and angle > 1.e-6:
            raise ValueError(f'segment {i} mixes translation and yaw, need individual motion endpoints')
        length += d
        total_turn += angle
        # This also bounds wheel probe travel between consecutive samples.
        n = max(1, math.ceil((d + RADIUS * angle) / STEP))
        for k in range(n):
            p, q = start + delta * (k / n), start + delta * ((k + 1) / n)
            # Refresh a local triangle set when leaving the central metre.
            if cache is None or np.max(np.abs(p[:2] - cache)) > .5:
                cache = p[:2].copy()
                lower = np.r_[cache - 1.5, p[2] - .5]
                upper = np.r_[cache + 1.5, p[2] + TOP + 1.e-5]
                ids = np.flatnonzero(((hi >= lower) & (lo <= upper)).all(axis=1))
                tri = mesh[ids]
            hit = np.flatnonzero(swept_box(tri, p, q))
            intervals += 1
            if len(hit):
                collisions += 1
                examples.setdefault('envelope', dict(segment=i, fraction=[k/n, (k+1)/n],
                                                      triangle=int(ids[hit[0]])))
            for sample in ([p, q] if intervals == 1 else [q]):
                xy, dz = ground(tri, sample)
                probes += len(xy)
                finite = np.isfinite(dz)
                bad = finite & (np.abs(dz) > GROUND_TOL)
                missing += int((~finite).sum())
                uneven += int(bad.sum())
                if finite.any():
                    a, b = float(np.nanmin(dz)), float(np.nanmax(dz))
                    least = a if least is None else min(a, least)
                    greatest = b if greatest is None else max(b, greatest)
                if not finite.all() or bad.any():
                    j = int(np.flatnonzero(~finite | bad)[0])
                    examples.setdefault('ground', dict(segment=i, probe_xy=xy[j].tolist(),
                                                        dz_m=float(dz[j]) if finite[j] else None))
    return dict(ok=not (collisions or missing or uneven), triangles=len(mesh), poses=len(path),
                checked_stamp_range_ns=[times[0], times[-1]] if times else None,
                distance_m=length, absolute_turn_rad=total_turn,
                envelope=dict(length_m=2*HALF[0], width_m=2*HALF[1], z_m=[BOTTOM, TOP],
                              intervals=intervals, flagged_intervals=collisions),
                ground=dict(probes=probes, missing=missing, height_flags=uneven,
                            tolerance_m=GROUND_TOL, min_dz_m=least, max_dz_m=greatest,
                            max_probe_step_m=STEP), first_flags=examples,
                scope='Conservative swept prism above tread contact. Sampled ground support only. '
                      'No contact dynamics. Untimed paths assume complete motion endpoints.')


def cell_geometry(mesh, ij, floor_z):
    """Post-run diagnostic for a planner-reported 4 cm map cell."""
    xy = np.array(ij, dtype=float) * .04
    size = .02
    tri = mesh[((mesh[:, :, :2].min(axis=1) <= xy + size + EPS) &
                (mesh[:, :, :2].max(axis=1) >= xy - size - EPS)).all(axis=1)]

    def count(lo, hi):
        centre = np.r_[xy, floor_z + (lo + hi) / 2]
        half = np.array([size, size, (hi - lo) / 2])
        return int(triangle_box(tri - centre, half).sum())

    return dict(cell=ij, centre_xy_m=xy.tolist(), floor_band_triangles=count(-.05, BOTTOM),
                body_band_triangles=count(BOTTOM, TOP), overhead_triangles_to_10m=count(TOP, 10.))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh', type=Path)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('--cell', nargs=2, type=int, action='append', metavar=('I', 'J'),
                        help='also inspect a 4 cm world-grid cell from a veto report, repeatable')
    args = parser.parse_args()
    try:
        raw = args.trajectory.read_bytes()
        path, times = poses(raw)
        data = args.mesh.read_bytes()
        mesh = np.frombuffer(data, dtype='<f8').reshape(-1, 3, 3)
        if not len(mesh) or not np.all(np.isfinite(mesh)):
            raise ValueError('missing or non-finite world triangles')
        report = audit(mesh, path, times)
        if args.cell:
            report['diagnostic_cells'] = [cell_geometry(mesh, ij, path[0, 2]) for ij in args.cell]
        report.update(mesh_sha256=hashlib.sha256(data).hexdigest(),
                      trajectory_sha256=hashlib.sha256(raw).hexdigest())
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0 if report['ok'] else 1
    except (ValueError, KeyError, TypeError, OSError, OverflowError) as exc:
        print(json.dumps(dict(ok=False, error=str(exc))))
        return 2


if __name__ == '__main__':
    sys.exit(main())
