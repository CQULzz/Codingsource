#!/usr/bin/env python3
"""Offline only. Check consecutive world-frame Scout tread poses against native Garage.

Usage: python3 -B audit_pose.py trajectory.jsonl [--mesh /path/to/garage.dae]
Fields per line: stamp_ns, x, y, z, roll, pitch, yaw (metres, radians, Rz Ry Rx).
Exit 0 for a clear interpolated sweep, 1 for flags, 2 for invalid data.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import runpy
import sys
import xml.etree.ElementTree as ET

import numpy as np

# Import the established Scout dimensions, SAT and width-probe tests, but
# neither the simulator's mesh reader nor its terrain/contact implementation.
_sweep = runpy.run_path(str(Path(__file__).resolve().parents[2] /
                            'src/scout_sim/scripts/check_sweep.py'))
HALF, TOP, BOTTOM = (_sweep[k] for k in ('HALF', 'TOP', 'BOTTOM'))
WHEELS, TOL = _sweep['WHEELS'], _sweep['GROUND_TOL']
triangle_box, ground = _sweep['triangle_box'], _sweep['ground']
RADIUS = float(np.linalg.norm(np.r_[HALF, TOP]))
STEP = _sweep['STEP']
ARCHIVE_ROOT = Path(os.getenv('SCOUT_ARCHIVE') or os.getenv('SCOUT_ASSETS') or
                    os.getenv('SCOUT_DATA_ROOT') or '/mnt/data/lzz/Scout_project/home/lzz').expanduser().resolve()
GARAGE = ARCHIVE_ROOT / 'TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh/garage/meshes/garage.dae'
GARAGE_HASH = '06c6686758fbf31cffdf952ae34b4757ba0230bdca1cfbbfa252a9f3b6ab2b4e'
TICK = 100_000_000


def load_mesh(path):
    """Read the known metre, Z-up, identity-instance DAE independently of Gazebo."""
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != GARAGE_HASH:
        raise ValueError('expected the original CMU Garage DAE, see garage_geometry.json')
    root = ET.fromstring(raw)
    if (root.findtext('.//{*}up_axis') != 'Z_UP' or
            float(root.find('.//{*}unit').get('meter')) != 1.):
        raise ValueError('unexpected units or up axis')
    node, = [n for n in root.findall('.//{*}visual_scene/{*}node')
             if n.find('{*}instance_geometry') is not None]
    if not np.array_equal(np.fromstring(node.findtext('{*}matrix'), sep=' '), np.eye(4).ravel()):
        raise ValueError('unexpected Garage instance transform')
    mesh, = root.findall('.//{*}geometry/{*}mesh')
    source = mesh.find('{*}vertices/{*}input[@semantic="POSITION"]').get('source')
    coords = mesh.find(f'{{*}}source[@id="{source[1:]}"]/{{*}}float_array')
    vertices = np.fromstring(coords.text, sep=' ').reshape(-1, 3)
    batches = []
    for batch in mesh.findall('{*}triangles'):
        inputs = batch.findall('{*}input')
        stride = max(int(i.get('offset')) for i in inputs) + 1
        col = next(int(i.get('offset')) for i in inputs if i.get('semantic') == 'VERTEX')
        idx = np.fromstring(batch.findtext('{*}p'), sep=' ', dtype=int).reshape(-1, stride)
        batches.append(vertices[idx[:, col].reshape(int(batch.get('count')), 3)])
    result = np.concatenate(batches)
    if result.shape != (84313, 3, 3) or not np.isfinite(result).all():
        raise ValueError('incomplete Garage mesh')
    return result


def read_poses(raw):
    poses, stamps = [], []
    for line in raw.splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        t = row['stamp_ns']
        if (type(t) is not int or t < 0 or t % TICK or
                (stamps and t != stamps[-1] + TICK)):
            raise ValueError('need consecutive 100 ms timestamps on the simulation clock')
        pose = [row[k] for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
        if not all(type(v) in (int, float) and math.isfinite(v) for v in pose):
            raise ValueError('need six finite numeric pose components per tick')
        if max(abs(pose[3]), abs(pose[4])) >= math.pi / 2:
            raise ValueError('inverted or singular tread pose')
        poses.append(pose)
        stamps.append(t)
    if len(poses) < 2:
        raise ValueError('need at least two measured ticks')
    return np.array(poses, dtype=float), stamps


def rotation(pose):
    sr, sp, sy = map(math.sin, pose[3:])
    cr, cp, cy = map(math.cos, pose[3:])
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp,   cp*sr,            cp*cr]])


def sweep(tri, first, last):
    """Enclose every pose of the linear xyz and unwrapped RPY interpolant."""
    centre = .5 * (first + last)
    rot = rotation(centre)
    # The sum of absolute Euler increments bounds SO(3) path length. A corner
    # is within R * angle/2 of its midpoint orientation over this interval.
    pad = RADIUS * .5 * np.abs(last[3:] - first[3:]).sum()
    half = np.r_[HALF, .5 * (TOP - BOTTOM)] + pad + .5 * np.abs((last[:3] - first[:3]) @ rot)
    local = (tri - centre[:3]) @ rot
    local[:, :, 2] -= .5 * (TOP + BOTTOM)
    flags = triangle_box(local, half)
    if pad > .0005 and flags.any():
        subset = tri[flags]
        flags[flags] = sweep(subset, first, centre) | sweep(subset, centre, last)
    return flags


def support(tri, pose):
    """Project along the actual tread normal, accepting upward faces only."""
    local = (tri - pose[:3]) @ rotation(pose)
    normals = np.cross(local[:, 1] - local[:, 0], local[:, 2] - local[:, 0])
    return ground(local[normals[:, 2] > 0.], np.zeros(4))[1]


def audit(mesh, path, stamps):
    lo, hi = mesh.min(axis=1), mesh.max(axis=1)
    anchor = None
    intervals = collisions = probes = missing = uneven = 0
    least = greatest = None
    length = turn = 0.
    examples = {}
    for i, (start, end) in enumerate(zip(path, path[1:])):
        delta = end - start
        delta[5] = math.remainder(delta[5], math.tau)
        distance = float(np.linalg.norm(delta[:3]))
        yaw = abs(delta[5])
        if np.linalg.norm(delta[:2]) > .100001 or yaw > math.pi/20 + 1.e-6:
            raise ValueError(f'segment {i} exceeds Scout horizontal or yaw limits')
        if abs(delta[2]) > .100001:
            raise ValueError(f'segment {i} has a discontinuous vertical displacement')
        length += distance
        turn += yaw
        n = max(1, math.ceil((distance + RADIUS * np.abs(delta[3:]).sum()) / STEP))
        for k in range(n):
            p, q = start + delta * (k/n), start + delta * ((k+1)/n)
            if anchor is None or np.max(np.abs(p[:3] - anchor)) > .5:
                anchor = p[:3].copy()
                # Radius from the tread origin, cache drift, one step, and
                # clearance for the support ray and angular padding.
                extent = RADIUS + .5 + 2*STEP + .20
                ids = np.flatnonzero(((hi >= anchor - extent) & (lo <= anchor + extent)).all(axis=1))
                tri = mesh[ids]
            hit = np.flatnonzero(sweep(tri, p, q))
            intervals += 1
            if hit.size:
                collisions += 1
                examples.setdefault('envelope', dict(segment=i, fraction=[k/n, (k+1)/n],
                                                      triangle=int(ids[hit[0]])))
            for sample in ([p, q] if intervals == 1 else [q]):
                dz = support(tri, sample)
                probes += len(dz)
                valid = np.isfinite(dz)
                bad = valid & (np.abs(dz) > TOL)
                missing += int((~valid).sum())
                uneven += int(bad.sum())
                if valid.any():
                    a, b = float(np.nanmin(dz)), float(np.nanmax(dz))
                    least = a if least is None else min(a, least)
                    greatest = b if greatest is None else max(b, greatest)
                if not valid.all() or bad.any():
                    j = int(np.flatnonzero(~valid | bad)[0])
                    examples.setdefault('ground', dict(segment=i, probe_body_xy=WHEELS[j].tolist(),
                                                        dz_m=float(dz[j]) if valid[j] else None))
    return dict(ok=not (collisions or missing or uneven), triangles=len(mesh), poses=len(path),
                checked_stamp_range_ns=[stamps[0], stamps[-1]], distance_m=length,
                delta_z_m=float(path[-1, 2] - path[0, 2]), absolute_turn_rad=turn,
                envelope=dict(length_m=2*HALF[0], width_m=2*HALF[1], z_m=[BOTTOM, TOP],
                              intervals=intervals, flagged_intervals=collisions),
                ground=dict(probes=probes, missing=missing, height_flags=uneven, tolerance_m=TOL,
                            min_dz_m=least, max_dz_m=greatest, max_probe_step_m=STEP),
                first_flags=examples,
                scope='Native DAE. Conservative swept prism over linear xyz and unwrapped RPY '
                      'between measured ticks. Sampled tyre support along body z. '
                      'Does not verify unseen sub-tick motion or contact dynamics.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('--mesh', type=Path, default=GARAGE)
    args = parser.parse_args()
    try:
        raw = args.trajectory.read_bytes()
        poses, stamps = read_poses(raw)
        report = audit(load_mesh(args.mesh), poses, stamps)
        report.update(mesh_sha256=GARAGE_HASH, trajectory_sha256=hashlib.sha256(raw).hexdigest())
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0 if report['ok'] else 1
    except (TypeError, ValueError, OSError, KeyError, OverflowError, ET.ParseError) as exc:
        print(json.dumps(dict(ok=False, error=str(exc))))
        return 2


if __name__ == '__main__':
    sys.exit(main())
