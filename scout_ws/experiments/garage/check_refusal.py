#!/usr/bin/env python3
"""Offline Garage refusal audit. Reads the original DAE, recorded CDR and HT crops.

No ROS, GPU, planner, model or mapper is initialized. Run with python3 -B
check_refusal.py ../../evidence/garage/nav36_02 [--output REPORT.json].
"""
import argparse
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import struct

import numpy as np

from audit_pose import GARAGE, GARAGE_HASH, TICK, load_mesh, triangle_box
from qualify import coverage, intersections

CELL = np.array([-1, 97])
XY = CELL * .04
DTYPE = np.dtype([('xyz', '<f4', 3), ('id', '<u4'), ('off', '<u4'),
                  ('o', '<f4', 3), ('range', '<f8')])
FIELDS = ['x', 'y', 'z', 'beam_id', 'offset_ns', 'origin_x', 'origin_y', 'origin_z', 'range']


def require(ok, message):
    if not ok:
        raise ValueError(message)


def geometry(mesh, shift, deck_z):
    """Keep every layer at the cell centre and select the upward face on this deck."""
    world = XY + shift
    heights = intersections(mesh, world[None, :])[0]
    normals = np.cross(mesh[:, 1]-mesh[:, 0], mesh[:, 2]-mesh[:, 0])
    normals /= np.maximum(1.e-100, np.linalg.norm(normals, axis=1, keepdims=True))
    upward = np.flatnonzero(np.isfinite(heights) & (normals[:, 2] > .9))
    require(len(upward) > 0, 'no upward surface under the cell')
    face = upward[np.argmin(abs(heights[upward]-deck_z))]
    z = heights[face]
    require(abs(z-deck_z) < .5, 'could not identify current deck')
    grad = -normals[face, :2]/normals[face, 2]
    # Shear the native DAE into (dx,dy,vertical displacement from the plane).
    # This keeps map cell boundaries vertical for exact SAT and union tests.
    local = mesh - np.r_[world, z]
    local[:, :, 2] -= local[:, :, :2] @ grad
    checks = {}
    for width in (1, 3, 17):
        half = .02 * width
        lo, hi = np.array([-half, -half, .0005]), np.array([half, half, 1.])
        near = ((local[:, :, :2].min(1) <= half) & (local[:, :, :2].max(1) >= -half)).all(1)
        flat = (np.abs(local[:, :, 2]).max(1) < .0005) & (normals @ normals[face] > .99999)
        covered, gap = coverage(local[near & flat], lo, hi)
        collisions = triangle_box(local[near] - .5*(lo+hi), .5*(hi-lo))
        checks[f'{width}x{width}'] = dict(support_closed_set=covered, uncovered_m2=gap,
                                         obstacle_faces=int(collisions.sum()))
    require(all(c['support_closed_set'] and c['uncovered_m2'] == 0. and c['obstacle_faces'] == 0
                for c in checks.values()), 'patch is not a clear, continuously supported plane')
    result = dict(world_xy_m=world.tolist(), centre_z_m=z, upward_z_m=sorted(heights[upward]),
                  face_id=int(face), dz_dxy=grad.tolist(), vertical_clearance_band_m=[.0005, 1.],
                  support_tolerance_m=.0005, checks=checks,
                  max_within_cell_height_offset_m=float(.02 * np.abs(grad).sum()))
    return result, z, grad


def wire(blob, stamp, row, odom):
    """Decode only the exact little-endian CDR layout used by the Garage recorder."""
    view = memoryview(blob)
    require(view[:4] == b'\x00\x01\x00\x00', 'unexpected CDR encoding')
    pos = 4

    def read(fmt):
        nonlocal pos
        size = struct.calcsize('<' + fmt)
        pos = 4 + ((pos-4 + size-1)//size)*size
        value, = struct.unpack_from('<'+fmt, view, pos)
        pos += size
        return value

    def string():
        nonlocal pos
        n = read('I')
        value = bytes(view[pos:pos+n])
        pos += n
        require(value.endswith(b'\0'), 'bad CDR string')
        return value[:-1].decode('ascii')

    require(read('i')*10**9 + read('I') == stamp and string() == 'map', 'unexpected stamp or frame')
    if odom:
        require(string() == 'base_footprint', 'unstamped child frame')
        require([read('d') for _ in range(7)] == row['odom_xyz'] + row['odom_xyzw'],
                'bag odometry differs from the recorded pose')
        return None
    require((read('I'), read('I'), read('I')) == (1, row['points'], len(FIELDS)), 'bad dimensions')
    for i, name in enumerate(FIELDS):
        require((string(), read('I'), read('B'), read('I')) ==
                (name, i*4, 8 if i == 8 else 6 if i in (3, 4) else 7, 1), 'bad point field')
    size = row['points'] * DTYPE.itemsize
    require((read('B'), read('I'), read('I'), read('I')) == (0, 40, size, size), 'bad step or size')
    require(len(view) == pos+size+1 and view[-1] == 1, 'truncated or non-dense cloud')
    data = view[pos:pos+size]
    require(sha256(data).hexdigest() == row['cloud_sha256'], 'raw cloud differs from trajectory')
    return np.frombuffer(data, DTYPE)


def clouds(root, rows):
    db = root / 'sample/sample_0.db3'
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as conn:
        require(conn.execute('PRAGMA quick_check').fetchall() == [('ok',)], 'SQLite integrity')
        query = ('SELECT t.name, m.timestamp, m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
                 'ORDER BY m.timestamp,m.id')
        count = 0
        for k, (name, stamp, data) in enumerate(conn.execute(query)):
            require(k//2 < len(rows) and stamp == rows[k//2]['stamp_ns'] == (k//2+1)*TICK and
                    name == ('/scout/odom', '/scout/points')[k%2], 'missing or misordered frame pair')
            hits = wire(data, stamp, rows[k//2], k%2 == 0)
            count += 1
            if hits is not None:
                yield k//2 + 1, hits
        require(count == 2*len(rows), 'incomplete sample')


def crossing(hits, z, grad):
    """Count recorded origin-to-return segments over the cell, distinct from hits."""
    origin = hits['o'].astype(float)
    v = hits['xyz'].astype(float) - origin
    lo, hi = np.zeros(len(hits)), np.ones(len(hits))
    for k in (0, 1):
        dx = XY[k] - origin[:, k]
        moving = v[:, k] != 0
        lo[~moving & (np.abs(dx) > .02)] = 2.
        den = np.where(moving, v[:, k], 1.)
        t0, t1 = (dx-.02)/den, (dx+.02)/den
        lo = np.maximum(lo, np.where(moving, np.minimum(t0, t1), 0.))
        hi = np.minimum(hi, np.where(moving, np.maximum(t0, t1), 1.))
    valid = lo < hi
    p, dv = origin[valid], v[valid]
    begin, end = p + dv*lo[valid, None], p + dv*hi[valid, None]
    height = np.vstack((begin, end))
    relative = height[:, 2]-z-(height[:, :2]-XY) @ grad
    return dict(beam_segments_over_cell=int(valid.sum()),
                minimum_height_above_plane_m=float(relative.min()) if len(relative) else None)


def detail(hit):
    return dict(beam_id=int(hit['id']), offset_ns=int(hit['off']), xyz_m=hit['xyz'].tolist(),
                origin_z_m=float(hit['o'][2]), range_m=float(hit['range']))


def inspect(root):
    raw = (root/'trajectory.jsonl').read_bytes()
    rows = [json.loads(line) for line in raw.splitlines()]
    require(len(rows) == 20, 'expected a 20-frame recapture')
    shifts = np.array([[r['x']-r['map_x'], r['y']-r['map_y']] for r in rows])
    require(np.ptp(shifts, axis=0).max() < 1.e-8, 'inconsistent world translation')
    geom, z, grad = geometry(load_mesh(GARAGE), shifts[0], rows[0]['z'])
    same_cell, near, patch, all_hits, neighbours = [], [], [], [], {}
    max_error = 0.
    for frame, hits in clouds(root, rows):
        xyz = hits['xyz'].astype(float)
        ij = np.floor(xyz[:, :2]*25. + .5).astype(int)
        offset = np.max(np.abs(ij-CELL), axis=1)
        same_cell.append(int((offset == 0).sum()))
        near.append(int((offset <= 1).sum()))
        patch.append(int((offset <= 8).sum()))
        cut = xyz[offset <= 8]
        error = cut[:, 2] - z - (cut[:, :2]-XY) @ grad
        max_error = max(max_error, float(abs(error).max(initial=0.)))
        for h in hits[offset == 0]:
            p = detail(h)
            p.update(frame=frame, z_minus_cell_centre_m=p['xyz_m'][2]-z,
                     z_minus_floor_at_hit_m=p['xyz_m'][2]-z-(np.asarray(p['xyz_m'][:2])-XY) @ grad)
            all_hits.append(p)
        if frame in (2, 17, 18):
            i = np.linalg.norm(xyz[:, :2]-XY, axis=1).argmin()
            neighbours[str(frame)] = dict(nearest=detail(hits[i]), ij=ij[i].tolist(),
                                           xy_distance_m=float(np.linalg.norm(xyz[i, :2]-XY)),
                                           **crossing(hits, z, grad))
    require(same_cell == [2]+[0]*19 and max_error < .0005, 'changed raw return pattern')
    crops = []
    for frame in range(16, 21):
        path = root/f'cell_{frame*TICK}.npz'
        with np.load(path, allow_pickle=False) as a:
            require(int(a['stamp_ns']) == frame*TICK and np.array_equal(a['center_ij'], CELL)
                    and a['h'].shape == (17, 17), 'misaligned cell crop')
            selected = {}
            for k in ('h', 'residual', 'plane_valid', 'hard', 'ob', 'me', 's2'):
                v = float(a[k][8, 8])
                selected[k] = v if np.isfinite(v) else None
            scale = np.linalg.norm([1., a['slope_x'][8, 8], a['slope_y'][8, 8]])
            implied = selected['h'] - selected['residual'] * scale
            crops.append(dict(frame=frame, crop_sha256=sha256(path.read_bytes()).hexdigest(),
                              **selected, h_minus_native_centre_m=selected['h']-z,
                              implied_fit_z_at_centre_m=implied,
                              negative_residual_margin_to_20mm_m=selected['residual']+.02))
    first_z = np.array([p['xyz_m'][2] for p in all_hits])
    first_o = np.array([p['origin_z_m'] for p in all_hits])
    # Scalar forensic identity only. No CPU map, filtering, inference or ROS output.
    # Default initial variance 10 and noise factor .05 in scout_perception/mapper.json.
    # fusion121.reduce_points weights each measurement against a shared prior.
    seed = float(np.mean(first_z * 10. / (10. + .05*(first_z-first_o)**2)))
    recorded = crops[2]['h']
    identity = dict(raw_mean_z_m=float(first_z.mean()), raw_mean_minus_centre_m=float(first_z.mean()-z),
                    recorded_h_minus_raw_mean_m=float(recorded-first_z.mean()),
                    expression='mean(z * 10 / (10 + 0.05 * (z - origin_z)^2))',
                    zero_world_height_prior_prediction_m=seed, prediction_minus_h18_m=seed-recorded,
                    scope='Single-cell arithmetic consistency check. Prior state and fusion acceptance '
                          'flags were not recorded. This does not identify the causal kernel by itself.')
    require(crops[1]['hard'] == 0 and crops[2]['hard'] == 1 and crops[1]['h'] == recorded and
            crops[1]['residual'] >= -.02 > crops[2]['residual'], 'unexpected recorded refusal')
    return dict(mesh_sha256=GARAGE_HASH, trajectory_sha256=sha256(raw).hexdigest(),
                db3_sha256=sha256((root/'sample/sample_0.db3').read_bytes()).hexdigest(),
                cell_ij=CELL.tolist(), map_xy_m=XY.tolist(), assignment='floor(25 * float64(wire_xy) + 0.5)',
                native_geometry=geom, recorded=dict(verified_frame_pairs=len(rows),
                exact_cell_hits_by_frame=same_cell, hits_3x3_by_frame=near,
                hits_17x17_total=sum(patch), max_abs_z_error_at_raw_xy_17x17_m=max_error,
                exact_hits=all_hits, nearest_and_crossings=neighbours), published_crops=crops,
                first_observation_arithmetic=identity,
                conclusion='Two ground hits in frame 1 only. No new in-cell hit at frame 18. The '
                'published height stayed fixed from frame 17 to 18 as the local-plane residual '
                'crossed -20 mm. No corresponding obstacle or drop in the native mesh.',
                scope='Post-run geometry and measurement evidence only. Historical support differs '
                'from a fresh beam impact. Crossing rays are limited to recorded returns. '
                'No perception replay, path safety assertion or planning input.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = json.dumps(inspect(args.directory), indent=2, allow_nan=False) + '\n'
    if args.output:
        args.output.write_text(report)
    print(report, end='')
