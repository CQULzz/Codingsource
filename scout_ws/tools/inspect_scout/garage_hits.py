"""Read-only audit of the recorded garage refusal cell, without ROS or a GPU.

From scout_ws:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/garage_hits.py
Import audit() to obtain the same JSON-compatible dictionary without writing files.
"""
from collections import defaultdict
from contextlib import closing
import hashlib
import json
from pathlib import Path
import sqlite3
import struct

import numpy as np

WS = Path(__file__).resolve().parents[2]
RUN = WS / 'evidence/garage/nav36_02'
DB = RUN / 'sample/sample_0.db3'
OUTPUT = WS / 'evidence/visual/garage_hits.json'
TICK = 100_000_000
STAMPS = [j*TICK for j in range(1, 21)]
RES = .04
POINT = np.dtype([(key, fmt) for key, fmt in (
    ('x','<f4'), ('y','<f4'), ('z','<f4'), ('beam_id','<u4'), ('offset_ns','<u4'),
    ('origin_x','<f4'), ('origin_y','<f4'), ('origin_z','<f4'), ('range','<f8'))])
FLAGS = ('plane_valid', 'hard', 'ob', 'me', 'v', 'ph', 'fresh', 'expired')
CROP_LAYERS = ('h','plane_valid','residual','slope_x','slope_y','hard','ob','me','v','s2')


def check(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def rows(name):
    return [json.loads(line) for line in (RUN/name).read_text().splitlines()]


class CDR:
    """Minimal little-endian CDR reader for the archived ROS 2 message layouts."""
    def __init__(self, blob, ns):
        check(blob[:4] == b'\x00\x01\x00\x00', 'expected CDR_LE')
        self.data = memoryview(blob)[4:]  # alignment starts after encapsulation
        self.at = 0
        sec, nano = self.number('i'), self.number('I')
        check(sec*10**9 + nano == ns and self.string() == 'map', f'header {ns}')

    def take(self, size):
        start = self.at
        self.at += size
        check(self.at <= len(self.data), 'short CDR message')
        return self.data[start:self.at]

    def number(self, fmt):
        size = struct.calcsize('<'+fmt)
        self.at += -self.at % size
        return struct.unpack('<'+fmt, self.take(size))[0]

    def string(self):
        value = bytes(self.take(self.number('I')))
        check(value.endswith(b'\0'), 'unterminated CDR string')
        return value[:-1].decode('utf-8')


def point_cloud(blob, ns, tr):
    c = CDR(blob, ns)
    height, width = c.number('I'), c.number('I')
    check(height == 1 and width == tr['points'], f'cloud dimensions {ns}')
    fields = [(c.string(), c.number('I'), c.number('B'), c.number('I'))
              for _ in range(c.number('I'))]
    type_codes = {'<u4': 6, '<f4': 7, '<f8': 8}
    expected = [(k, POINT.fields[k][1], type_codes[POINT.fields[k][0].str], 1)
                for k in POINT.names]
    check(fields == expected, f'PointCloud2 field layout {ns}')
    check(c.number('B') == 0 and c.number('I') == POINT.itemsize
          and c.number('I') == POINT.itemsize*width, f'row/point stride {ns}')
    raw = c.take(c.number('I'))
    check(len(raw) == POINT.itemsize*width and c.number('B') == 1
          and c.at == len(c.data), f'cloud payload {ns}')
    check(hashlib.sha256(raw).hexdigest() == tr['cloud_sha256'], f'cloud SHA-256 {ns}')
    pts = np.frombuffer(raw, dtype=POINT)
    check(all(np.isfinite(pts[k]).all() for k in POINT.names)
          and np.all(pts['range'] > 0) and np.all(pts['offset_ns'] < TICK)
          and np.unique(pts['beam_id']).size == width, f'beam records {ns}')
    return pts


def beam_record(pt, frame, ns):
    return {'frame': frame, 'stamp_ns': ns, 'beam_id': int(pt['beam_id']),
            'offset_ns': int(pt['offset_ns']), 'xyz_m': [float(pt[k]) for k in 'xyz'],
            'origin_xyz_m': [float(pt['origin_'+k]) for k in 'xyz'],
            'range_m': float(pt['range'])}


def bag_audit(tr, logged, cell, full):
    exact, counts, nearby, wider, nearest = [], [], [], [], []
    # URI encoding preserves spaces and non-ASCII path components and blocks writes.
    uri = DB.resolve().as_uri() + '?mode=ro&immutable=1'
    with closing(sqlite3.connect(uri, uri=True)) as db:
        topics = {name: (key, kind, fmt) for key, name, kind, fmt in
                  db.execute('SELECT id,name,type,serialization_format FROM topics')}
        for name, kind in [('/scout/points','sensor_msgs/msg/PointCloud2'),
                           ('/scout/odom','nav_msgs/msg/Odometry')]:
            key, recorded_kind, fmt = topics[name]
            check((recorded_kind, fmt) == (kind, 'cdr'), f'topic {name}')
            query = 'SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id'
            seen = []
            for frame, (ns, blob) in enumerate(db.execute(query, (key,)), 1):
                seen.append(ns)
                check(frame <= len(STAMPS) and STAMPS[frame-1] == ns, f'bag stamps {name}')
                r = tr[frame-1]
                if name == '/scout/odom':
                    msg = CDR(blob, ns)
                    check(msg.string() == 'base_footprint', 'odom child frame')
                    pose = [msg.number('d') for _ in range(7)]
                    od = logged['odom'][frame-1]
                    check(np.allclose(pose, r['odom_xyz']+r['odom_xyzw'], atol=1e-12, rtol=0)
                          and np.allclose(pose, od['xyz']+od['xyzw'], atol=1e-12, rtol=0),
                          f'bag vs recorded odometry {ns}')
                    continue
                pts = point_cloud(blob, ns, r)
                all_rays = full['frames'][frame-1]
                check(len(pts) == logged['points'][frame-1]['points'] == all_rays['hits']
                      and all_rays['stamp_ns'] == ns and all_rays['ok']
                      and len(pts)+all_rays['nonreturns'] == all_rays['emitted'], f'point count {ns}')
                # Use the recorded float32 endpoints, promoted before grid assignment.
                xy = np.column_stack((pts['x'],pts['y'])).astype(np.float64)
                ij = np.floor(25*xy + .5).astype(np.int64)
                radius = np.max(np.abs(ij-cell), axis=1)
                counts.append(int(np.count_nonzero(radius == 0)))
                nearby.append(int(np.count_nonzero(radius <= 1)))
                wider.append(int(np.count_nonzero(radius <= 8)))
                exact.extend(beam_record(pt, frame, ns) for pt in pts[radius == 0])
                distance = np.linalg.norm(xy-cell*RES, axis=1)
                q = int(np.argmin(distance))
                nearest.append({**beam_record(pts[q], frame, ns), 'ij': ij[q].tolist(),
                                'xy_distance_m': float(distance[q])})
            check(seen == STAMPS, f'missing bag messages {name}')
    check(exact, 'no start-of-run endpoint in the refusal cell')
    return {'exact_hits': exact, 'exact_cell_hits_by_frame': counts, 'hits_3x3_by_frame': nearby,
            'hits_17x17_by_frame': wider, 'hits_17x17_total': sum(wider),
            'nearest_by_frame': nearest,
            'raw_mean_z_m': float(np.mean([hit['xyz_m'][2] for hit in exact])),
            'payload_hashes_matched': len(counts), 'odom_poses_matched': len(counts),
            'returned_points': sum(r['points'] for r in tr),
            'emitted_per_all_beams_json': sum(r['emitted'] for r in full['frames']),
            'nonreturns_per_all_beams_json': sum(r['nonreturns'] for r in full['frames'])}


def compare_crop(a, ij, cell, ns):
    p = RUN/f'cell_{ns}.npz'
    slices = tuple(slice(k-8, k+9) for k in ij)
    with np.load(p, allow_pickle=False) as crop:
        check(int(crop['stamp_ns']) == ns and np.array_equal(crop['center_ij'], cell),
              f'crop stamp/centre {ns}')
        valid = (a['me'] & a['v'])[slices]
        for k in CROP_LAYERS:
            # The published score is NaN outside me & v. Raw NPZ scores are not masked.
            v = (np.where(valid, a['s'][(2,*slices)], np.nan) if k == 's2'
                 else a[k][slices])
            check(v.shape == (17,17) and np.array_equal(crop[k], v, equal_nan=True),
                  f'before vs online crop {k} at {ns}')
        return {'frame': ns//TICK, 'stamp_ns': ns, 'crop_sha256': digest(p),
                'cells_per_layer': 289, 'layers_matched': list(CROP_LAYERS),
                'valid_s2_cells': int(valid.sum()), 'centre_s2_valid': bool(valid[8,8])}


def maps(variant, tr, logged, cell):
    report, crops = [], []
    for frame, ns in enumerate(STAMPS, 1):
        p = WS/'evidence/perception'/f'nav36_{variant}'/f'frame_{frame:04}.npz'
        with np.load(p, allow_pickle=False) as archive:
            a = {k: archive[k] for k in archive.files}
        ht, r = logged['ht'][frame-1], tr[frame-1]
        check(int(a['ns']) == ns and a['xy'][2] == ht['resolution'] == RES
              and np.allclose(a['xy'][:2], ht['center'][:2], atol=1e-9, rtol=0)
              and np.allclose(a['root_m'], r['odom_xyyaw'], atol=1e-9, rtol=0)
              and np.allclose(a['base'][:3,3], r['odom_xyz'], atol=1e-9, rtol=0),
              f'{variant} registration {ns}')
        check(all(a[k].shape == (241,241) for k in ('h','residual',*FLAGS))
              and a['s'].shape == (8,241,241), f'{variant} grid dimensions {ns}')
        # Both array axes decrease with increasing map x, y. The centre moves each frame.
        centre = np.rint(a['xy'][:2]/RES).astype(np.int64)
        index = 120 + centre - cell
        check(np.allclose(a['xy'][:2], centre*RES, atol=1e-9, rtol=0)
              and ((8 <= index) & (index < 233)).all(), f'grid alignment and bounds {ns}')
        ij = tuple(index)
        valid = a['me'] & a['v']
        if variant == 'before':
            check(all(int(a[k].sum()) == ht[k] for k in ('me','ph','v','ob','hard','fresh'))
                  and int(valid.sum()) == ht['all_eight_valid'], f'HT totals {ns}')
            if frame >= 16:
                crops.append(compare_crop(a, ij, cell, ns))
        result = {'frame': frame, 'stamp_ns': ns, 'index': index.tolist(),
                  'grid_centre_xy_m': a['xy'][:2].tolist(), 'npz_sha256': digest(p),
                  'h': float(a['h'][ij]),
                  'residual': float(a['residual'][ij]) if a['plane_valid'][ij] else None,
                  **{k: bool(a[k][ij]) for k in FLAGS},
                  's2': float(a['s'][(2,*ij)]) if valid[ij] else None}
        report.append(result)
    return report, crops


def audit():
    """Return reproducible observations only. No bag playback or file writes."""
    tr = rows('trajectory.jsonl')
    logged = defaultdict(list)
    for row in rows('navigation.jsonl'):
        logged[row['topic']].append(row.get('result', row))
    check([r['stamp_ns'] for r in tr] == STAMPS, 'trajectory stamps')
    for key in ('points','odom','ht','navigation_status'):
        check([r['stamp_ns'] for r in logged[key]] == STAMPS, f'{key} stamps')
        if key != 'navigation_status':
            check(all(r['frame'] == 'map' for r in logged[key]), f'{key} frame')
    reject = next(r for r in logged['navigation_status'] if not r['ok'])
    check(reject['status'] == 'goal_hard_obstacle' and reject['why'][0] == 'hard_obstacle',
          'first rejection reason')
    cell = np.asarray(reject['why'][1], dtype=np.int64)
    full = json.loads((RUN/'all_beams.json').read_text())
    result = json.loads((RUN/'result.json').read_text())
    db_sha, tr_sha, nav_sha = (digest(p) for p in (DB,RUN/'trajectory.jsonl',RUN/'navigation.jsonl'))
    check(full['ok'] and len(full['frames']) == len(STAMPS) and db_sha == full['db3_sha256']
          and tr_sha == result['trajectory_sha256'] == full['trajectory_sha256']
          and nav_sha == result['navigation_sha256'] and result['first_rejection']['why'] == reject['why']
          and result['first_rejection']['stamp_ns'] == reject['stamp_ns'], 'source binding')
    raw = bag_audit(tr, logged, cell, full)
    before, crops = maps('before', tr, logged, cell)
    after, _ = maps('after', tr, logged, cell)
    check(before[reject['version']-1]['hard'], 'online refusal cell not marked hard')
    return {'db3_sha256': db_sha, 'trajectory_sha256': tr_sha, 'navigation_sha256': nav_sha,
            'db3': str(DB.relative_to(WS)), 'frame_id':'map', 'resolution_m': RES,
            'cell_ij': cell.tolist(), 'map_xy_m': (cell*RES).tolist(), 'stamps_ns': STAMPS,
            'first_rejection': result['first_rejection'], **raw, 'before':before, 'after':after,
            'crop_checks': crops, 'assignment':'floor(25 * float64(wire_xy) + 0.5)',
            'npz_index':'120 + round(grid_centre_xy_m / 0.04) - cell_ij, in [x,y] order',
            'units':'XYZ, h, residual and range in metres. Offsets and timestamps in nanoseconds.',
            'scope':[
                'A hit is a recorded return endpoint assigned to the cell in that frame. This excludes rays crossing over it.',
                'The 3x3 and 17x17 counts include the centre. Neither fresh nor me serves as an in-cell return count.',
                'The archived all_beams.json supplies the emitted and nonreturn counts. No ray tracer is run here.',
                'Only before is compared to the online 17x17 crops, frames 16-20. s2 is valid only on me & v.',
                'After is an offline map sequence aligned by stamp and pose. It does not establish a new vehicle trajectory.']}


if __name__ == '__main__':
    evidence = audit()
    OUTPUT.write_text(json.dumps(evidence, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(OUTPUT, evidence['exact_cell_hits_by_frame'], len(evidence['crop_checks']), 'crops matched')
