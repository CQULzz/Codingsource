"""Garage: offline CDR return audit on the *original* DAE and 1 ms pose readbacks.

Uses neither a ROS process nor a translated copy of the runtime mesh. The archived
CPU BVH shares triangle-intersection conventions with the GPU implementation.
Caller must bind each 101-row window to the verified simulator clock and the
matching order. No cross-frame alignment can be inferred from unlabelled arrays.
"""
from hashlib import sha256
from pathlib import Path
import math
import runpy
import struct
import sys

import numpy as np

GARAGE_MODULES = Path(__file__).resolve().parents[1]
if str(GARAGE_MODULES) not in sys.path:
    sys.path.insert(0, str(GARAGE_MODULES))
from audit_beams import SPATIAL, TABLE_HASH, calibration
from audit_pose import GARAGE, GARAGE_HASH, TICK, load_mesh

CPU_SHA256 = {
    '__init__.py': '6e230f34e485a736d2f80035affc00ba23dc3dd492c310036a4fe41da3fa9fdb',
    'raycast.cpp': 'ffde910cb4a031da93ae1e71a514eb881a41a0183634926adef23f27d084a33a',
}
HIT = np.dtype([('xyz', '<f4', 3), ('id', '<u4'), ('off', '<u4'),
                ('o', '<f4', 3), ('range', '<f8')])
FIELDS = ('x', 'y', 'z', 'beam_id', 'offset_ns', 'origin_x', 'origin_y', 'origin_z', 'range')
COUNT = 48845
MS = 1_000_000
# Full-beam criteria from audit_sample.py, plus wire checks from audit_beams.py.
LIMITS = {'range_m': 1e-6, 'origin_m': 2e-6, 'endpoint_m': 2e-6,
          'wire_length_m': 1e-5, 'direction_rad': 3e-5}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def packet(raw, stamp_ns):
    """Parse only the fixed ROS 2 little-endian PointCloud2 emitted by Garage."""
    require(isinstance(raw, (bytes, bytearray, memoryview)), 'missing_cloud_cdr')
    require(len(raw) >= 269 and raw[:2] == b'\0\1', 'truncated_or_unsupported_cdr')
    require(isinstance(stamp_ns, (int, np.integer)) and stamp_ns > 0 and stamp_ns % TICK == 0,
            'invalid_frame_clock')
    sec, nsec, nc = struct.unpack_from('<iII', raw, 4)
    require((sec, nsec) == divmod(int(stamp_ns), 10**9), 'cloud_clock_mismatch')
    require(nc == 4 and raw[16:20] == b'map\0', 'wrong_cloud_frame')
    height, width, count = struct.unpack_from('<III', raw, 20)
    require(height == 1 and 0 < width <= COUNT and count == 9, 'wrong_cloud_dimensions')
    off = 32
    for j, field in enumerate(FIELDS):
        length, = struct.unpack_from('<I', raw, off)
        name = field.encode() + b'\0'
        require(length == len(name) and raw[off+4:off+4+length] == name, 'wrong_field_' + field)
        off += 4 + ((length+3) & -4)
        i, dtype, n = struct.unpack_from('<IB3xI', raw, off)
        require((i, dtype, n) == (j*4, 8 if j == 8 else 6 if j in (3, 4) else 7, 1),
                'wrong_layout_' + field)
        off += 12
    require(off == 252 and raw[off] == 0, 'big_endian_cloud')
    step, row, length = struct.unpack_from('<III', raw, off+4)
    require((step, row, length) == (40, width*40, width*40), 'wrong_length')
    end = 268 + length
    # ROS serialization may expose the declared CDR alignment octets or strip them.
    padding = int.from_bytes(raw[2:4], 'big')
    require(padding in (0, 3) and len(raw) in {end+1, end+1+padding} and raw[end] == 1,
            'wrong_dense_bit_or_trailing_bytes')
    payload = memoryview(raw)[268:end]
    hits = np.frombuffer(payload, HIT)
    require(np.isfinite(hits['xyz']).all() and np.isfinite(hits['o']).all() and
            np.isfinite(hits['range']).all(), 'nonfinite_hit')
    require(((hits['range'] >= .2) & (hits['range'] <= 15.)).all(), 'range_outside_sensor')
    require((hits['id'][1:] > hits['id'][:-1]).all(), 'duplicate_or_unordered_id')
    return hits, sha256(payload).hexdigest()


def firing_poses(poses, offsets):
    """Exactly 100 adjacent intervals, linear XYZ/R/P and shortest yaw as in contact.hpp."""
    poses = np.asarray(poses, dtype=np.float64)
    require(poses.shape == (101, 6) and np.isfinite(poses).all(), 'missing_or_invalid_1ms_poses')
    require(np.max(abs(poses[:, 3:5])) < math.pi/2, 'noncanonical_tilt')
    # Determine each emitting interval independently from the original calibration.
    i, sub = np.divmod(offsets, MS)
    require((i < 100).all() and (i >= 0).all(), 'invalid_firing_time')
    delta = np.diff(poses, axis=0)
    delta[:, 5] = [math.remainder(a, math.tau) for a in delta[:, 5]]
    require(np.max(np.linalg.norm(delta[:, :2], axis=1)) <= .00100001 and
            np.max(abs(delta[:, 2])) < .003 and
            np.max(abs(delta[:, 3:5])) < .01 and np.max(abs(delta[:, 5])) <= .001571,
            'discontinuous_or_wrong_1ms_window')
    return poses[i] + delta[i] * (sub[:, None] * 1e-6)


def rotate(v, poses):
    """Apply Rx, then Ry, then Rz to a different sensor vector at each firing."""
    cr, cp, cy = np.cos(poses[:, 3:]).T
    sr, sp, sy = np.sin(poses[:, 3:]).T
    x, y, z = v.T
    y, z = cr*y-sr*z, sr*y+cr*z
    x, z = cp*x+sp*z, cp*z-sp*x
    return np.column_stack((cy*x-sy*y, sy*x+cy*y, z))


class RayAudit:
    def __init__(self, shift_xy):
        xy = np.asarray(shift_xy, dtype=float)
        require(xy.shape == (2,) and np.isfinite(xy).all(), 'invalid_world_translation')
        self.shift = np.r_[xy, 0.]
        self.table, self.lookup = calibration()
        t = self.table
        require(len(t) == COUNT and np.all(t['id'][1:] > t['id'][:-1]) and
                np.all(t['off'][1:] > t['off'][:-1]) and t['off'][-1] < TICK and
                np.isfinite(t['o']).all() and np.isfinite(t['d']).all() and
                np.min(np.linalg.norm(t['d'], axis=1)) > 0., 'invalid_calibration')
        for path, expected in CPU_SHA256.items():
            require(sha256((SPATIAL/path).read_bytes()).hexdigest() == expected, 'changed_cpu_bvh')
        self.mesh = runpy.run_path(str(SPATIAL/'__init__.py'))['Mesh'](load_mesh(GARAGE))

    def close(self):
        self.mesh.close()

    def frame(self, stamp_ns, poses, cloud_bytes):
        """Report a malformed or incomplete frame as failed. Never fill missing substeps."""
        report = dict(ok=False, stamp_ns=int(stamp_ns) if isinstance(stamp_ns, (int, np.integer)) else None,
                      pose_source='101_world_readbacks_1ms_required', emitted=COUNT, hits=None,
                      nonreturns=None, matched_hits=None, checked_emissions=0,
                      cdr_sha256=None, cloud_sha256=None, flag_counts={}, first_flags=[])
        try:
            if isinstance(cloud_bytes, (bytes, bytearray, memoryview)):
                report['cdr_sha256'] = sha256(cloud_bytes).hexdigest()
            hits, digest = packet(cloud_bytes, stamp_ns)
            report.update(hits=len(hits), cloud_sha256=digest)
            firing = firing_poses(poses, self.table['off'])
            report.update(self._verify(firing, hits))
        except (ValueError, TypeError, OverflowError, struct.error, RuntimeError) as exc:
            report.update(error=str(exc), flag_counts={str(exc): 1}, first_flags=[{'error': str(exc)}])
        return report

    def _verify(self, firing, hits):
        """Shared arithmetic only. Tests feed the two-endpoint legacy model here explicitly."""
        t = self.table
        origins = firing[:, :3] + rotate(t['o'], firing)
        unit = rotate(t['d'], firing)
        unit /= np.linalg.norm(unit, axis=1)[:, None]
        dist, faces = self.mesh.cast(origins, unit, 0., 15.)
        require(np.all((np.isfinite(dist) & (dist >= 0.) & (dist <= 15.) & (faces >= 0)) |
                       (np.isposinf(dist) & (faces == -1))), 'invalid_bvh_return')
        valid = np.isfinite(dist) & (dist >= .2)
        # Masked IDs and order are checked separately. No packet field steers a CPU ray.
        ids = hits['id']
        require(int(ids[-1]) < len(self.lookup), 'beam_id_out_of_bounds')
        idx = self.lookup[ids]
        require((idx >= 0).all(), 'masked_beam_returned')
        present = np.zeros(COUNT, bool)
        present[idx] = True
        both = valid & present
        good = valid[idx]
        hit = hits[good]
        raw_xyz = hit['xyz'].astype(float)
        raw_o = hit['o'].astype(float)
        expected_o = origins[both] - self.shift
        expected_xyz = expected_o + unit[both] * dist[both, None]
        wire = raw_xyz - raw_o
        length = np.linalg.norm(wire, axis=1)
        angles = np.arctan2(np.linalg.norm(np.cross(wire, unit[both]), axis=1),
                            np.sum(wire*unit[both], axis=1))
        errors = {'origin_m': np.linalg.norm(raw_o-expected_o, axis=1),
                  'endpoint_m': np.linalg.norm(raw_xyz-expected_xyz, axis=1),
                  'range_m': abs(dist[both]-hit['range']),
                  'wire_length_m': abs(length-hit['range']), 'direction_rad': angles}
        masks = {'missing_return': valid & ~present, 'unexpected_return': ~valid & present,
                 'wrong_offset_ns': np.zeros(COUNT, bool)}
        masks['wrong_offset_ns'][idx] = t['off'][idx] != hits['off']
        for key, err in errors.items():
            masks[key] = np.zeros(COUNT, bool)
            masks[key][both] = (~np.isfinite(err)) | (err > LIMITS[key])
        flags = {key: int(mask.sum()) for key, mask in masks.items() if np.any(mask)}
        bad = np.flatnonzero(np.logical_or.reduce(list(masks.values())))
        examples = []
        for j in bad[:8]:
            k = int(np.searchsorted(idx, j)) if present[j] else None
            examples.append(dict(beam_id=int(t['id'][j]), offset_ns=int(t['off'][j]),
                                 received_offset_ns=int(hits['off'][k]) if k is not None else None,
                                 received_range_m=float(hits['range'][k]) if k is not None else None,
                                 expected_face=int(faces[j]) if faces[j] >= 0 else None,
                                 expected_range_m=float(dist[j]) if np.isfinite(dist[j]) else None,
                                 reasons=[key for key, mask in masks.items() if mask[j]]))
        stats = {'max_'+key.replace('_m','_error_m').replace('_rad','_error_rad'):
                 float(err.max()) if len(err) else None for key, err in errors.items()}
        return dict(ok=not flags, emitted=COUNT, hits=len(hits), nonreturns=int((~valid).sum()),
                    matched_hits=int(both.sum()), checked_emissions=COUNT,
                    expected_hits=int(valid.sum()), no_intersection=int(np.isposinf(dist).sum()),
                    near_occluded=int((dist < .2).sum()), flagged_beams=len(bad),
                    flag_counts=flags, first_flags=examples, limits=LIMITS,
                    mesh_sha256=GARAGE_HASH, table_sha256=TABLE_HASH, **stats)
