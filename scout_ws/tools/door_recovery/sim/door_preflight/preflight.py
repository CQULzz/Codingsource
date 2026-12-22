#!/usr/bin/env python3
"""Offline Indoor geometry only. No ROS, planner imports, or route output."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import hypot, pi
from pathlib import Path

import numpy as np


DEFAULT = Path('/tmp/scout77dev/trials/indoor_explorelongrvizcmu01/feedback/gazebo_mesh.f64')
EXPECTED = '0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
FLOOR = -.005843221999999981
EPS = 1.e-9


def clip(poly, axis, level, sign):
    """Clip polygon against a closed half-space, preserving oblique faces."""
    out = []
    for i, end in enumerate(poly):
        start = poly[i-1]
        a = (start[axis] - level) * sign
        b = (end[axis] - level) * sign
        if (a >= 0) != (b >= 0):
            out.append(start + (end - start) * (a / (a-b)))
        if b >= 0:
            out.append(end)
    return out


def clipped(tri, lo, hi):
    poly = tri
    for k, (a, b) in enumerate(zip(lo, hi)):
        poly = clip(clip(poly, k, a, 1), k, b, -1)
    return np.array(poly)


def area(poly):
    if len(poly) < 3:
        return 0.
    xy = poly[:, :2] - poly[0, :2]
    return abs(float((xy[:-1, 0]*xy[1:, 1] - xy[:-1, 1]*xy[1:, 0]).sum())) / 2


def disjoint_interiors(a, b):
    """Convex polygons in one horizontal plane may share boundary edges."""
    for poly in (a, b):
        edge = np.roll(poly, -1, axis=0) - poly
        for dx, dy, _ in edge:
            scale = hypot(dx, dy)
            if scale <= EPS:
                continue
            normal = np.array([-dy, dx]) / scale
            p, q = a[:, :2] @ normal, b[:, :2] @ normal
            if max(p) <= min(q)+EPS or max(q) <= min(p)+EPS:
                return True
    return False


def analyse(mesh):
    lower, upper = mesh.min(1), mesh.max(1)
    delta = upper - lower

    def occupancy(lo, hi):
        ids = np.flatnonzero(((upper >= lo) & (lower <= hi)).all(1))
        return [int(i) for i in ids if len(clipped(mesh[i], lo, hi))]

    def face_range(ids, fixed, span):
        faces = mesh[ids]
        x = faces[:, :, fixed]
        if np.ptp(x) > EPS:
            raise ValueError(f'non-coplanar face ids {ids}')
        return float(x[0, 0]), float(faces[:, :, span].min()), float(faces[:, :, span].max())

    # Triangle indices refer to the checked snapshot, zero-based. Each
    # opposing vertical face spans the full height of the checked envelope.
    wall = [211303, 211304, 211305]
    block = [10426, 10427]
    back = [211306, 211307]
    left, wall_begin, wall_end = face_range(wall, 0, 1)
    right, entrance, exit_y = face_range(block, 0, 1)
    stop_wall, rear_x0, rear_x1 = face_range(back, 1, 0)
    assert wall_begin < entrance < exit_y < wall_end and rear_x0 <= left < right <= rear_x1
    for ids in (wall, block, back):
        assert mesh[ids, :, 2].min() < FLOOR + .005 and mesh[ids, :, 2].max() >= FLOOR + 1.
    # Clip the *entire* open band, apart from a 1 micrometre inset at
    # touching walls. A furniture leg, sill or slanted surface is a veto.
    inset = 1.e-6
    z0, z1 = FLOOR + .005, FLOOR + 1.
    band = occupancy([left+inset, entrance, z0], [right-inset, exit_y, z1])
    assert not band, band
    goal = [1.16, 16.36, pi/2]
    gx, gy, _ = goal
    footprints = {}
    for label, length, width in [('body', .93, .70), ('planning', .97, .74)]:
        x0, x1 = gx-width/2, gx+width/2
        y0, y1 = gy-length/2, gy+length/2
        margins = dict(left=x0-left, right=right-x1, beyond_exit=y0-exit_y, ahead=stop_wall-y1)
        assert min(margins.values()) > 0
        # Verify the gate and stopping space as a single 3D volume. This is
        # a local clearance check only. No approach route is constructed.
        lo = [x0, entrance-length, z0]
        hi = [x1, y1, z1]
        blockers = occupancy(lo, hi)
        assert not blockers, blockers
        ground = np.flatnonzero((np.max(np.abs(mesh[:, :, 2]-FLOOR), axis=1) < EPS)
                                & ((upper[:, :2] >= lo[:2]) & (lower[:, :2] <= hi[:2])).all(1))
        polygons = {str(i): clipped(mesh[i], lo[:2], hi[:2]) for i in ground}
        pieces = {i: area(poly) for i, poly in polygons.items() if area(poly) > EPS}
        assert all(disjoint_interiors(polygons[i], polygons[j]) for i in pieces for j in pieces if i < j)
        expected_area = width*(hi[1]-lo[1])
        assert abs(sum(pieces.values()) - expected_area) < 1.e-7
        footprints[label] = dict(length_m=length, width_m=width, margins_m=margins,
                                 centred_lateral_margin_m=(right-left-width)/2,
                                 occupied_triangles=blockers, checked_ground_area_m2=expected_area,
                                 floor_triangle_overlap_m2=pieces)

    # Check why nearby upper-wall apertures are unsuitable as doors.
    # Filter by the horizontal face over the opening and test the midpoint
    # at axle height. This filter does not cover arbitrary arched openings.
    spans = delta[:, :2]
    roof = ((delta[:, 2] < EPS) & (lower[:, 2] > FLOOR+1.2) & (lower[:, 2] < FLOOR+3.51)
            & (spans.max(1) > .74) & (spans.max(1) <= 1.6)
            & (spans.min(1) > .04) & (spans.min(1) < .26))
    patches = np.unique(np.c_[lower[roof], upper[roof, :2]].round(4), axis=0)
    candidates = []
    for x0, y0, z, x1, y1 in patches:
        x, y = (x0+x1)/2, (y0+y1)/2
        nx, ny = ((x1-x0)/2+.002, .01) if x1-x0 < y1-y0 else (.01, (y1-y0)/2+.002)
        blockers = occupancy([x-nx, y-ny, FLOOR+.1], [x+nx, y+ny, FLOOR+.2])
        sill = np.flatnonzero((delta[:, 2] < EPS) & (lower[:, 2] > FLOOR+.005)
                              & (lower[:, 2] < FLOOR+1.2)
                              & (np.abs(lower[:, 0]-x0) < .0002) & (np.abs(upper[:, 0]-x1) < .0002)
                              & (np.abs(lower[:, 1]-y0) < .0002) & (np.abs(upper[:, 1]-y1) < .0002))
        candidates.append(dict(centre_xy_m=[x, y], distance_m=hypot(x, y),
                               width_m=round(max(x1-x0, y1-y0), 4),
                               sill_height_m=round(float(lower[sill[0], 2]-FLOOR), 5) if len(sill) else None,
                               blocked_at_axle=bool(blockers), blocking_triangles=blockers))
    candidates.sort(key=lambda item: item['distance_m'])
    return dict(mesh_sha256=EXPECTED, triangle_count=len(mesh), floor_z_m=FLOOR,
                classification='Natural wall-to-block constriction, no architectural door assumed',
                opening=dict(x_m=[left, right], y_m=[entrance, exit_y], width_m=right-left,
                             length_m=exit_y-entrance, centre_x_m=(left+right)/2,
                             depth_after_exit_m=stop_wall-exit_y, back_wall_y_m=stop_wall,
                             entrance_midpoint_distance_m=hypot((left+right)/2, entrance),
                             checked_z_m=[z0, z1], wall_triangles=wall, block_triangles=block,
                             back_wall_triangles=back, interior_blockers=band),
                terminal_xyyaw=goal, envelopes=footprints,
                lintel_screen=dict(candidates=len(candidates),
                                   blocked_at_axle=sum(x['blocked_at_axle'] for x in candidates),
                                   sill_heights_m=dict(Counter(str(x['sill_height_m']) for x in candidates)),
                                   nearest_three=candidates[:3],
                                   not_rejected=[x for x in candidates if not x['blocked_at_axle']]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh', type=Path, nargs='?', default=DEFAULT)
    raw = parser.parse_args().mesh.read_bytes()
    if sha256(raw).hexdigest() != EXPECTED:
        raise ValueError('Indoor snapshot hash differs, face indices must be rechecked')
    result = analyse(np.frombuffer(raw, '<f8').reshape(-1, 3, 3))
    output = Path(__file__).with_name('geometry.json')
    output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(output)


if __name__ == '__main__':
    main()
