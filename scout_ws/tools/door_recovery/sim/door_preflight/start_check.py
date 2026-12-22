#!/usr/bin/env python3
"""Offline exclusion test for a flat 3 m start disk near the Indoor opening.

Use the measured world snapshot and the independent opening preflight.
The grid covers continuous positions. The half-diagonal is added to every
upper bound, so a centre between samples cannot invalidate an exclusion.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent
DEFAULT = Path('/tmp/scout77dev/trials/indoor_explorelongrvizcmu01/feedback/gazebo_mesh.f64')
RADIUS = 3.
INNER, OUTER = 3.6, 9.
STEP = .05
PAD = STEP / math.sqrt(2) + 1.e-9
FLOOR_TOL = .02


def section(tri, z):
    """Horizontal intersection segments. Dropping degeneracies is conservative."""
    points = []
    for i, a in enumerate(tri):
        b = tri[i-1]
        if min(a[2], b[2]) < z < max(a[2], b[2]):
            points.append(a[:2] + (b[:2]-a[:2])*((z-a[2])/(b[2]-a[2])))
    if len(points) == 2 and np.linalg.norm(points[0]-points[1]) > 1.e-10:
        return points
    return None


def compute(mesh, aperture, floor):
    left, right = aperture['x_m']
    mid = (left+right)/2
    entry = aperture['y_m'][0]
    low, high = mesh.min(1), mesh.max(1)
    # Superset of all candidate start centres, including the back side,
    # the opening itself, and corners of the bounding rectangle.
    lower = np.array([left-OUTER, entry-OUTER, floor-FLOOR_TOL])
    upper = np.array([right+OUTER, entry+OUTER, floor+FLOOR_TOL])
    gx, gy = [np.arange(lo, hi+STEP, STEP) for lo, hi in zip(lower[:2], upper[:2])]
    x, y = np.meshgrid(gx, gy)
    possible = np.zeros(x.shape, bool)
    # Any flat disk at the stipulated elevation must at least have support
    # under its centre. Include even wall and furniture triangle bounding
    # boxes that touch the floor band. This can only add candidate cells.
    for i in np.flatnonzero(((high >= lower) & (low <= upper)).all(1)):
        a, b = low[i] - STEP/2 - 1.e-9, high[i] + STEP/2 + 1.e-9
        possible |= (a[0] <= x) & (x <= b[0]) & (a[1] <= y) & (y <= b[1])
    x, y = x[possible], y[possible]
    # The original spawn is a separate reference, outside the search domain.
    x, y = np.r_[x, 0.], np.r_[y, 0.]
    dist = np.full(len(x), np.inf)
    witness = np.full(len(x), -1, dtype=int)
    z = floor + .16
    selected = ((high[:, 2] > z) & (low[:, 2] < z) &
                (high[:, :2] >= [x.min()-RADIUS-PAD, y.min()-RADIUS-PAD]).all(1) &
                (low[:, :2] <= [x.max()+RADIUS+PAD, y.max()+RADIUS+PAD]).all(1))
    n = 0
    for i in np.flatnonzero(selected):
        seg = section(mesh[i], z)
        if seg is None:
            continue
        n += 1
        a, b = seg
        dx, dy = b-a
        px, py = x-a[0], y-a[1]
        t = np.clip((px*dx+py*dy)/(dx*dx+dy*dy), 0., 1.)
        d = np.hypot(px-t*dx, py-t*dy)
        witness[d < dist] = i
        dist = np.minimum(dist, d)

    def bound(mask):
        # For any point in a cell the nearest-segment distance is no more
        # than the sampled distance plus the cell's half-diagonal.
        mask[-1] = False
        if not mask.any():
            raise ValueError('empty support domain')
        limit = float(dist[mask].max()+PAD)
        return dict(candidate_grid_cells=int(mask.sum()), clearance_upper_bound_m=limit,
                    cells_not_ruled_out=int((dist[mask]+PAD >= RADIUS).sum()),
                    full_radius_disk_excluded=limit < RADIUS)

    def in_band(d):
        return (d >= INNER-PAD) & (d <= OUTER+PAD) & (y <= entry+PAD)

    tests = dict(enlarged_rectangle=bound(np.ones(len(x), bool)),
                 front_distance_to_segment=bound(in_band(np.hypot(x-np.clip(x, left, right), y-entry))),
                 front_distance_to_midpoint=bound(in_band(np.hypot(x-mid, y-entry))),
                 longitudinal_distance=bound(in_band(entry-y)))
    if not tests['enlarged_rectangle']['full_radius_disk_excluded']:
        raise ValueError('exclusion no longer established, inspect surviving positions')
    return dict(radius_m=RADIUS, search_range_m=[INNER, OUTER], entry_x_m=[left, right],
                entry_y_m=entry, nominal_floor_z_m=floor, floor_band_m=FLOOR_TOL,
                obstacle_section_height_above_floor_m=.16, obstacle_segments=n,
                grid_spacing_m=STEP, continuous_bound_padding_m=PAD,
                method='Overcover possible floor centres by floor-band triangle bounding boxes. '
                       'The 0.16 m section alone excludes clearance. Each distance upper bound '
                       'includes a half-cell diagonal by the triangle inequality. No free-space '
                       'claim follows from omitting other heights.',
                tests=tests,
                origin=dict(xyyaw=[0., 0., 0.], nearest_entry_point_xy_m=[left, entry],
                            distance_to_entrance_segment_m=math.hypot(left, entry),
                            distance_to_entrance_midpoint_m=math.hypot(mid, entry),
                            body_to_entrance_segment_m=math.hypot(left-.93/2, entry-.70/2),
                            planning_envelope_to_entrance_segment_m=math.hypot(left-.97/2, entry-.74/2),
                            nearest_section_obstacle_m=float(dist[-1]),
                            obstacle_triangle_index=int(witness[-1]),
                            disk_intersects_obstacle=bool(dist[-1] < RADIUS),
                            disk_overlaps_opening=math.hypot(left, entry) <= RADIUS),
                recommendation='Use the original spawn as requested fallback. Its 3 m prior '
                               'overlaps real walls and must not override observed obstacles. '
                               'No simulation or navigation parameters changed.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh', nargs='?', type=Path, default=DEFAULT)
    data = parser.parse_args().mesh.read_bytes()
    previous = json.loads(HERE.joinpath('geometry.json').read_text())
    digest = sha256(data).hexdigest()
    if digest != previous['mesh_sha256']:
        raise ValueError('wrong Gazebo world snapshot')
    result = compute(np.frombuffer(data, '<f8').reshape(-1, 3, 3),
                     previous['opening'], previous['floor_z_m'])
    result['mesh_sha256'] = digest
    output = HERE / 'start_check.json'
    output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(output)


if __name__ == '__main__':
    main()
