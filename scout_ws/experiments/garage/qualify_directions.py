#!/usr/bin/env python3
"""Static native-Garage directional fixture audit. No ROS, planner, GPU or motion replay.

Run python3 -B qualify_directions.py [--output directions.json]. The only mission
inputs are a local goal and heading. Origin and layer hints are simulator-only.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from audit_pose import GARAGE, GARAGE_HASH, HALF, TOP, load_mesh, triangle_box
from qualify import AXLE, MARGIN, SLACK, TRACK, TYRE, coverage, intersections

SPAN = 3.6
A = np.array([40., 39., 3.17])
B = np.array([40., 42.6, 2.8863766053])
FRONT, SIDE = HALF + MARGIN
PIVOT_RADIUS = math.hypot(FRONT, SIDE)
HALF_PI = math.pi/2


def limits(local, floor, lo, hi):
    """Continuous flat-patch support plus full prism, in an oriented tangent frame."""
    lo, hi = np.asarray(lo), np.asarray(hi)
    keep = ((local[:, :, :2].min(1) <= hi[:2]) & (local[:, :, :2].max(1) >= lo[:2])).all(1)
    ok, gap = coverage(local[keep & floor], lo, hi)
    count = int(triangle_box(local[keep] - (lo+hi)*.5, (hi-lo)*.5).sum())
    return dict(ok=bool(ok and gap == 0 and count == 0), covered=ok, uncovered_m2=gap,
                obstacle_faces=count)


def deck(mesh, normals, hint):
    z = intersections(mesh, hint[None, :2])[0]
    ids = np.flatnonzero(np.isfinite(z) & (normals[:, 2] > .9))
    if not len(ids):
        return None, None, None
    face = ids[np.argmin(abs(z[ids] - hint[2]))]
    other = abs(z[ids] - z[face])
    # Faces sharing the same support plane are a single deck.
    separation = float(other[other > SLACK].min()) if np.any(other > SLACK) else None
    return int(face), float(z[face]), separation


def wheel_bands(local, floor, length):
    """Sample all tyre widths along both tracks with 14 independent ray rows."""
    positions = np.linspace(-AXLE, length+AXLE, 1101)
    dy = np.linspace(-TYRE/2, TYRE/2, 7)
    points = np.stack(np.meshgrid(positions, np.r_[dy-TRACK, dy+TRACK]), axis=-1).reshape(-1, 2)
    lo, hi = [-AXLE, -TRACK-TYRE/2, -.08], [length+AXLE, TRACK+TYRE/2, .08]
    ids = np.flatnonzero(((local.max(1) >= lo) & (local.min(1) <= hi)).all(1))
    if not len(ids):
        return len(points), None
    # Batch intersections so rejected strips at walls cannot exhaust memory.
    failed, peak = 0, None
    for start in range(0, len(points), 512):
        hits = intersections(local[ids], points[start:start+512])
        hits[(hits > .08) | (hits < -.08)] = -np.inf
        first = hits.argmax(axis=1)
        error = abs(hits[np.arange(len(hits)), first])
        failed += int(((error >= SLACK) | ~floor[ids[first]]).sum())
        good = error[np.isfinite(error)]
        if good.size:
            peak = max(peak or 0., float(good.max()))
    return failed, peak


def lane(mesh, normals, spawn, yaw, span=SPAN):
    face, z, separation = deck(mesh, normals, spawn)
    if face is None:
        raise ValueError('no upward surface near candidate spawn')
    centre = np.r_[spawn[:2], z]
    horizontal = np.array([math.cos(yaw), math.sin(yaw)])
    horizontal[abs(horizontal) < 1.e-12] = 0.
    up = normals[face]
    forward = np.r_[horizontal, -np.dot(horizontal, up[:2])/up[2]]
    forward /= np.linalg.norm(forward)
    left = np.cross(up, forward)
    basis = np.column_stack((forward, left, up))
    length = span / np.linalg.norm(forward[:2])
    end = centre + forward * length
    _, ez, sep_end = deck(mesh, normals, end)
    end_error = abs(end[2]-ez) if ez is not None else None
    roll = math.atan2(left[2], up[2])
    pitch = -math.asin(forward[2])
    # In contact.hpp the initial unbanked tyres are probed vertically within
    # +/-15 cm. Bound the worst discrepancy over the complete wheel footprint.
    wheel_delta = (AXLE*abs(np.dot(horizontal, up[:2])) +
                   (TRACK+TYRE*.5)*abs(np.dot([-horizontal[1], horizontal[0]], up[:2]))) / up[2]
    initial_error = float(abs(spawn[2]-z) + wheel_delta)
    local = (mesh-centre) @ basis
    floor = (np.abs(local[:, :, 2]).max(1) < SLACK) & (normals @ up > .99999)
    strip = limits(local, floor, [-FRONT, -SIDE, SLACK], [length+FRONT, SIDE, TOP])
    misses, maximum = wheel_bands(local, floor, length)
    # Any in-place heading change on this plane fits within a disk about
    # the tread origin. A circumscribing square yields a conservative test.
    r = PIVOT_RADIUS
    pivots = [limits(local, floor, [s-r, -r, SLACK], [s+r, r, TOP])['ok']
              for s in (0., length)]
    # Projection on the approach direction lower-bounds the radial distance
    # of the entire tilted prism, including the tilt of the 1 m upper edge.
    nearest = span - FRONT*abs(forward[:2] @ horizontal) - SIDE*abs(left[:2] @ horizontal)
    nearest += min(0., TOP*(up[:2] @ horizontal))
    flags = []
    for valid, reason in (
            (initial_error < .15, 'outside_initial_probe_band'),
            (all(v is None or v > .30 for v in (separation, sep_end)), 'ambiguous_deck'),
            (end_error is not None and end_error < SLACK, 'endpoint_off_start_plane'),
            (abs(roll) < math.radians(20) and abs(pitch) < math.radians(25), 'inclination_limit'),
            (strip['covered'] and strip['uncovered_m2'] == 0., 'support_gap'),
            (strip['obstacle_faces'] == 0, 'obstacle'),
            (not misses, 'tyre_support'),
            (nearest > 3., 'terminal_envelope_inside_prior')):
        if not valid:
            flags.append(reason)
    return dict(ok=not flags, flags=flags, spawn_xyz=spawn.tolist(), spawn_yaw=yaw,
                goal=[*(span*horizontal).tolist(), yaw],
                deck=dict(start_z_m=z, end_z_m=ez, end_plane_error_m=end_error,
                          next_layer_separation_m=[separation, sep_end],
                          initial_probe_error_bound_m=initial_error),
                attitude_deg=dict(roll=math.degrees(roll), pitch=math.degrees(pitch)),
                surface_m=length, sweep=strip, failed_tyre_rays=misses, max_tyre_error_m=maximum,
                pivot_clear_at_start_end=pivots, terminal_min_xy_lower_bound_m=nearest,
                terminal_radial_slack_m=nearest-3.)


def paired(a, b):
    def endpoints(v):
        xy = np.array(v['spawn_xyz'][:2])
        return np.r_[xy, v['deck']['start_z_m']], np.r_[xy+v['goal'][:2], v['deck']['end_z_m']]
    p, q = endpoints(a)
    t, s = endpoints(b)
    mismatch = max(float(np.linalg.norm(p-s)), float(np.linalg.norm(q-t)))
    heading = abs(math.remainder(a['spawn_yaw']-b['spawn_yaw']-math.pi, math.tau))
    return dict(ok=bool(a['ok'] and b['ok'] and mismatch < SLACK and heading < 1.e-10),
                max_reversed_xyz_error_m=mismatch, opposite_yaw_error_rad=heading,
                slope_distance_difference_m=abs(a['surface_m']-b['surface_m']))


def long_pair(source, span=10.):
    """Strictly opposed headings on the same lower ramp. Keep all vertical layers."""
    a = A.copy()
    b = np.array([a[0], a[1]+span, 2.38])
    # Larger than the padded vehicle at any orientation plus the 1 m mast.
    select = ((source[:, :, :2].max(1) >= a[:2]-1.5) &
              (source[:, :, :2].min(1) <= b[:2]+1.5)).all(1)
    mesh = source[select]
    normals = np.cross(mesh[:, 1]-mesh[:, 0], mesh[:, 2]-mesh[:, 0])
    normals /= np.maximum(1.e-100, np.linalg.norm(normals, axis=1, keepdims=True))
    fa, za, _ = deck(mesh, normals, a)
    fb, zb, _ = deck(mesh, normals, b)
    if fa is None or fb is None:
        raise ValueError('missing long-pair deck')
    b[2] = round(zb, 10)
    downhill = lane(mesh, normals, a, HALF_PI, span)
    uphill = lane(mesh, normals, b, -HALF_PI, span)
    pair = paired(downhill, uphill)
    # Independent of the two end-face extrapolations, use the single plane
    # through both native endpoints for a shared strip and all-yaw middle.
    origin = np.r_[a[:2], za]
    chord = np.r_[b[:2], zb]-origin
    length = float(np.linalg.norm(chord))
    forward = chord/length
    left = np.array([-1., 0., 0.])
    normal = np.cross(forward, left)
    local = (mesh-origin) @ np.column_stack((forward, left, normal))
    floor = (np.abs(local[:, :, 2]).max(1) < SLACK) & (normals @ normal > .99999)
    common = limits(local, floor, [-FRONT, -SIDE, SLACK], [length+FRONT, SIDE, TOP])
    nearby = ((local[:, :, :2].max(1) >= [-PIVOT_RADIUS, -PIVOT_RADIUS]) &
              (local[:, :, :2].min(1) <= [length+PIVOT_RADIUS, PIVOT_RADIUS])).all(1) & floor
    peak = float(np.abs(local[nearby, :, 2]).max())
    angle = float(np.arctan2(np.linalg.norm(np.cross(normals[nearby], normal), axis=1),
                            normals[nearby] @ normal).max())
    # Projection onto world y lower-bounds distance to either origin. Include
    # the larger side of the mast tilt for both ends and the plane mismatch.
    pad = peak + math.hypot(PIVOT_RADIUS, TOP)*angle

    def middle(allow_turn, inset):
        radius = PIVOT_RADIUS if allow_turn else FRONT
        half_width = PIVOT_RADIUS if allow_turn else SIDE
        reach = radius*abs(forward[1]) + TOP*abs(normal[1]) + pad
        sweep = limits(local, floor, [inset/forward[1]-radius, -half_width, SLACK],
                       [(span-inset)/forward[1]+radius, half_width, TOP])
        return dict(ok=bool(sweep['ok'] and inset-reach > 3.), sweep=sweep,
                    absolute_x_m=a[0], world_y_closed_m=[a[1]+inset, b[1]-inset],
                    downhill_local_y_closed_m=[inset, round(span-inset, 10)],
                    uphill_local_y_closed_m=[round(inset-span, 10), -inset],
                    horizontal_length_m=round(span-2*inset, 10), either_start_min_xy_lower_bound_m=inset-reach,
                    minimum_prior_clearance_m=inset-reach-3.)

    straight, pivot = middle(False, 3.6), middle(True, 3.72)
    pair.update(horizontal_m=span, native_chord_m=length, delta_z_downhill_m=float(zb-za),
                max_tangent_length_minus_chord_abs_m=max(abs(v['surface_m']-length)
                                                         for v in (downhill, uphill)),
                common_sweep=common, common_plane_max_vertex_error_m=peak,
                common_plane_max_normal_error_rad=angle, projection_error_allowance_m=pad,
                straight_middle=straight, all_yaw_middle=pivot,
                downhill=downhill, uphill_reversed=uphill,
                scope='Exact centreline coordinates on the common endpoint plane. Intervals are '
                'closed and rounded inward. Full padded prism includes the tilted mast. Both '
                'fixed 3 m priors excluded geometrically. Check actual deviations and each '
                'run’s measured support and prior provenance separately.')
    pair['ok'] = bool(pair['ok'] and common['ok'] and straight['ok'] and pivot['ok'] and
                      all(downhill['pivot_clear_at_start_end'] + uphill['pivot_clear_at_start_end']))
    return pair


def inspect():
    source = load_mesh(GARAGE)
    # Every candidate lies within 3.6 m in XY of A. Keep a further 1.4 m
    # for pivots and tilted height. Preserve every deck in the retained area.
    nearby = ((source[:, :, :2].max(1) >= A[:2]-5.) &
              (source[:, :, :2].min(1) <= A[:2]+5.)).all(1)
    mesh = source[nearby]
    normals = np.cross(mesh[:, 1]-mesh[:, 0], mesh[:, 2]-mesh[:, 0])
    normals /= np.maximum(1.e-100, np.linalg.norm(normals, axis=1, keepdims=True))
    downhill = lane(mesh, normals, A, HALF_PI)
    uphill = lane(mesh, normals, B, -HALF_PI)
    east = lane(mesh, normals, A, 0.)
    west = lane(mesh, normals, A, math.pi)
    back = lane(mesh, normals, np.array([43.6, 39., 3.17]), math.pi)
    checks = dict(downhill=downhill, uphill_reversed=uphill, cross_east=east,
                  cross_west_same_start=west, cross_west_reversed=back)
    for degrees in (22.5, 45., 67.5, 112.5, 135., 157.5, -157.5, -135., -112.5,
                    -90., -67.5, -45., -22.5):
        checks[f'from_A_{degrees:g}deg'] = lane(mesh, normals, A, math.radians(degrees))
    pair = paired(downhill, uphill)
    return dict(scope='Offline native Garage geometry qualification only. No trajectory, sensing, HT or '
                'navigation evidence. No geometry or steering hints provided to the planner.',
                mesh_sha256=GARAGE_HASH, native_triangles=len(source),
                method=dict(horizontal_span_m=SPAN, scout_length_width_m=(2*HALF).tolist(),
                            margin_m=MARGIN, normal_clearance_m=[SLACK, TOP],
                            coverage='GEOS union covers the full swept rectangle on the start plane. '
                            'Triangle/box SAT checks the closed prism. An off-plane failure need not mean a wall.',
                            tyre_width_m=TYRE, tyre_rays_per_strip=15414, pivot_square_half_extent_m=PIVOT_RADIUS,
                            pivot='Conservative all-yaw support and clearance at each fixed endpoint. '
                            'No turn is required with the stated spawn yaw. Pivot results do not certify '
                            'intermediate steering or full clearance from the prior during a terminal pivot.',
                            layer='Nearest upward surface to absolute start z, then to its tangent extrapolation '
                            'at the endpoint. Separation excludes coincident faces. Only the simulator sees spawn_xyz.',
                            prior='Three-metre radius in map XY. Terminal bound applies at the exact requested '
                            'pose and yaw only. Recheck actual odometry, all measured supports and prior use separately.'),
                strict_reverse_pair=pair, cross_reverse_pair=paired(east, back),
                straight_qualified=[k for k, v in checks.items() if v['ok']],
                straight_and_both_pivots_qualified=[k for k, v in checks.items()
                                                    if v['ok'] and all(v['pivot_clear_at_start_end'])],
                cases=checks, long_reverse_pair=long_pair(source))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = inspect()
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    if args.output:
        args.output.write_text(text)
    print(text, end='')
    raise SystemExit(0 if report['strict_reverse_pair']['ok'] and report['long_reverse_pair']['ok'] else 1)
