#!/usr/bin/env python3
"""Offline static Garage strip qualification. Never imported by the simulator or planner.

Use python3 -B qualify.py [--output qualification.json]. No poses, timestamps,
sensor packets, controls or scores are generated. All geometry is in native DAE xyz.
"""
import argparse
import ctypes as C
import json
import math
from pathlib import Path

import numpy as np

from audit_pose import GARAGE, GARAGE_HASH, HALF, TOP, load_mesh, triangle_box

# Dimensions and tolerance adapted from the original isolated
# coverage_lab/night/garage_physics.py strip() and the Scout collision model.
MARGIN, SLACK = .02, .0005
AXLE, TRACK, TYRE = .249, .29153, .11653


def coverage(triangles, lo, hi):
    """GEOS closed-set coverage and uncovered area, after garage_physics.area_cover."""
    if not len(triangles):
        return False, float(np.prod((hi-lo)[:2]))
    lib = C.CDLL('libgeos_c.so.1')
    ptr = C.c_void_p

    def bind(name, result, *args):
        fn = getattr(lib, name)
        fn.argtypes, fn.restype = args, result
        return fn

    init = bind('GEOS_init_r', ptr)
    finish = bind('GEOS_finish_r', None, ptr)
    parse = bind('GEOSGeomFromWKT_r', ptr, ptr, C.c_char_p)
    free = bind('GEOSGeom_destroy_r', None, ptr, ptr)
    union = bind('GEOSUnaryUnion_r', ptr, ptr, ptr)
    covers = bind('GEOSCovers_r', C.c_byte, ptr, ptr, ptr)
    diff = bind('GEOSDifference_r', ptr, ptr, ptr, ptr)
    area = bind('GEOSArea_r', C.c_int, ptr, ptr, C.POINTER(C.c_double))

    def polygon(points):
        return 'POLYGON ((' + ','.join('%.17g %.17g' % tuple(p[:2])
                                       for p in [*points, points[0]]) + '))'

    objects = []

    def own(g):
        if not g:
            raise RuntimeError('GEOS operation failed')
        objects.append(g)
        return g

    ctx = init()
    if not ctx:
        raise RuntimeError('GEOS unavailable')
    try:
        a, b = lo[:2]
        x, y = hi[:2]
        box = own(parse(ctx, polygon([(a, b), (x, b), (x, y), (a, y)]).encode()))
        wkt = 'GEOMETRYCOLLECTION (' + ','.join(map(polygon, triangles)) + ')'
        surface = own(union(ctx, own(parse(ctx, wkt.encode()))))
        covered = covers(ctx, surface, box)
        gap = own(diff(ctx, box, surface))
        missing = C.c_double()
        if covered not in (0, 1) or area(ctx, gap, C.byref(missing)) != 1:
            raise RuntimeError('invalid GEOS coverage result')
        return bool(covered), missing.value
    finally:
        for obj in reversed(objects):
            free(ctx, obj)
        finish(ctx)


def intersections(mesh, xy):
    """Vertical line/triangle intersections, preserving every layer and face ID."""
    a = mesh[:, 0]
    u, v = mesh[:, 1]-a, mesh[:, 2]-a
    det = np.cross(u, v)[:, 2]
    valid = np.abs(det) > 1.e-12
    dx, dy = (xy[:, None] - a[:, :2]).transpose(2, 0, 1)
    divisor = np.where(valid, det, 1.)
    s = (dx*v[:, 1] - dy*v[:, 0])/divisor
    t = (dy*u[:, 0] - dx*u[:, 1])/divisor
    inside = valid & (s >= -1.e-9) & (t >= -1.e-9) & (s+t <= 1.+1.e-9)
    return np.where(inside, a[:, 2] + s*u[:, 2] + t*v[:, 2], -np.inf)


def qualify(mesh, x=40., y0=39., y1=42.6, hint=3.17):
    normals = np.cross(mesh[:, 1]-mesh[:, 0], mesh[:, 2]-mesh[:, 0])
    normals /= np.maximum(1.e-100, np.linalg.norm(normals, axis=1, keepdims=True))
    layers = intersections(mesh, np.array([[x, y0]]))[0]
    candidates = np.flatnonzero(np.isfinite(layers) & (normals[:, 2] > .9))
    if not len(candidates):
        raise ValueError('no upward support at section origin')
    face = candidates[np.argmin(abs(layers[candidates]-hint))]
    origin = np.array([x, y0, layers[face]])
    normal = normals[face]
    forward = np.array([0., 1., -normal[1]/normal[2]])
    forward /= np.linalg.norm(forward)
    left = np.cross(normal, forward)
    basis = np.column_stack((forward, left, normal))
    length = (y1-y0) / forward[1]
    end = origin + length * forward
    local = (mesh-origin) @ basis
    front, side = HALF + MARGIN
    lo, hi = np.array([-front, -side, SLACK]), np.array([length+front, side, TOP])
    conflicts = np.flatnonzero(triangle_box(local-(lo+hi)*.5, (hi-lo)*.5))
    within = ((local[:, :, :2].max(1) >= lo[:2]) & (local[:, :, :2].min(1) <= hi[:2])).all(1)
    floor = within & (np.abs(local[:, :, 2]).max(1) < SLACK) & (normals @ normal > .99999)
    covered, gap = coverage(local[floor], lo, hi)
    # Independent normal rays sample both complete tread bands, including all
    # four tyre edges. The continuous coverage test above is the support proof.
    sx = np.linspace(-AXLE, length+AXLE, 1101)
    dy = np.linspace(-TYRE/2, TYRE/2, 7)
    xy = np.stack(np.meshgrid(sx, np.r_[dy-TRACK, dy+TRACK]), axis=-1).reshape(-1, 2)
    ids = np.flatnonzero(within & (local[:, :, 2].min(1) <= .08) & (local[:, :, 2].max(1) >= -.08))
    rays = intersections(local[ids], xy)
    rays[rays > .08] = -np.inf
    if len(ids):
        closest = rays.argmax(axis=1)
        err = abs(rays[np.arange(len(xy)), closest])
        valid = (err < SLACK) & floor[ids[closest]]
    else:
        err = np.full(len(xy), np.inf)
        valid = np.zeros(len(xy), dtype=bool)
    # A lower bound on projected XY distance for the *whole* terminal prism,
    # including the extra margin and mast. The approach is along world +y.
    nearest = (y1-y0) - front*abs(forward[1]) - side*abs(left[1]) + min(0., TOP*normal[1])
    passed = (abs(origin[2]-hint) < .16 and length >= 3.6 and nearest > 3.
              and covered and gap == 0. and not len(conflicts) and valid.all())
    return dict(ok=bool(passed), scope='Static native DAE only. Offline simulation fixture check. '
                'No motion, sensing, HT, path feasibility or navigation result. Never passed to the planner.',
                mesh_sha256=GARAGE_HASH, triangles=len(mesh),
                section=dict(world_x_m=x, world_y_m=[y0, y1], heading='+y', layer_hint_m=hint,
                             upward_layers_at_start=len(candidates), selected_face=int(face),
                             surface_z_m=[origin[2], end[2]], horizontal_m=y1-y0, surface_m=length,
                             grade_deg=math.degrees(math.atan2(forward[2], forward[1]))),
                support=dict(method='GEOS covers and difference over coplanar projected triangle union',
                             plane_tolerance_m=SLACK, faces=int(floor.sum()),
                             area_m2=float(np.prod((hi-lo)[:2])), covered=covered, uncovered_m2=gap,
                             tyre_width_m=TYRE, normal_rays=len(xy), failed_rays=int((~valid).sum()),
                             max_finite_error_m=float(err[np.isfinite(err)].max()) if np.isfinite(err).any() else None),
                clearance=dict(method='closed triangle vs tangent-frame prism SAT',
                               scout_length_width_m=(2*HALF).tolist(), extra_margin_m=MARGIN,
                               body_z_m=[SLACK, TOP], intersecting_faces=len(conflicts)),
                terminal=dict(prior_radius_m=3., whole_prism_min_xy_distance_lower_bound_m=nearest,
                              entirely_beyond_prior=bool(nearest > 3.)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = qualify(load_mesh(GARAGE))
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    if args.output:
        args.output.write_text(text)
    print(text, end='')
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
