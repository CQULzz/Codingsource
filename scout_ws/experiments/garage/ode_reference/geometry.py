"""Independent CPU-only geometry checks on the native Garage mesh.

Input trace stores base_link centres and Rz Ry Rx, optionally actual hinge body
centres and world axle directions. Nothing here produces simulator commands.
"""
from pathlib import Path
import json
import math
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from audit_pose import GARAGE, GARAGE_HASH, load_mesh, rotation, triangle_box
from qualify import AXLE, TRACK, TYRE, SLACK, coverage
from qualify_directions import FRONT, SIDE, TOP, deck, wheel_bands

RADIUS = .16459
BASE = .23479
BRAKE = .15
CAP = .20
BOX = np.array([.925, .380, .210]) / 2
BANDS = np.array([(a, b, -.0702) for a in (AXLE, -AXLE) for b in (TRACK, -TRACK)])


def _frame(mesh, case):
    x, a, b = (float(case[k]) for k in ('x', 'y0', 'y1'))
    if case['heading'] not in (1, -1) or a == b or mesh.shape != (84313, 3, 3):
        raise ValueError('expected native mesh and a signed heading on a nonempty section')
    y0, y1 = sorted((a, b))
    # Use only a coarse deck hint. Read each endpoint and both brake extensions
    # independently from the source mesh. Check all levels against the swept body.
    ys = [y0-BRAKE, y0, y1, y1+BRAKE]
    if abs(x-38.72) < .1:
        ys += [45.40, 45.52]
    normals = np.cross(mesh[:, 1]-mesh[:, 0], mesh[:, 2]-mesh[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1.e-20)
    near = np.flatnonzero(((mesh[:, :, :2].max(1) >= [x-.01, ys[0]-.01]) &
                           (mesh[:, :, :2].min(1) <= [x+.01, ys[3]+.01])).all(1))
    ends = []
    for y in ys:
        face, z, sep = deck(mesh[near], normals[near], np.array([x, y, 2.7]))
        if face is None or abs(z-2.7) > .40 or (sep is not None and sep <= .30):
            raise ValueError('ambiguous or missing ramp deck')
        ends.append(dict(x=x, y=y, z=z, dae_face=int(near[face]), next_layer_m=sep))
    origin = np.array([x, ys[0], ends[0]['z']])
    up = normals[ends[0]['dae_face']]
    forward = np.array([0., 1., -up[1]/up[2]])
    forward /= np.linalg.norm(forward)
    basis = np.column_stack((forward, np.cross(up, forward), up))
    for e in ends:
        e['normal_error_m'] = float(abs((np.array([x, e['y'], e['z']])-origin) @ up))
        if e['normal_error_m'] >= SLACK or normals[e['dae_face']] @ up <= .99999:
            raise ValueError('qualification leaves the reference deck')
    local = (mesh-origin) @ basis
    floor = (np.abs(local[:, :, 2]).max(1) < SLACK) & (normals @ up > .99999)
    return origin, basis, local, floor, ends


def _box(local, floor, lo, hi):
    """SAT against all non-road faces. Isotropic box inflation lower bounds L2 distance."""
    candidates = np.flatnonzero(~floor & ((local.max(1) >= lo-CAP-1.e-7) &
                                        (local.min(1) <= hi+CAP+1.e-7)).all(1))
    triangles = local[candidates] - .5*(hi+lo)
    half = .5*(hi-lo)
    conflict = candidates[triangle_box(triangles, half)]
    low, high = 0., CAP
    if not len(conflict):
        if not triangle_box(triangles, half+CAP).any():
            low = CAP
        else:
            for _ in range(19):
                mid = .5*(low+high)
                if triangle_box(triangles, half+mid).any():
                    high = mid
                else:
                    low = mid
    return dict(clear=not len(conflict), possible_conflict_faces=conflict.tolist(),
                nonroad_clearance_lower_m=low, local_bounds_m=[lo.tolist(), hi.tolist()])


def _coverage(local, floor, lo, hi):
    use = floor & ((local[:, :, :2].max(1) >= lo[:2]) &
                   (local[:, :, :2].min(1) <= hi[:2])).all(1)
    covered, missing = coverage(local[use], lo, hi)
    return dict(covered=bool(covered and missing == 0), missing_m2=missing)


def qualify(mesh, case):
    """Check both overrun ends, body, and full-width tread support before a run."""
    origin, basis, local, floor, ends = _frame(mesh, case)
    length = (ends[3]['y']-origin[1])/basis[1, 0]
    lo, hi = np.array([-FRONT, -SIDE, 0.]), np.array([length+FRONT, SIDE, TOP])
    padded = _box(local, floor, lo, hi)
    support = _coverage(local, floor, lo, hi)
    missed, error = wheel_bands(local, floor, length)
    along, lateral = AXLE+RADIUS, TRACK+TYRE*.5
    tyre = _box(local, floor, np.array([-along, -lateral, 0.]),
                np.array([length+along, lateral, 2*RADIUS]))
    return dict(ok=bool(padded['clear'] and tyre['clear'] and support['covered'] and not missed),
                mesh_sha256=GARAGE_HASH, extended_endpoints_and_core=ends, brake_extra_each_end_m=BRAKE,
                terrain_normal=basis[:, 2].tolist(), extended_surface_length_m=float(length),
                padded=padded, tread=tyre, support=support, tyre_rays=15414,
                failed_tyre_rays=missed, peak_tyre_ray_error_m=error, clearance_cap_m=CAP,
                scope='Straight independent spawns. No turning permission. Closed padded and tyre '
                      'bounding boxes in ramp coordinates include both overrun strips. No dynamics.')


def audit(mesh, case, trace):
    """Offline report. The input XYZ is the chassis centre, never wheel contact height."""
    origin, basis, local, floor, _ = _frame(mesh, case)
    rows = np.asarray([[r[k] for k in ('t','x','y','z','roll','pitch','yaw')] for r in trace],
                      dtype=float)
    if len(rows)<2 or not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0])<=0):
        raise ValueError('invalid measured trace')
    angles = np.unwrap(rows[:, 4:], axis=0)
    dtheta = float(np.abs(np.diff(angles, axis=0)).sum(1).max())
    xyz = rows[:, 1:4]
    rot = np.stack([rotation(p) for p in rows[:, 1:]])
    base = xyz - BASE * rot[:, :, 2]
    centres = (xyz-origin) @ basis
    local_rot = np.einsum('ij,njk->nik', basis.T, rot)
    # For linear XYZ and RPY interpolation, a rotating material point has a
    # chord departure <= radius * sum(|delta angles|)^2 / 8 per interval.
    def swept(offset, half):
        c = centres + local_rot @ offset
        ext = np.abs(local_rot) @ half
        radius = np.linalg.norm(np.abs(offset)+half)
        pad = radius*dtheta*dtheta/8. + 1.e-9
        return (c-ext).min(0)-pad, (c+ext).max(0)+pad
    chassis = _box(local, floor, *swept(np.zeros(3), BOX))
    lo, hi = swept(np.array([0.,0.,TOP/2-BASE]), np.array([FRONT,SIDE,TOP/2]))
    padded = _box(local, floor, lo, hi)
    support = _coverage(local, floor, lo, hi)
    actual = all('wheel_centres' in r and 'wheel_axes' in r for r in trace)
    if actual:
        wheels, axes = [np.asarray([r[k] for r in trace],dtype=float)
                        for k in ('wheel_centres','wheel_axes')]
        if (wheels.shape != (len(rows),4,3) or axes.shape != wheels.shape or
                not np.isfinite(wheels).all() or not np.isfinite(axes).all()):
            raise ValueError('invalid wheel data')
    else:
        if any('wheel_centres' in r or 'wheel_axes' in r for r in trace):
            raise ValueError('partial wheel data')
        wheels = xyz[:,None,:] + BANDS @ rot.transpose(0,2,1)
        axes = np.broadcast_to(rot[:,None,:,1], wheels.shape)
    norms = np.linalg.norm(axes,axis=2,keepdims=True)
    if np.max(np.abs(norms-1.)) > .001:
        raise ValueError('wheel axis not unit')
    axes = axes/norms
    # Support function of the solid cylinder about its arbitrary measured axis.
    ax = axes @ basis
    wc = (wheels-origin) @ basis
    ext = TYRE*.5*np.abs(ax) + RADIUS*np.sqrt(np.maximum(0.,1.-ax*ax))
    # Under linear centre/shortest axis-arc interpolation any rim point is
    # within rho*delta_angle/2 of its orientation at the nearer endpoint.
    da = np.arccos(np.clip(np.sum(axes[:-1]*axes[1:],axis=2),-1.,1.))
    pad = math.hypot(RADIUS,TYRE/2)*float(da.max())/2 + 1.e-9
    if not actual:
        pad += np.linalg.norm(BANDS[0])*dtheta*dtheta/8 + math.hypot(RADIUS,TYRE/2)*dtheta/2
    wlo = (wc-ext).min((0,1))-pad
    whi = (wc+ext).max((0,1))+pad
    tread = _box(local, floor, wlo, whi)
    tread_support = _coverage(local, floor, wlo, whi)
    # Signed normal gap to reference plane at the lowest tread rim point.
    gap = wc[:,:,2]-ext[:,:,2]
    settled = rows[:,0]>=2.
    direction = math.copysign(1.,case['y1']-case['y0'])
    progress = direction*(base[:,1]-case['y0'])
    overrun = max(0.,float(progress.max()-abs(case['y1']-case['y0'])))
    return dict(ok=bool(chassis['clear'] and tread['clear'] and padded['clear']
                        and support['covered'] and tread_support['covered']),
                samples=len(rows), max_observed_interval_s=float(np.diff(rows[:,0]).max()),
                mesh_sha256=GARAGE_HASH, measured_wheel_axes_and_centres=actual,
                wheel_orientation_allowance_m=pad, clearance_cap_m=CAP,
                padded=padded, chassis=chassis, tread=tread, padded_support=support,
                tread_support=tread_support, start_end_footprint_xyz_m=base[[0,-1]].tolist(),
                max_abs_lateral_m=float(np.abs(base[:,0]-case['x']).max()),
                max_overshoot_m=overrun, max_initial_backdrift_m=max(0.,float(-progress.min())),
                within_prechecked_strip_longitudinally=bool(max(overrun,-progress.min())<=BRAKE),
                min_tread_plane_gap_m=float(gap.min()), max_tread_plane_gap_m=float(gap.max()),
                after_2s_gap_minmax_by_wheel_m=([[float(a),float(b)] for a,b in
                    zip(gap[settled].min(0), gap[settled].max(0))] if settled.any() else None),
                scope='Conservative tangent-coordinate bounding boxes over measured states and '
                      'linear XYZ/RPY interpolation, shortest wheel-axis arcs. SAT against every '
                      'non-road face. A flagged box indicates risk, not necessarily contact. Road '
                      'is the upward coplanar deck within 0.5 mm. Signed rim gaps refer to its '
                      'reference plane. Ground support is geometric coverage only. The 0.97 x '
                      '0.74 x 1 m envelope includes safety margin. Unrecorded dynamics not inferred.')


if __name__ == '__main__':
    source = load_mesh(GARAGE)
    print(json.dumps([qualify(source, dict(x=x,y0=a,y1=b,heading=1))
                      for x,a,b in [(40.,42.72,45.28),(38.72,44.40,46.52)]],
                     indent=2, allow_nan=False))
