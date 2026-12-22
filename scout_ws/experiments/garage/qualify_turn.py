#!/usr/bin/env python3
"""Offline endpoint and all-yaw area qualification for a single new Garage goal.

Read-only native mesh geometry. No motion sequence, timestamps, sensor data,
ROS participants, HT scores or planner calls are constructed here.
"""
import json
import math
from pathlib import Path

import numpy as np

from audit_navigation import lower_bound, require
from audit_pose import GARAGE, GARAGE_HASH, TOP, load_mesh, rotation
from check_protocol import digest
from qualify import AXLE, TRACK, TYRE, SLACK, intersections
from qualify_directions import A, FRONT, SIDE, PIVOT_RADIUS, deck, limits


GOAL = (3.2, 2.4, 0.)
YAW = math.pi/2


def orientation(normal, yaw):
    gx, gy = -normal[:2] / normal[2]
    f = gx*math.cos(yaw) + gy*math.sin(yaw)
    l = -gx*math.sin(yaw) + gy*math.cos(yaw)
    return math.atan2(l, math.hypot(1., f)), -math.atan(f)


def endpoint(mesh, unit, xyz, yaw, normal):
    roll, pitch = orientation(normal, yaw)
    pose = np.r_[xyz, roll, pitch, yaw]
    rot = rotation(pose)
    require(np.linalg.norm(rot[:,2]-normal) < 1.e-10, 'inconsistent surface bearing')
    # Sample all four tread widths, separately from the simulator's 12 contacts.
    probes = np.array([[a, w+d, 0.] for a in (-AXLE, AXLE) for w in (-TRACK, TRACK)
                       for d in np.linspace(-TYRE/2, TYRE/2, 7)])
    expected = probes@rot.T + xyz
    z = intersections(mesh, expected[:,:2])
    z[np.abs(z-expected[:,2:3]) > .15] = -np.inf
    hit = z.argmax(axis=1)
    error = np.abs(z.max(axis=1) - expected[:,2])
    supported = np.isfinite(error) & (error < SLACK) & (unit[hit]@normal > .99999)
    finite = error[np.isfinite(error)]
    return dict(native_xyz_m=xyz.tolist(), roll_pitch_yaw_deg=np.degrees(pose[3:]).tolist(),
                width_probes=len(probes), unsupported=int((~supported).sum()),
                peak_contact_error_m=float(finite.max()) if finite.size else None,
                settled_prism_min_radius_bound_m=lower_bound(pose, xyz[:2]-A[:2]))


def qualify(source, goal):
    x,y,yaw = goal
    xy = np.array([x,y])
    # Preserve all vertical layers. The box spans both endpoints with >1 m
    # additional XY room for the tilted prism in any heading.
    lo = A[:2] + np.minimum(0.,xy) - 1.5
    hi = A[:2] + np.maximum(0.,xy) + 1.5
    mesh = source[((source[:,:,:2].max(1) >= lo) & (source[:,:,:2].min(1) <= hi)).all(1)]
    unit = np.cross(mesh[:,1]-mesh[:,0],mesh[:,2]-mesh[:,0])
    unit /= np.maximum(1.e-100, np.linalg.norm(unit,axis=1,keepdims=True))
    face,z,sep = deck(mesh,unit,A)
    require(face is not None,'no start support')
    normal = unit[face]
    origin = np.r_[A[:2],z]
    hint = origin + np.r_[xy,-np.dot(xy,normal[:2])/normal[2]]
    end,ez,esep = deck(mesh,unit,hint)
    require(end is not None,'no end support')
    finish = np.r_[hint[:2],ez]
    initial = endpoint(mesh,unit,origin,YAW,normal)
    terminal = endpoint(mesh,unit,finish,yaw,unit[end])
    # Horizontal east has a unique tangent lift. In this orthonormal frame
    # every yaw footprint is bounded by the same circumscribed circle.
    east = np.array([1.,0.,-normal[0]/normal[2]])
    east /= np.linalg.norm(east)
    basis = np.column_stack((east,np.cross(normal,east),normal))
    local = (mesh-origin)@basis
    offset = (finish-origin)@basis
    floor = (np.abs(local[:,:,2]).max(1) < SLACK) & (unit@normal > .99999)
    # Include the rigid body's full height. Nearby nearly coplanar faces
    # perturb both the contact height and the tilted upper edge.
    close = floor & (((local[:,:,:2].max(1) >= np.minimum(offset[:2],0.)-1.) &
                      (local[:,:,:2].min(1) <= np.maximum(offset[:2],0.)+1.)).all(1))
    require(close.any(),'empty start deck')
    tilt = float(np.arctan2(np.linalg.norm(np.cross(unit[close],normal),axis=1),unit[close]@normal).max())
    height = float(np.max(np.abs(local[close,:,2])))
    pad = height + math.hypot(PIVOT_RADIUS,TOP)*tilt
    r = PIVOT_RADIUS+pad
    area = limits(local,floor,np.r_[np.minimum(0.,offset[:2])-r,SLACK],
                  np.r_[np.maximum(0.,offset[:2])+r,TOP+pad])
    distance = math.hypot(x,y)
    radial = distance-r-TOP*math.hypot(*normal[:2])
    initial_probe = abs(A[2]-z)+(AXLE*abs(normal[1])+(TRACK+TYRE/2)*abs(normal[0]))/normal[2]
    flags = []
    for ok, why in (
        (area['covered'] and area['uncovered_m2']==0., 'incomplete_support'),
        (not area['obstacle_faces'], 'prism_intersection'),
        (abs(offset[2]) < SLACK and unit[end]@normal > .99999,'off_start_deck'),
        (initial_probe < .15 and all(v is None or v>.30 for v in (sep,esep)), 'deck_selection'),
        (not initial['unsupported'] and not terminal['unsupported'], 'tyre_support'),
        (math.acos(normal[2])+tilt < math.radians(20), 'inclination'),
        (radial > 3. and terminal['settled_prism_min_radius_bound_m'] > 3., 'outside_prior_not_proven')):
        if not ok:
            flags.append(why)
    return dict(ok=not flags, flags=flags, start_hint=A.tolist(), spawn_yaw=YAW,
                only_goal_map_xyyaw=list(goal), horizontal_separation_m=distance,
                start=initial, end=terminal, delta_z_m=ez-z,
                start_probe_error_bound_m=initial_probe, next_deck_separation_m=[sep,esep],
                deck_normal=normal.tolist(), area_all_yaw=area,
                tangent_max_height_error_m=height, tangent_max_normal_error_rad=tilt,
                box_extra_m=pad, end_any_heading_min_radius_m=radial,
                end_any_heading_prior_margin_m=radial-3.)


def inspect():
    source = load_mesh(GARAGE)
    primary = qualify(source, GOAL)
    # Real west-side geometry is intentionally retained as a fail case.
    rejected = qualify(source,(-3.6,0.,math.pi))
    require(primary['ok'] and not rejected['ok'] and 'prism_intersection' in rejected['flags'],
            'unexpected native geometry')
    return dict(ok=True, native_triangles=len(source), mesh_sha256=GARAGE_HASH,
                checker_sha256=digest(Path(__file__)), half_extent_m=[FRONT,SIDE,TOP],
                tolerance_m=SLACK, primary=primary, negative_control=rejected,
                scope='Static, padded all-yaw rectangle on the fitted deck and 28 independent tyre '
                      'width probes per endpoint. The west negative control is excluded from execution. '
                      'Only a single map goal may reach the planner. No issued route or arrival is implied.')


if __name__ == '__main__':
    print(json.dumps(inspect(), indent=2, allow_nan=False))
