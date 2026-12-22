#!/usr/bin/env python3
"""Offline DAE contact and bank measurements for an observed Garage trajectory."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from audit_direction import load
from audit_navigation import require
from audit_pose import GARAGE, GARAGE_HASH, load_mesh, rotation
from check_protocol import digest
from qualify import AXLE, TRACK, TYRE, SLACK, intersections
from qualify_directions import deck
from qualify_turn import orientation


def measure(root):
    outcome, poses, stamps, rows, _, hashes = load(root)
    source = load_mesh(GARAGE)
    lo = poses[:,:2].min(0)-1.5
    hi = poses[:,:2].max(0)+1.5
    mesh = source[((source[:,:,:2].max(1) >= lo) & (source[:,:,:2].min(1) <= hi)).all(1)]
    unit = np.cross(mesh[:,1]-mesh[:,0],mesh[:,2]-mesh[:,0])
    unit /= np.maximum(1.e-100,np.linalg.norm(unit,axis=1,keepdims=True))
    probes = np.array([[a,w+d,0.] for a in (-AXLE,AXLE) for w in (-TRACK,TRACK)
                       for d in np.linspace(-TYRE/2,TYRE/2,7)])
    detail = []
    for v,(t,p,r) in enumerate(zip(stamps,poses,rows,strict=True),1):
        face, z, sep = deck(mesh,unit,p[:3])
        require(face is not None and (sep is None or sep > .30),'ambiguous deck')
        normal = unit[face]
        rot = rotation(p)
        samples = probes@rot.T + p[:3]
        heights = intersections(mesh,samples[:,:2])
        heights[np.abs(heights-samples[:,2:3]) > .15] = -np.inf
        ids = heights.argmax(axis=1)
        errors = np.abs(heights.max(axis=1)-samples[:,2])
        bad = ~np.isfinite(errors) | (errors >= SLACK) | (unit[ids]@normal <= .99999)
        valid = errors[np.isfinite(errors)]
        expected = orientation(normal,p[5])
        normal_angle = math.atan2(np.linalg.norm(np.cross(rot[:,2],normal)),rot[:,2]@normal)
        delta = p[:3]-poses[v-2,:3] if v>1 else np.zeros(3)
        travel = math.hypot(*delta[:2])
        role = 'pivot' if r['turn_rad'] else 'hold'
        if r['signed_m']:
            # Compare the measured horizontal vector with the native gradient.
            # These labels are only descriptive. Diagonal travel stays separate.
            uphill = -normal[:2]
            c = np.dot(delta[:2],uphill)
            s = delta[0]*uphill[1]-delta[1]*uphill[0]
            bearing = abs(math.degrees(math.atan2(s,c)))
            role = ('level' if np.linalg.norm(uphill)<1.e-8 else 'cross' if abs(bearing-90.)<=15.
                    else 'down' if bearing>=165. else 'up' if bearing<=15. else 'oblique')
        detail.append(dict(version=v,stamp_ns=t,xyz_m=p[:3].tolist(),rpy_deg=np.degrees(p[3:]).tolist(),
                           native_z_m=z,native_roll_pitch_deg=np.degrees(expected).tolist(),
                           native_normal=normal.tolist(),normal_error_deg=math.degrees(normal_angle),
                           vertical_error_m=abs(z-float(p[2])),bad_width_probes=int(bad.sum()),
                           max_width_error_m=float(valid.max()) if valid.size else None,
                           arriving_motion=role,dxdy_m=travel,dz_m=float(delta[2])))
    legs=[]
    for row in detail[1:]:
        kind = row['arriving_motion']
        if not legs or legs[-1]['kind']!=kind:
            legs.append(dict(kind=kind,from_v=row['version']-1,to_v=row['version'],xy_m=0.,dz_m=0.))
        legs[-1]['to_v']=row['version']
        legs[-1]['xy_m']+=row['dxdy_m']
        legs[-1]['dz_m']+=row['dz_m']
    transitions = [(d['from_v'],c['to_v']) for d in legs for c in legs
                   if d['kind']=='down' and c['kind']=='cross' and d['to_v']<=c['from_v']]
    bad = sum(r['bad_width_probes'] for r in detail)
    worst = max(r['vertical_error_m'] for r in detail)
    tilt = max(r['normal_error_deg'] for r in detail)
    sweep = json.loads((root/'sweep.json').read_bytes())
    return dict(run=root.name,frames=len(rows),passed_native_geometry=bool(
                outcome['sweep_ok'] and not bad and worst<SLACK and math.cos(math.radians(tilt))>.99999),
                native_mesh_sha256=GARAGE_HASH,hashes=hashes,checker_sha256=digest(Path(__file__)),
                ground=sweep['ground'],envelope=sweep['envelope'],width_probes=len(rows)*len(probes),
                unsupported_width_probes=bad,peak_normal_error_deg=tilt,peak_z_error_m=worst,
                first_down_then_cross=transitions[0] if transitions else None,
                measured_legs=legs,detail=detail,
                scope='Independent DAE check at each observed 100 ms sample, with 7 positions across '
                      'each of 4 tyres. The separate swept envelope uses interpolation. Motion labels '
                      'use actual displacement within 15 degrees of the native downhill, uphill or '
                      'cross-grade direction. No waypoint, command or predicted score is supplied.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    report=measure(parser.parse_args().run)
    print(json.dumps(report,indent=2,allow_nan=False))
    raise SystemExit(0 if report['passed_native_geometry'] else 1)
