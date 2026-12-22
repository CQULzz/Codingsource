"""Sensor-only fixed-input local-plane audit. Optional archived HT is comparison data only."""
import argparse
import json
from pathlib import Path
from contextlib import closing
import sqlite3
from hashlib import sha256

import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from rclpy.serialization import deserialize_message
from .bag import xyz, matrix, time_ns
from .messages import origins, grid
from .runtime import RAW, WEIGHTS


def samples(db):
    """No ROS initialization or middleware. Open only after recorder finalization."""
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as conn:
        names = {row[0] for row in conn.execute('SELECT name FROM topics')}
        if not {'/scout/points','/scout/odom'} <= names:
            raise ValueError('Need map-frame /scout/points and /scout/odom')
        if '/scout/ht' in names:
            from .compare import synchronized
            yield from synchronized(db)
            return
        sql = """SELECT topics.name,messages.data FROM messages
                 JOIN topics ON messages.topic_id=topics.id
                 WHERE topics.name IN ('/scout/odom','/scout/points')
                 ORDER BY messages.timestamp,messages.id"""
        incoming, last = {}, None
        for name, data in conn.execute(sql):
            key = name.split('/')[-1]
            msg = deserialize_message(data, Odometry if key=='odom' else PointCloud2)
            ns = time_ns(msg)
            batch = incoming.setdefault(ns,{})
            if key in batch or (last is not None and ns <= last):
                raise ValueError(f'Unordered or duplicate raw input at {ns}')
            batch[key] = msg
            if len(batch)==2:
                if last is not None and ns-last != 100000000:
                    raise ValueError(f'Missing feedback before {ns}')
                last = ns
                yield ns, incoming.pop(ns)
        if last is None or incoming:
            raise ValueError('No paired scans, or unmatched raw inputs')


def directional_summary(packet, scored):
    """At the same front cell, compare the two nearest uphill/downhill score bins."""
    sx, sy = packet['slope_x'], packet['slope_y']
    selected = scored & (np.hypot(sx,sy) >= np.tan(np.radians(2.)))
    i, j = np.nonzero(selected)
    if not len(i):
        return dict(grade_cells=0)
    up = np.floor(np.arctan2(sy[i,j],sx[i,j])*(4/np.pi)+.5).astype(int)%8
    a, b = packet['s'][up,i,j], packet['s'][(up+4)%8,i,j]
    return dict(grade_cells=len(i), uphill_mean=float(a.mean()), downhill_mean=float(b.mean()),
                uphill_bins=np.bincount(up,minlength=8).tolist(),
                uphill_minus_downhill=float((a-b).mean()),
                abs_difference_p95=float(np.percentile(np.abs(a-b),95)),
                opposite_gate_decisions={str(g):int(np.count_nonzero((a>=g)!=(b>=g)))
                                         for g in (.50,.65)})


def inspect_cell(q, packet, base, pipe, scan):
    """Read back a nominated world cell and its contributing beams after GPU inference."""
    i,j = [120+round(c/.04)-v for c,v in zip(packet['xy'],q)]
    if not (0<=i<241 and 0<=j<241):
        return None
    mapper = pipe.mapper
    row,col = 146-(i+25-145),146-(j+25-145)
    finite = lambda v: float(v) if np.isfinite(v) else None
    record = {k:bool(packet[k][i,j]) for k in ('me','v','hard','ob','fresh','plane_valid')}
    record.update({k:finite(packet[k][i,j]) for k in ('h','slope_x','slope_y','residual')})
    record.update(world_cell=q,variance=finite(float(mapper.elevation_map[1,row,col])),
                  last_seen_s=finite(float(mapper.observation_stamps[0,row,col])),
                  candidates=int(mapper.new_map[4,row,col]), accepted=int(mapper.new_map[2,row,col]))
    pos = np.asarray(q)*.04
    axis = base[:3,2]
    tangent = base[2,3]-axis[:2]@(pos-base[:2,3])/axis[2]
    record['tangent_z']=float(tangent)
    xyz = mapper.deterministic_fusion.audit121[0]
    _,noise,_,flags,_ = mapper.deterministic_fusion.audit120
    selected = (xyz[:,0]==q[0]) & (xyz[:,1]==q[1])
    record['beams']=[]
    if record['plane_valid'] and record['h'] is not None:
        slope = np.array([record['slope_x'],record['slope_y']])
        normalizer = np.sqrt(1+slope@slope)
        z0 = record['h']-record['residual']*normalizer
        record['predicted_z']=float(z0)
    for index in np.flatnonzero(selected.get()):
        point=scan[index].astype(float)
        obs=dict(xyz=point.tolist(),fusion_flags=int(flags[index]),noise_variance=float(noise[index]),
                 tangent_distance_m=float((point-base[:3,3])@axis))
        if 'predicted_z' in record:
            obs['fit_distance_m']=float((point[2]-z0-slope@(point[:2]-pos))/normalizer)
        record['beams'].append(obs)
    return record


def compare_registration(packet, reference, shift_z):
    """Compare the same rays under a changed vertical coordinate datum."""
    with np.load(reference) as previous:
        if previous['ns'] != packet['ns'] or not np.array_equal(previous['xy'],packet['xy']):
            raise ValueError('Timestamp or horizontal registration mismatch')
        result = {k:int(np.count_nonzero(previous[k]!=packet[k]))
                  for k in ('me','v','ob','hard','fresh','plane_valid')}
        scored = previous['me'] & packet['me'] & previous['v'] & packet['v']
        a, b = previous['s'][:,scored], packet['s'][:,scored]
        for g in (.50,.65):
            result[f'flips_{g}'] = int(np.count_nonzero((a>=g)!=(b>=g)))
        result['common_scores'] = int(a.size)
        result['max_score_delta'] = float(np.max(np.abs(a-b),initial=0.))
        h = packet['h'].astype(float)-shift_z-previous['h']
        result['height_validity'] = int(np.count_nonzero(np.isfinite(previous['h'])!=np.isfinite(packet['h'])))
        result['max_height_delta_m'] = float(np.nanmax(np.abs(h)))
        return result


def audit(db, export=None, probe=None, shift_z=0., reference=None):
    from .gpu import Pipeline
    if export is not None:
        export.mkdir(parents=True,exist_ok=False)
    pipe = Pipeline(RAW, WEIGHTS, simulation=True, terrain_profile='local_plane')
    if not np.isfinite(shift_z):
        raise ValueError('Finite vertical coordinate shift required')
    print(json.dumps(dict(protocol='local_plane_sensor_replay',db=str(db),shift_z=shift_z,
                          reference=str(reference) if reference else None,**pipe.info)),flush=True)
    for n,(ns,batch) in enumerate(samples(db),1):
        if (batch['points'].header.frame_id != 'map' or batch['odom'].header.frame_id != 'map'
                or batch['odom'].child_frame_id != 'base_footprint'):
            raise ValueError('Require registered map endpoints and base_footprint feedback')
        pose = batch['odom'].pose.pose
        base = matrix(pose.orientation,pose.position)
        msg = batch['points']
        scan = xyz(msg)
        optics = origins(msg)
        if shift_z:
            # Change the frame of all three inputs, preserving the original
            # PointCloud2 binary32 precision. Never edit the underlying bag.
            scan[:,2] += shift_z
            optics[:,2] += shift_z
            base[2,3] += shift_z
        packet,_,metrics = pipe.step(ns,scan,base,origins=optics)
        if reference is not None:
            metrics['datum_difference'] = compare_registration(packet,reference/f'frame_{n:04}.npz',shift_z)
        if probe is not None:
            metrics['probe'] = inspect_cell(probe,packet,base,pipe,scan)
        ros = grid(msg.header,packet)
        layers = {k:np.asarray(a.data).reshape(241,241).T for k,a in zip(ros.layers,ros.data)}
        if 'ht' in batch:
            archive = batch['ht']
            if (abs(archive.info.pose.position.x-packet['xy'][0])>1e-6 or
                    abs(archive.info.pose.position.y-packet['xy'][1])>1e-6):
                raise ValueError('Unregistered archived HT crop')
            archived = {k:np.asarray(a.data).reshape(241,241).T for k,a in zip(archive.layers,archive.data)}
        direct, valid = packet['me'], packet['plane_valid']
        scored = direct & packet['v']
        if (np.any(direct & ~valid) or np.any(direct & packet['ob']) or
                np.any(packet['hard'] & ~packet['ob']) or
                np.any(np.abs(packet['residual'][direct]) > .020001) or
                not np.all(np.isfinite([layers['s'+str(i)] for i in range(8)]) == scored[None])):
            raise RuntimeError('Invalid published support, score or obstacle masks')
        for key in ('slope_x','slope_y','residual','plane_valid'):
            if not np.array_equal(layers[key],packet[key],equal_nan=True):
                raise RuntimeError('Diagnostic layer transport failed: '+key)
        gradient = np.hypot(packet['slope_x'][direct],packet['slope_y'][direct])
        if export is not None:
            np.savez_compressed(export/f'frame_{n:04}.npz', **packet, base=base)
        metrics.update(frame=n,sha256=sha256(msg.data).hexdigest(), layers=len(layers),
                       pose_xyz=base[:3,3].tolist(),
                       plane_gradient_median=[float(np.median(packet[k][direct])) for k in ('slope_x','slope_y')],
                       total_cells=direct.size, height_available=int(np.isfinite(packet['h']).sum()),
                       slope_median_deg=float(np.degrees(np.arctan(np.median(gradient)))),
                       slope_p95_deg=float(np.degrees(np.arctan(np.percentile(gradient,95)))),
                       abs_residual_p95_m=float(np.percentile(np.abs(packet['residual'][direct]),95)),
                       unmeasured_height=int((~np.isfinite(packet['h'])).sum()),
                       height_without_plane=int((np.isfinite(packet['h']) & ~valid).sum()),
                       valid_plane_no_ground=int((np.isfinite(packet['h']) & valid & ~direct).sum()),
                       direct_no_score=int((direct & ~scored).sum()),
                       directional=directional_summary(packet, scored))
        if 'ht' in batch:
            metrics.update(archive_hard_not_vetoed=int((archived['hard'].astype(bool)&~packet['ob']).sum()),
                       archive_hard_measured=int((archived['hard'].astype(bool)&direct).sum()),
                       archive_measured_no_longer_direct=int((archived['me'].astype(bool)&~direct).sum()))
        for x,y in (((41,75),(41,92)) if 'ht' in batch else ()):
            a,b = [120+round(float(u)/.04)-v for u,v in zip(packet['xy'],(x,y))]
            if 0<=a<241 and 0<=b<241:
                metrics[f'cell_{x}_{y}'] = {k:bool(packet[k][a,b]) for k in ('me','hard','ob','plane_valid','v')}
        print(json.dumps(metrics,allow_nan=False),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('db',type=Path)
    parser.add_argument('--export',type=Path,help='New directory for measured frame NPZs, use an absolute path')
    parser.add_argument('--probe',nargs=2,type=int,metavar=('I','J'))
    parser.add_argument('--shift-z',type=float,default=0.,help='Translate pose, beams and origins by this many metres')
    parser.add_argument('--reference',type=Path,help='Exported unshifted frames for datum sensitivity checks')
    args = parser.parse_args()
    audit(args.db,args.export,args.probe,args.shift_z,args.reference)
