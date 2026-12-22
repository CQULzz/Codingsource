#!/usr/bin/env python3
"""Offline, one-process reduction of archived simulator readback. No ODE calls."""
from trial import (np, json, math, geometry, sha, save, Path, argparse, FIELDS, HZ, STAGES, NAMES)


def longest(flags):
    edges=np.diff(np.r_[0,flags.astype(int),0])
    return float(np.max(np.flatnonzero(edges<0)-np.flatnonzero(edges>0),initial=0))/HZ


def report(mesh,case,p,file):
    archive=np.load(file,allow_pickle=False)
    assert archive['fields'].tolist()==FIELDS
    a=archive['readback']
    assert a.shape==((5 if case['hold'] else 18)*HZ,100)
    t=a[:,0]
    assert np.allclose(t,np.arange(1,len(t)+1)/HZ,rtol=0,atol=1e-12)
    w=a[:,28:].reshape(len(a),4,18)
    loads=w[:,:,1]
    assert np.all(np.isfinite(a[:,:28])) and np.all(np.isfinite(w[:,:,:8])) and np.all(np.isfinite(w[:,:,10:]))
    assert np.array_equal(np.isfinite(w[:,:,8]),loads>1.) and np.array_equal(np.isfinite(w[:,:,9]),loads>1.)
    assert np.max(abs(np.linalg.norm(a[:,4:8],axis=1)-1))<1e-8
    start,after,end=(t>1.5)&(t<=2),t>2.,t>t[-1]-.5
    drive=a[:,22]>0
    pos=a[:,11:14]
    vel=a[:,14:17]
    direction=case['gear']*case['heading']
    length=abs(case['y1']-case['y0'])
    progress=direction*(pos[:,1]-case['y0'])
    cross=np.flatnonzero(progress>=length)
    drift=np.linalg.norm(pos[:,:2]-[case['x'],case['y0']],axis=1)
    lateral=pos[:,0]-case['x']
    yaw=np.degrees(np.unwrap(a[:,10])-case['heading']*math.pi/2.)
    pitch=np.degrees(a[:,9])
    roll=np.degrees(a[:,8])
    ang=np.linalg.norm(a[:,17:20],axis=1)
    speed=np.linalg.norm(vel,axis=1)
    forward=np.column_stack((np.cos(a[:,10])*np.cos(a[:,9]),np.sin(a[:,10])*np.cos(a[:,9]),-np.sin(a[:,9])))
    along=case['gear']*np.sum(vel*forward,axis=1)
    power=w[:,:,7]*(w[:,:,5]+w[:,:,6])*.5
    braking=after & ~drive & ((np.abs(a[:,20])>1.e-7)|(speed>.01))
    absorbed=np.maximum(0.,-power)
    steady=(np.abs(a[:,20])>.1999)&drive
    def stationary(mask):
        return bool(np.max(speed[mask])<=.01 and np.max(ang[mask])<=.03 and np.all(loads[mask].mean(0)>1.))
    def span(v):
        if not len(v):
            return None
        return [float(v.min()),float(v.max())]
    def per_wheel(mask):
        if not np.any(mask):
            return None
        values=w[mask]
        return dict(samples=int(mask.sum()),mean_normal_N=values[:,:,1].mean(0).tolist(),
            minimum_normal_N=values[:,:,1].min(0).tolist(),
            peak_normal_N=values[:,:,1].max(0).tolist(),
            avg_total_normal_N=float(values[:,:,1].sum(1).mean()),
            mean_torque_Nm=values[:,:,7].mean(0).tolist(),
            peak_abs_torque_Nm=np.abs(values[:,:,7]).max(0).tolist(),
            mean_rate_rad_s=values[:,:,6].mean(0).tolist(),
            mean_target_rad_s=values[:,:,4].mean(0).tolist(),
            mean_motor_power_W=power[mask].mean(0).tolist(),
            absorbed_work_J=(absorbed[mask].sum(0)/HZ).tolist(),
            peak_braking_torque_Nm=np.where(power[mask]<0,abs(values[:,:,7]),0.).max(0).tolist(),
            loaded_abs_slip_p95_m_s=[[float(np.percentile(np.abs(z[np.isfinite(z)]),95))
                if np.isfinite(z).any() else None for z in values[:,:,j].T] for j in (8,9)])
    unloaded=[longest(col<=1.) for col in loads[after].T]
    body_seconds=float(((a[:,25]>1)&(a[:,26]>.001)).sum())/HZ
    objective=dict(settled=stationary(start),start_drift=bool(np.max(drift[t<=2.])<=.02),
        stopped=stationary(end),loaded=bool(np.all((loads[after]>1.).mean(0)>=.95) and max(unloaded)<=.1),
        body=bool(np.max(a[:,26])<.005 and body_seconds<.25),side=bool(np.max(a[:,27])<=1. and np.max(w[:,:,3])<=1.),
        corridor=bool(np.max(np.abs(lateral))<=.10 and np.max(np.abs(yaw))<=15.),
        tilt=bool(np.max(np.abs(roll))<=20. and np.max(np.abs(pitch))<=25.))
    extra={}
    if case['hold']:
        objective['stationary_drift']=bool(drift.max()<=.02 and not drive.any())
    else:
        lo,hi=p['protocol']['core_y'][case['section']]
        entry,exit=(lo,hi) if direction>0 else (hi,lo)
        at=lambda y: np.flatnonzero((pos[:,1]-y)*direction>=0.)
        i,j=at(entry),at(exit)
        core=np.zeros(len(t),bool)
        if len(i) and len(j):
            core[i[0]:j[0]+1]=True
        objective.update(core_speed=bool(core.sum()>1 and drive[core].all() and
            np.all((along[core]>=.18)&(along[core]<=.22))),
            reached=bool(len(cross) and t[cross[0]]<=16.),
            stopped_beyond=bool(np.all((progress[end]>=length)&(progress[end]<=length+.15))),
            no_backslide=bool(np.max(np.maximum.accumulate(progress[after])-progress[after])<=.001))
        extra=dict(core_y_m=[entry,exit],core_time_s=span(t[core]),core_speed_m_s=span(along[core]),
            core_lateral_error_m=span(lateral[core]),core_yaw_error_deg=span(yaw[core]),
            endpoint_first_crossing_s=float(t[cross[0]]) if len(cross) else None,
            overshoot_m=float(progress.max()-length),end_error_m=float(progress[-1]-length),
            max_backslide_m=float(np.max(np.maximum.accumulate(progress[after])-progress[after])),
            core=per_wheel(core),cruise=per_wheel(steady),braking=per_wheel(braking))
    geom=None
    if case['section']!='flat':
        trace=[dict(t=r[0],x=r[1],y=r[2],z=r[3],roll=r[8],pitch=r[9],yaw=r[10],
                    wheel_centres=wheel[:,10:13],wheel_axes=wheel[:,13:16]) for r,wheel in zip(a,w)]
        geom=geometry.audit(mesh,case,trace)
    return dict(case=case,raw_sha256=sha(file),ticks=len(t),criteria=objective,
        dynamics_passed=all(objective.values()),unmet=[k for k,v in objective.items() if not v],
        geometry_passed=geom['ok'] if geom else None,geometry=geom,
        after_settlement_foot_xyz=pos[2*HZ-1].tolist(),end_foot_xyz=pos[-1].tolist(),
        delta_xyz_after_settlement=(pos[-1]-pos[2*HZ-1]).tolist(),
        net_progress_m=float(progress[-1]),end_velocity_m_s=float(speed[-1]),
        peak_settling_drift_xy_m=float(drift[t<=2.].max()),
        peak_abs_lateral_m=float(abs(lateral).max()),peak_abs_yaw_deg=float(abs(yaw).max()),
        peak_abs_torque_Nm=float(abs(w[:,:,7]).max()),peak_wheel_speed_rad_s=float(abs(w[:,:,6]).max()),
        peak_tyre_depth_m=float(w[:,:,2].max()),peak_chassis_depth_m=float(a[:,26].max()),
        loaded_chassis_contact_s=body_seconds,peak_steep_load_N=float(max(a[:,27].max(),w[:,:,3].max())),
        min_loaded_fraction=float((loads[after]>1.).mean(0).min()),max_unloaded_s=unloaded,
        pitch_deg_after_settle=span(pitch[after]),roll_deg_after_settle=span(roll[after]),
        settled=per_wheel(start),rest=per_wheel(end),**extra)


def main(folder,stage):
    p=json.loads((folder/'protocol.json').read_bytes())
    closed=json.loads((folder/(stage+'_closed.json')).read_bytes())
    assert closed['threads']==1 and closed['protocol_sha256']==sha(folder/'protocol.json')
    assert all(sha(folder/k)==h for k,h in closed['raw_sha256'].items())
    mesh=geometry.load_mesh(geometry.GARAGE)
    records=[]
    for case in p['cases'][stage]:
        row=report(mesh,case,p,folder/(case['name']+'.npz'))
        records.append(row)
        print(case['name'],row['dynamics_passed'],row['geometry_passed'],row['unmet'],
              row.get('core_speed_m_s'),row['net_progress_m'],row['peak_abs_lateral_m'],flush=True)
    save(folder/(stage+'_verified.json'),dict(all_passed=all(row['dynamics_passed'] and
        row['geometry_passed'] is not False for row in records),records=records,
        protocol_sha256=closed['protocol_sha256'],reviewer_sha256=sha(Path(__file__)),
        scope='One deterministic rigid-body trial per cell. Separate geometry and contact verdicts. '
              'Per-wheel order FL FR RL RR. Wheel point slip is signed load-weighted mean across '
              'loaded contacts, summarized as p95 of absolute values over time, longitudinal then axial. '
              'Power uses hinge feedback projected on the pre-step axle and average wheel rate. '
              'Braking window follows drive while decelerating or above rest speed. '
              'Negative shaft power is energy absorption. Holding torque is separate.'))

    legacy=folder/(stage+'_review.json')
    if not legacy.exists():
        # Keep the original frozen driver interface for fresh studies.
        verified=folder/(stage+'_verified.json')
        with legacy.open('xb') as stream:
            stream.write(verified.read_bytes())

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('folder',type=Path)
    cli.add_argument('stage',choices=STAGES)
    args=cli.parse_args()
    main(args.folder,args.stage)
