#!/usr/bin/env python3
"""Post-run checks. No loading the ODE library, no ROS, and no path edits."""
from turn_trial import (np,math,json,sha,save,geometry,HERE,ORIGINAL,ORDER,SETTLE,HOLD,BUDGET,
                         BLOCK,FIELDS,HZ,Path,derive,argparse,checked_source)
from review import longest
import turn_geometry

LIMIT=.10
ANGLE=math.radians(5)
PROTOCOL='efaf599eea8811131086d3a01df147a5929420504bea15a1fd186cda83bcd2f3'


def bound(v,b):
    return min(max(v,-b),b)


def interval(v):
    return [float(np.min(v)),float(np.max(v))]


def original():
    # Independent path-next verification. This archive is only opened after the two policies have run.
    motion=[json.loads(x) for x in (ORIGINAL/'trajectory.jsonl').read_bytes().splitlines()]
    messages=[json.loads(x) for x in (ORIGINAL/'navigation.jsonl').read_bytes().splitlines()]
    paths=[x for x in messages if x['topic']=='path']
    replay=[]
    for a,b,p in zip(motion,motion[1:],paths):
        x,y,yaw=a['odom_xyyaw']
        dx,dy=p['next_xy'][0]-x,p['next_xy'][1]-y
        length=math.hypot(dx,dy)
        cosine=math.cos(a['pitch'])
        if length>1.e-5:
            bearing=math.atan2(dy,dx)
            reverse=math.cos(p['next_yaw']-bearing)<0
            err=math.remainder(bearing-yaw+(math.pi if reverse else 0.),math.tau)
            assert abs(err)<1.e-6 and not reverse
            expected=(min(.6*cosine*.1,length)/cosine,0.)
        else:
            err=math.remainder(p['next_yaw']-yaw,math.tau)
            assert abs(err)>=1.e-6
            expected=(0.,bound(err,.12))
        replay.append([abs(expected[0]-b['signed_m']),abs(expected[1]-b['turn_rad'])])
    assert len(replay)==94 and np.max(replay)<1.e-12
    return motion,dict(matches=len(replay),max_abs_distance_yaw_error=np.max(replay,axis=0).tolist())


def verify_control(a,w,log,commands,policy,spawn,cfg):
    # Reconstruct requests independently from one input increment and the preceding solved tick.
    tx=ty=0.
    yaw=math.pi/2
    linear=angular=0.
    previously_finished=True
    used=0
    ended=[]
    guard=None
    request_error=wheel_error=slew_error=0.
    blocks=log['log']
    assert len(a)==BLOCK*len(blocks) and SETTLE+HOLD<len(blocks)<=SETTLE+HOLD+BUDGET
    for i,b in enumerate(blocks):
        j,k=i*BLOCK,(i+1)*BLOCK
        assert b['block']==i+1 and b['feedback_tick']==j
        stage='settle' if i<SETTLE else ('drive' if i<len(blocks)-HOLD else 'brake')
        assert stage==b['stage'] and np.all(a[j:k,22]==int(stage=='drive'))
        assert np.all(a[j:k,23]==int(used==94))
        assert max(w[j:k,:,3].max(),a[j:k,27].max())<=1. and a[j:k,26].max()<.005
        assert np.max(abs(a[j:k,8]))<=math.radians(20) and np.max(abs(a[j:k,9]))<=math.radians(25)
        assert np.linalg.norm(a[j:k,11:13]-spawn,axis=1).max()<=6.
        if stage=='drive':
            assert b['version']==used+1 and not guard
            d,theta=(commands[used][key] for key in ('signed_m','turn_rad'))
            if previously_finished:
                yaw+=theta
                tx+=math.cos(yaw)*d*math.cos(a[j-1,9])
                ty+=math.sin(yaw)*d*math.cos(a[j-1,9])
            assert [tx,ty,yaw]==b['reference_xy_yaw']
            def error(idx):
                x,y=a[idx,11:13]-spawn
                c,s=math.cos(yaw),math.sin(yaw)
                return (c*(tx-x)+s*(ty-y),-s*(tx-x)+c*(ty-y),math.remainder(yaw-a[idx,10],math.tau))
            longitudinal,left,turn=error(j-1)
            after=error(k-1)
            assert np.max(abs(np.array(after)-b['error_after']))<1.e-12
            if policy=='clock':
                u,r=d*10.,theta*10.
                done=True
            else:
                u=0. if theta else max(0.,bound(3.*longitudinal,.2))
                r=bound(2.5*turn+(0. if theta else 2.*left),.35)
                done=abs(after[2])<=.015 if theta else after[0]<=.008
                if math.hypot(*after[:2])>.5:
                    guard=dict(authorized_v=used+1,observed_v=used+2,t_s=float(a[k-1,0]),
                        reference_distance_m=math.hypot(*after[:2]),archive_xy_available_only_offline=True)
            assert done==b['finished']
            previously_finished=done
            if done:
                used+=1
                ended.append(k-1)
        else:
            u=r=0.
            assert b['version'] is None and not b['finished']
        request_error=max(request_error,abs(u-b['requested_v']),abs(r-b['requested_w']))
        u,r=bound(u,.5),bound(r,.5)
        for tick in range(j,k):
            linear+=bound(u-linear,.5/HZ)
            angular+=bound(r-angular,1./HZ)
            slew_error=max(slew_error,abs(linear-a[tick,20]),abs(angular-a[tick,21]))
    assert used==log['command_ends'] and (log['stop_reason']=='reference_deviation' if guard
        else (used==94 and log['stop_reason']=='all_issued'))
    targets=np.array([(a[:,20]-a[:,21]*cfg[8+q*10+5])/cfg[8+q*10+7] for q in range(4)]).T
    wheel_error=float(np.max(abs(w[:,:,4]-np.clip(targets,-cfg[50],cfg[50]))))
    assert max(request_error,wheel_error,slew_error)<1.e-12
    assert np.max(abs(w[:,:,7]))<=cfg[49]+1e-5
    return ended,dict(blocks=len(blocks),request_error=float(request_error),slew_error=float(slew_error),
        wheel_target_error_rad_s=wheel_error,guard=guard,matched_command_ends=used,
        applied_limits_check=True,all_feedback_indices_checked=True)


def review_one(folder,p,name,motion,commands,mesh,cfg):
    file=folder/(name+'.npz')
    path=folder/(name+'.json')
    log=json.loads(path.read_bytes())
    assert log['threads']==1 and log['nice']>=10 and log['name']==name
    assert log['protocol_sha256']==sha(folder/'protocol.json') and log['raw_sha256']==sha(file)
    archive=np.load(file,allow_pickle=False)
    assert archive['fields'].tolist()==FIELDS and archive['initial'].tolist()==p['initial_xyz_wxyz']
    a=archive['readback']
    assert a.shape[1]==100 and np.max(abs(a[:,0]-np.arange(1,len(a)+1)/HZ))<1.e-11
    w=a[:,28:].reshape(-1,4,18)
    assert np.isfinite(a[:,:28]).all() and np.isfinite(w[:,:,:8]).all() and np.isfinite(w[:,:,10:]).all()
    assert np.all(np.isfinite(w[:,:,8:10])==(w[:,:,1:2]>1.))
    assert np.max(abs(np.linalg.norm(a[:,4:8],axis=1)-1.))<1.e-8
    spawn=np.array(p['initial_xyz_wxyz'][:2])
    material,policy=name.split('_')
    ends,control=verify_control(a,w,log,commands,policy,spawn,cfg)
    delta=np.linalg.norm(np.diff(a[:,11:14],axis=0),axis=1)
    # A wheel axis is not a collision normal. Preserve both, use actual axes for the solid.
    trace=[dict(t=r[0],x=r[1],y=r[2],z=r[3],roll=r[8],pitch=r[9],yaw=r[10],
                wheel_centres=wheel[:,10:13],wheel_axes=wheel[:,13:16]) for r,wheel in zip(a,w)]
    geom=turn_geometry.audit(mesh,trace)
    pos=a[:,11:14]
    vel=a[:,14:17]
    speed=np.linalg.norm(vel,axis=1)
    spin=np.linalg.norm(a[:,17:20],axis=1)
    loads=w[:,:,1]
    t=a[:,0]
    active=t>2.
    drive=a[:,22]>0
    settle=(t>1.5)&(t<=2.)
    stop=t>t[-1]-.5
    parking=np.arange(len(a))>=len(a)-2*HZ-1
    drive_end=int(np.flatnonzero(drive)[-1])
    low=[longest(col<=1.) for col in loads[active].T]
    fraction=(loads[active]>1.).mean(0)
    drift=np.linalg.norm(pos[parking,:2]-pos[parking,:2][0],axis=1)
    body_contact_s=float(np.count_nonzero((a[:,25]>1.)&(a[:,26]>.001)))/HZ
    def stationary(mask):
        return bool(np.max(speed[mask])<=.01 and np.max(spin[mask])<=.03 and np.all(loads[mask].mean(0)>1.))
    contact=dict(settled=stationary(settle),start_drift=bool(np.linalg.norm(pos[~active,:2]-spawn,axis=1).max()<=.02),
        stopped=stationary(stop),loaded=bool(fraction.min()>=.95 and max(low)<=.10),
        chassis=bool(np.max(a[:,26])<.005 and body_contact_s<.25),
        steep=bool(max(a[:,27].max(),w[:,:,3].max())<=1.),
        tilt=bool(np.max(abs(a[:,8]))<=math.radians(20) and np.max(abs(a[:,9]))<=math.radians(25)))
    power=w[:,:,7]*(w[:,:,5]+w[:,:,6])*.5
    def stats(mask):
        ww=w[mask]
        rv=a[mask]
        return dict(t_s=interval(rv[:,0]),mean_wheel_load_N=ww[:,:,1].mean(0).tolist(),
            load_min_N=ww[:,:,1].min(0).tolist(),mean_total_normal_N=float(ww[:,:,1].sum(1).mean()),
            mean_load_contact_count=ww[:,:,0].mean(0).tolist(),peak_abs_torque_Nm=abs(ww[:,:,7]).max(0).tolist(),
            longitudinal_abs_p95_m_s=np.nanpercentile(abs(ww[:,:,8]),95,axis=0).tolist(),
            axial_abs_p95_m_s=np.nanpercentile(abs(ww[:,:,9]),95,axis=0).tolist(),
            mean_rate_rad_s=ww[:,:,6].mean(0).tolist(),mean_target_rad_s=ww[:,:,4].mean(0).tolist(),
            body_speed_m_s=interval(speed[mask]),angular_speed_rad_s=interval(spin[mask]),
            absorbed_shaft_work_J=(np.maximum(0.,-power[mask]).sum(0)/HZ).tolist(),
            input_shaft_work_J=(np.maximum(0.,power[mask]).sum(0)/HZ).tolist())
    matched=[]
    for v,k in enumerate(ends,1):
        ref=motion[v]
        xy=math.dist(pos[k,:2],[ref['x'],ref['y']])
        dyaw=abs(math.remainder(ref['yaw']-a[k,10],math.tau))
        matched.append(dict(authorized_v=v,observed_v=v+1,action='pivot' if ref['turn_rad'] else 'forward',
            t_s=float(t[k]),elapsed_command_s=float(t[k]-2.),old_elapsed_s=v*.1,xy_error_m=xy,
            abs_yaw_error_deg=math.degrees(dyaw),height_error_m=float(pos[k,2]-ref['z']),
            foot_xyz_m=pos[k].tolist(),yaw_deg=math.degrees(a[k,10]),over_xy=xy>LIMIT,over_yaw=dyaw>ANGLE))
    first=lambda key:next((r for r in matched if r[key]),None)
    terminal_xy=math.dist(pos[-1,:2],[motion[-1]['x'],motion[-1]['y']])
    terminal_yaw=abs(math.remainder(motion[-1]['yaw']-a[-1,10],math.tau))
    tracking=dict(no_guard_or_timeout=log['stop_reason']=='all_issued',all_commands=len(ends)==94,
        matched_xy=first('over_xy') is None,matched_yaw=first('over_yaw') is None,
        goal_xy=terminal_xy<=LIMIT,goal_yaw=terminal_yaw<=ANGLE,park_drift=bool(drift.max()<=.02))
    result=dict(name=name,material=material,policy=policy,raw_sha256=sha(file),log_sha256=sha(path),
        ticks=len(a),control=control,reason=log['stop_reason'],geometry=geom,tracking=tracking,
        contact=contact,tracking_passed=all(tracking.values()),contact_passed=all(contact.values()),
        geometry_passed=geom['ok'],combined_passed=bool(all(tracking.values()) and all(contact.values()) and geom['ok']),
        failed_tracking=[k for k,v in tracking.items() if not v],failed_contact=[k for k,v in contact.items() if not v],
        first_matched_xy_violation=first('over_xy'),first_matched_yaw_violation=first('over_yaw'),
        max_matched_xy_m=max((v['xy_error_m'] for v in matched),default=None),
        max_matched_yaw_deg=max((v['abs_yaw_error_deg'] for v in matched),default=None),
        final_xy_m=terminal_xy,final_yaw_deg=math.degrees(terminal_yaw),
        old_pose_numeric_only=bool(terminal_xy<1.e-5 and terminal_yaw<1.e-5),
        old_navigation_receipt=None,final_foot_xyz_m=pos[-1].tolist(),drive_end_foot_xyz_m=pos[drive_end].tolist(),
        drive_duration_s=float(t[drive_end]-2.),duration_s=float(t[-1]),
        drive_end_yaw_deg=math.degrees(a[drive_end,10]),total_travel_after_settle_m=float(delta[2*HZ-1:].sum()),
        net_yaw_deg=float(np.degrees(np.unwrap(a[2*HZ-1:,10])[-1]-a[2*HZ-1,10])),
        pitch_deg=interval(np.degrees(a[active,9])),roll_deg=interval(np.degrees(a[active,8])),
        travel_after_zero_request_xy_m=float(np.linalg.norm(pos[-1,:2]-pos[drive_end,:2])),
        last_2s_max_drift_m=float(drift.max()),last_2s_delta_xyz_m=(pos[-1]-pos[parking][0]).tolist(),
        body_loaded_s=body_contact_s,max_chassis_depth_m=float(a[:,26].max()),
        peak_steep_load_N=float(max(a[:,27].max(),w[:,:,3].max())),
        min_wheel_loaded_fraction=float(fraction.min()),wheel_loaded_fraction=fraction.tolist(),
        longest_low_load_s=low,peak_depth_wheel_m=w[:,:,2].max(0).tolist(),
        peak_abs_wheel_torque_Nm=float(abs(w[:,:,7]).max()),peak_abs_wheel_rate_rad_s=float(abs(w[:,:,6]).max()),
        peak_abs_applied_v_w=np.max(abs(a[:,20:22]),axis=0).tolist(),settle=stats(settle),drive=stats(drive),
        braking=stats(t>t[drive_end]),rest=stats(stop),matched=matched)
    return result


def audit(folder):
    p=json.loads((folder/'protocol.json').read_bytes())
    assert sha(folder/'protocol.json')==PROTOCOL and sha(folder/'commands.json')==p['commands_sha256']
    assert all(sha(Path(path))==h for path,h in p['source_sha256'].items())
    assert all((folder/(name+'.json')).exists() for name in ORDER)
    commands=json.loads((folder/'commands.json').read_bytes())
    assert commands==derive()
    motion,prior=original()
    cfg,_=checked_source()
    mesh=geometry.load_mesh(geometry.GARAGE)
    results=[]
    for name in ORDER:
        r=review_one(folder,p,name,motion,commands,mesh,cfg)
        results.append(r)
        print(name,r['reason'],r['control']['matched_command_ends'],r['failed_tracking'],r['failed_contact'],
            r['geometry']['status'],r['max_matched_xy_m'],r['max_matched_yaw_deg'],r['final_xy_m'],r['final_yaw_deg'],flush=True)
    return dict(protocol_sha256=PROTOCOL,reviewer_sha256=sha(Path(__file__)),original_crosscheck=prior,
        command_sha256=p['commands_sha256'],input_sha256=p['input_files'],results=results,
        pass_counts={key:sum(r[key] for r in results) for key in
            ('tracking_passed','contact_passed','geometry_passed','combined_passed','old_pose_numeric_only')},
        scope='Predeclared reference tracking and physical model checks only, no live planning or new HT. '
          'matched compares each finished increment to the next archived pose. clock shares the old request '
          'timing while follow has variable timing. An incomplete suffix has no matched samples. '
          'All final errors compare against the fixed original terminal pose even if aborted. '
          'Rest is the last half second, brake starts at zero request before speed slew. '
          'Travel is integrated from the footprint at 240 Hz. Drift is the maximum distance from the '
          'start of the last two seconds. Wheel order FL FR RL RR. Solver feedback is not tire calibration.')


if __name__=='__main__':
    if not __debug__:
        raise ValueError('assertions required')
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    save(args.out,audit(args.folder))
