#!/usr/bin/env python3
"""Post-hoc decomposition in the historical tangent frame. No simulation or HT inputs."""
from trial import np,json,math,Path,sha,save,argparse,E,HZ
from itertools import groupby


def segment(a, wheel, logs, ref):
    v0,v1=logs[0]['version'],logs[-1]['version']
    i=logs[0]['feedback_tick']-1
    j=logs[-1]['feedback_tick']+23
    idx=slice(i+1,j+1)
    kind='pivot' if ref[v0]['turn_rad'] else 'forward'
    # Exact archived heading at the end of this segment, including for the fixed pivot anchor.
    before,after=ref[v0-1],ref[v1]
    angle=after['yaw']
    old_xy=lambda r:np.array([r['x'],r['y']])
    tangent=np.array([math.cos(angle),math.sin(angle)])
    basis=np.stack([tangent,[-tangent[1],tangent[0]]],axis=1)
    measured=a[j,11:13]-a[i,11:13]
    reference=old_xy(after)-old_xy(before)
    cmd=[r for r in logs if r['finished']]
    yaw=np.unwrap(a[i:j+1,10])
    move=a[idx,11:13]-old_xy(before)
    peak_anchor=float(np.max(np.linalg.norm(move,axis=1))) if kind=='pivot' else None
    contact=wheel[idx]
    return dict(stage=kind,first=v0,last_requested=v1,commands_finished=len(cmd),
        last_is_partial=not logs[-1]['finished'],t_begin_end_s=[float(a[i,0]),float(a[j,0])],
        elapsed_s=(j-i)/HZ,target_yaw_deg=math.degrees(angle),
        net_target_yaw_deg=math.degrees(math.remainder(angle-before['yaw'],math.tau)),
        net_actual_yaw_deg=math.degrees(yaw[-1]-yaw[0]),
        mean_actual_yaw_rate_rad_s=float((yaw[-1]-yaw[0])*HZ/(j-i)),
        delta_xy_m=measured.tolist(),reference_displacement_xy_m=reference.tolist(),
        xy_displacement_m=float(np.linalg.norm(measured)),
        actual_delta_along_left_m=(measured@basis).tolist(),reference_delta_along_left_m=(reference@basis).tolist(),
        entry_error_along_left_m=((a[i,11:13]-old_xy(before))@basis).tolist(),
        ending_error_along_left_m=((a[j,11:13]-old_xy(after))@basis).tolist(),
        max_abs_cross_track_m=float(np.max(abs(move@basis[:,1]))) if kind=='forward' else None,
        peak_radius_from_pivot_anchor_m=peak_anchor,
        absolute_axial_slip_p95_by_wheel_m_s=np.nanpercentile(abs(contact[:,:,9]),95,axis=0).tolist(),
        absolute_longitudinal_slip_p95_by_wheel_m_s=np.nanpercentile(abs(contact[:,:,8]),95,axis=0).tolist(),
        peak_abs_torque_Nm=float(np.max(abs(contact[:,:,7]))),
        peak_abs_requested_v_w=np.max(abs(np.array([[r['requested_v'],r['requested_w']] for r in logs])),axis=0).tolist(),
        peak_abs_limited_v_w=np.max(abs(a[idx,20:22]),axis=0).tolist())


def reduce_case(folder,case,motion):
    name=case['name']
    p=folder/(name+'.npz')
    log=folder/(name+'.json')
    assert sha(p)==case['raw_sha256'] and sha(log)==case['log_sha256']
    logs=json.loads(log.read_bytes())['log']
    a=np.load(p,allow_pickle=False)['readback']
    w=a[:,28:].reshape(-1,4,18)
    def stage(row):
        return 'pivot' if motion[row['version']]['turn_rad'] else 'forward'
    pieces=[segment(a,w,list(g),motion) for _,g in groupby([r for r in logs if r['stage']=='drive'],stage)]
    assert sum(x['commands_finished'] for x in pieces)==case['control']['matched_command_ends']
    last_drive=np.flatnonzero(a[:,22]>0)[-1]
    nonzero=np.flatnonzero(np.max(abs(a[:,20:22]),axis=1)>1.e-9)
    zero=nonzero[-1]+1
    assert np.max(abs(a[zero:,20:22]))<=1.e-9
    # A 2s interval following applied speed zero, measured from the first zero sample.
    assert zero+2*HZ<len(a)
    def drift(i,j):
        u=a[i:j+1]
        h=a[i,10]
        delta=u[-1,11:13]-u[0,11:13]
        return dict(duration_s=(j-i)/HZ,delta_xy_m=delta.tolist(),magnitude_m=float(np.linalg.norm(delta)),
            initial_body_forward_left_m=(delta@np.array([[math.cos(h),-math.sin(h)],[math.sin(h),math.cos(h)]])).tolist(),
            net_yaw_deg=math.degrees(math.remainder(a[j,10]-h,math.tau)),
            wheel_target_peak_rad_s=float(np.max(abs(w[i:j+1,:,4]))),
            wheel_rate_peak_rad_s=float(np.max(abs(w[i:j+1,:,6]))),
            wheel_abs_axial_slip_mean_m_s=float(np.nanmean(abs(w[i:j+1,:,9]))),
            wheel_abs_longitudinal_slip_mean_m_s=float(np.nanmean(abs(w[i:j+1,:,8]))))
    first_exceed={}
    for key in ('first_matched_xy_violation','first_matched_yaw_violation'):
        rec=case[key]
        if not rec:
            first_exceed[key]=None
            continue
        j=int(round(rec['t_s']*HZ))-1
        i=j-24
        first_exceed[key]=dict(version=rec['authorized_v'],xy_m=rec['xy_error_m'],abs_yaw_deg=rec['abs_yaw_error_deg'],
            measured_yaw_rate_last_block_rad_s=math.remainder(a[j,10]-a[i,10],math.tau)*10,
            abs_axial_slip_mean_last_block_m_s=float(np.nanmean(abs(w[i+1:j+1,:,9]))))
    return dict(name=name,segments=pieces,stop_request_at_s=float(a[last_drive,0]),
        limited_pair_zero_s=float(a[zero,0]),same_2s_after_zero=drift(zero,zero+2*HZ),
        remainder_after_zero=drift(zero,len(a)-1),last_2s=drift(len(a)-2*HZ-1,len(a)-1),**first_exceed)


def main(folder):
    src=folder/'report.json'
    report=json.loads(src.read_bytes())
    source=E/'turn32x24_01/trajectory.jsonl'
    assert sha(source)==report['input_sha256']['trajectory.jsonl']
    motion=[json.loads(v) for v in source.read_bytes().splitlines()]
    return dict(report_sha256=sha(src),trajectory_sha256=sha(source),reviewer_sha256=sha(Path(__file__)),
        rows=[reduce_case(folder,r,motion) for r in report['results']],
        scope='Read-only diagnostic. Signed errors = measured minus archived footprint, projected onto '
         'the historical final tangent and its left normal for each run of same-action increments. '
         'A partial segment ends at the safety guard, not a completed reference event. During a pivot use '
         'the distance to its original stationary anchor. Distinguish zero requests, zero slewed speeds '
         'and measured chassis drift. Slip means exclude unloaded ticks, and use all wheels equally. '
         'No contact coefficient is estimated. New paths have no contemporaneous HT or swept navigation gate.')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('output',type=Path)
    opt=parser.parse_args()
    save(opt.output,main(opt.folder))
