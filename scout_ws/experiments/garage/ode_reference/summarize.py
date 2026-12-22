#!/usr/bin/env python3
"""Audit the archive after all ODE worlds have been destroyed. No physical or HT simulation."""
from trial import (np, json, math, sha, save, Path, argparse, FIELDS, HZ, STAGES, NAMES, HERE, E)
from datetime import datetime, timezone


def span(values):
    values=list(values)
    return [float(min(values)),float(max(values))]


def summarize(folder):
    protocol=folder/'protocol.json'
    plan=json.loads(protocol.read_bytes())
    assert all(sha(Path(file))==h for file,h in plan['source_sha256'].items())
    assert plan['fields']==FIELDS and plan['hz']==HZ
    source_hashes={str(protocol):sha(protocol),str(Path(__file__)):sha(Path(__file__))}
    result={}
    last=None
    for stage in STAGES:
        closed=folder/(stage+'_closed.json')
        review=folder/(stage+'_verified.json')
        raw=json.loads(closed.read_bytes())
        checked=json.loads(review.read_bytes())
        assert raw['threads']==1 and raw['protocol_sha256']==checked['protocol_sha256']==sha(protocol)
        assert checked['reviewer_sha256']==sha(HERE/'review.py')
        assert checked['all_passed']==all(x['dynamics_passed'] and x['geometry_passed'] is not False
                                         for x in checked['records'])
        assert [r['case'] for r in checked['records']]==plan['cases'][stage]
        assert len(raw['raw_sha256'])==len(checked['records'])
        when=datetime.fromisoformat(raw['utc'])
        assert not last or when>last
        last=when
        for path in (closed,review):
            source_hashes[str(path)]=sha(path)
        rows=[]
        for row in checked['records']:
            case=row['case']
            path=folder/(case['name']+'.npz')
            assert row['raw_sha256']==raw['raw_sha256'][path.name]==sha(path)
            pack=np.load(path,allow_pickle=False)
            a=pack['readback']
            t=a[:,0]
            direction=case['gear']*case['heading']
            assert direction==int(np.sign(case['y1']-case['y0']))
            wheel=a[:,28:].reshape(-1,4,18)
            assert np.max(abs(wheel[:,:,4]))<=30 and np.max(abs(wheel[:,:,7]))<=80.00001
            assert np.all(np.abs(np.diff(a[:,20]))<=.5/HZ+1e-12) and np.all(np.abs(np.diff(a[:,21]))<=1/HZ+1e-12)
            assert np.max(np.abs(a[:,21]))<=.35 and np.max(np.abs(a[:,20]))<=.2
            assert np.max(np.abs(a[t<=2.,20:22]))==0
            saved_power=wheel[:,:,7]*(wheel[:,:,5]+wheel[:,:,6])/2
            load=wheel[:,:,1].sum(1)
            slope=0. if case['section']=='flat' else math.acos(plan['sites'][case['section']]['terrain_normal'][2])
            rest_expected=48*9.81*math.cos(slope)
            rest_mean=float(load[t>t[-1]-.5].mean())
            record=dict(name=case['name'],gear=case['gear'],heading=case['heading'],motion_sign_y=direction,
                strict_dynamics=row['dynamics_passed'],unmet=row['unmet'],geometry=row['geometry_passed'],
                wheel_contact_min_fraction=row['min_loaded_fraction'],longest_low_load_s=max(row['max_unloaded_s']),
                max_tyre_depth_m=row['peak_tyre_depth_m'],max_chassis_depth_m=row['peak_chassis_depth_m'],
                steep_contact_peak_N=row['peak_steep_load_N'],peak_abs_lateral_m=row['peak_abs_lateral_m'],
                max_torque_including_initial_impact_Nm=row['peak_abs_torque_Nm'],
                estimated_static_weight_normal_N=rest_expected,rest_avg_load_N=rest_mean,
                rest_relative_load_error=(rest_mean-rest_expected)/rest_expected,
                rest_avg_torque_Nm=row['rest']['mean_torque_Nm'],end_progress_m=row['net_progress_m'],
                rest_end_speed_m_s=row['end_velocity_m_s'],settlement_drift_m=row['peak_settling_drift_xy_m'])
            if row['geometry']:
                g=row['geometry']
                assert g['measured_wheel_axes_and_centres'] and g['samples']==len(a)
                record['static_mesh_separation_lower_m']={k:g[k]['nonroad_clearance_lower_m']
                                                       for k in ('padded','tread','chassis')}
                record['within_prequalified_brake_strip']=g['within_prechecked_strip_longitudinally']
            if not case['hold']:
                pos=direction*(a[:,12]-case['y0'])
                advance=np.maximum.accumulate(pos[2*HZ:])-pos[2*HZ:]
                reverse=np.zeros(len(t))
                reverse[2*HZ:]=advance
                assert abs(float(advance.max())-row['max_backslide_m'])<1e-10
                brake=int(np.flatnonzero((t>2.) & (a[:,22]==0))[0])
                zero=int(np.flatnonzero((t>t[brake]) & (abs(a[:,20])<1e-9))[0])
                assert t[-1]-t[zero]>=2. and a[brake,23] and row['criteria']['reached']
                exceed=np.flatnonzero(reverse>.001)
                first=int(exceed[0]) if len(exceed) else None
                start,end=row['core_time_s']
                core=(t>=start)&(t<=end)
                slow=(t>2.) & (a[:,22]==0) & ((abs(a[:,20])>1.e-7)|(np.linalg.norm(a[:,14:17],axis=1)>.01))
                for mode,idx in (('core',core),('braking',slow)):
                    joules=np.maximum(-saved_power[idx],0).sum(axis=0)/HZ
                    assert np.allclose(joules,row[mode]['absorbed_work_J'],rtol=0,atol=1e-9)
                assert len(np.flatnonzero(core))>2 and np.all(a[core,22]==1)
                record.update(core_complete_at_speed=row['criteria']['core_speed'],
                    core_time_s=[start,end],core_speed_m_s=row['core_speed_m_s'],
                    core_clearance_lateral_error_m=row['core_lateral_error_m'],
                    core_mean_total_motor_power_W=float(saved_power[core].sum(axis=1).mean()),
                    core_mean_normal_N=row['core']['mean_normal_N'],
                    core_mean_torque_Nm=row['core']['mean_torque_Nm'],
                    core_max_abs_torque_Nm=float(np.max(abs(wheel[core,:,7]))),
                    core_slip_p95_max_per_wheel_m_s=[max(q) for q in row['core']['loaded_abs_slip_p95_m_s']],
                    core_motion_max_backslide_m=float(reverse[core].max()),
                    peak_reverse_before_first_crossing_m=float(reverse[:brake].max()),
                    crossed_s=row['endpoint_first_crossing_s'],stop_command_start_s=float(t[brake]),
                    stop_command_zero_s=float(t[zero]),dwell_after_zero_s=float(t[-1]-t[zero]),
                    max_backslide_after_settlement_m=row['max_backslide_m'],
                    first_over_1mm_s=None if first is None else float(t[first]),
                    over_1mm_after_zero_command_s=None if first is None else float(t[first]-t[zero]),
                    progress_when_over_1mm_m=None if first is None else float(pos[first]),
                    backslide_by_2s_after_zero_m=float(reverse[:zero+2*HZ+1].max()),
                    signed_creep_y_over_2s_m=float(a[zero+2*HZ,12]-a[zero,12]),
                    brake_signed_torque_mean_Nm=row['braking']['mean_torque_Nm'],
                    brake_peak_absorbing_torque_Nm=row['braking']['peak_braking_torque_Nm'],
                    brake_absorbed_J=float(np.maximum(-saved_power[slow],0.).sum()/HZ),
                    stop_overshoot_m=row['overshoot_m'],final_beyond_m=row['end_error_m'],
                    rest_criteria_met=row['criteria']['stopped'] and row['criteria']['stopped_beyond'])
            rows.append(record)
        active=[r for r in rows if 'core_time_s' in r]
        result[stage]=dict(tests=len(rows),strict_pass=sum(r['strict_dynamics'] for r in rows),
            geometry_pass=sum(r['geometry'] is True for r in rows),geometry_applicable=sum(r['geometry'] is not None for r in rows),
            drive_trials=len(active),core_and_endpoint_completed=sum(r['core_complete_at_speed'] and
                        r['crossed_s'] is not None and r['crossed_s']<=16. for r in active),
            ending_rest_met=sum(r['rest_criteria_met'] for r in active),
            wheel_loaded_fraction_min=min(r['wheel_contact_min_fraction'] for r in rows),
            longest_wheel_load_at_most_1N_s=max(r['longest_low_load_s'] for r in rows),
            backslide_by_2s_after_zero_m=span(r['backslide_by_2s_after_zero_m'] for r in active),
            final_overrun_m=span(r['final_beyond_m'] for r in active),
            observed_max_abs_lateral_m=max(r['peak_abs_lateral_m'] for r in rows),
            mean_core_power_by_travel_W={key:span(r['core_mean_total_motor_power_W'] for r in active
                    if r['motion_sign_y']==sign) for key,sign in [('down',1),('up',-1)]},
            rows=rows)
    # Only at this point read the external, already published HT screening result.
    ref=E.parent/'perception/garage_transit_geometry_03.json'
    ht=json.loads(ref.read_bytes())
    source_hashes[str(ref)]=sha(ref)
    assert ht['mesh_sha256']==plan['sites']['near']['mesh_sha256']
    cores=[]
    for r in ht['rows']:
        if not r['geometry_both_clear']:
            continue
        x,y=r['garage_xy_m']
        if abs(x-38.72)>1e-7 or not 45.39999<=y<=45.48001:
            continue
        assert len(r['events'])==20 and len({a['sha256'] for a in r['events']})==20
        for sample in r['events']:
            fronts=sample['front']
            assert len(fronts)==4 and [f['channel'] for f in fronts]==[2,2,6,6]
            assert min(f['score'] for f in fronts[:2])>=.5 and min(f['score'] for f in fronts[2:])<.5
            assert min(f['swap_channel_only'] for f in fronts)>=.5
        cores.append({k:r[k] for k in ('garage_xy_m','down_range','up_range','swapped_channel_passes_per_front')})
    assert len(cores)==3
    return dict(sources_sha256=source_hashes,stages=result,posthoc_selection=cores,
        scope='Each row is an isolated initial heading and gear. Down = +Y, up = -Y. '
              'Run time, stopping and 1-mm drift threshold are fixed. The 2-s comparison after the last '
              'speed ramp is a post-hoc diagnosis only. No speed, score or contact trace was fabricated. '
              'The external HT comparison covers three 4-cm forward edges, not 2.12 m, reverse or actual '
              'closed-loop navigation on this line. Both the front anchor and the score channel vary. '
              'Top-side loads are ODE constraint feedback, not measured tire calibration. '
              'Per-wheel order FL FR RL RR. Velocity axes are longitudinal and axial, respectively.')


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('out',type=Path)
    args=cli.parse_args()
    report=summarize(args.folder)
    save(args.out,report)
    for name,stage in report['stages'].items():
        print(name,json.dumps({k:v for k,v in stage.items() if k!='rows'}))
