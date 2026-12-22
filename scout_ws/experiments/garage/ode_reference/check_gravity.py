#!/usr/bin/env python3
"""Regression checks on basis orientation and observable scope, with no synthetic HT or simulation."""
from gravity_audit import (np,math,json,sha,Path,WS,E,read,gravity,local,G,RUNS,cdr_grid,
                           argparse,gzip,os)


def check(path):
    raw=read(path)
    assert [r['name'] for r in raw['runs']]==list(RUNS)
    assert all(sha(Path(f))==h for f,h in raw['sources_sha256'].items())
    sections=raw['runs']
    assert [len(r['frames']) for r in sections]==[95,251,251]
    assert [r['summary']['nearby_lateral_m_s2']['n'] for r in sections]==[95,251,12]
    assert [r['summary']['unknown_hold'] for r in sections]==[95,251,251]
    assert sections[2]['summary']['sources']==dict(main_saved_ht=2,
        other_run_same_stamp_pose_cloud_and_ht_digest=10,no_raw_local_grid=239)
    fl=gravity(0.,0.,0.)
    assert fl['lateral_gravity_m_s2']==fl['forward_gravity_m_s2']==0.
    assert fl['normal_gravity_m_s2']==G
    reverse=0
    for run in sections:
        for i,r in enumerate(run['frames'],1):
            assert r['version']==i and r['stamp_ns']==i*10**8
            assert r['physical_hold']=='not_evaluated'
            assert r['friction_estimate'] is r['slip_estimate'] is r['predicted_drift_m'] is None
            if r['nearby'] is None:
                assert r['raw_source']=='no_raw_local_grid' and run['name']==RUNS[2]
                continue
            for key in ('current_fit','fresh_subset'):
                d=r['nearby'][key]
                assert d is not None
                opp=gravity(*d['gradient_xy'],d['bearing_rad']+math.pi)
                for field in ('lateral_gravity_m_s2','forward_gravity_m_s2'):
                    assert abs(opp[field]+d[field])<1e-12
                for field in ('necessary_abs_ratio_left','necessary_abs_ratio_forward',
                              'necessary_isotropic_ratio','normal_gravity_m_s2'):
                    assert abs(opp[field]-d[field])<1e-12
                reverse+=1
    # Re-evaluate with all stored score layers, old entity orientation and odometry twist absent.
    source=sections[0]['frames'][93]
    data=gzip.decompress(Path(source['source_path']).read_bytes())
    t,centre,all_layers=cdr_grid(data)
    selected={k:all_layers[k] for k in ('me','plane_valid','ob','hard','slope_x','slope_y','h','residual','fresh')}
    assert t==source['stamp_ns'] and local(selected,centre,source['map_xy_yaw'])==source['nearby']
    assert not any(k.startswith('s') and k[1:].isdigit() for k in selected)
    assert source['plan_directional_gates']==2 and source['swept_measured']==494 and not source['swept_prior']
    terminal=sections[0]['frames'][94]
    assert terminal['plan_support']=='terminal_no_motion' and terminal['plan_directional_gates']==0
    assert [r['identical_to_prior_raw_grid'] for r in raw['archive_check']['frames']]==[True,True]
    no_hidden=all(key not in __import__('sys').modules for key in ('rclpy','cupy','torch'))
    assert no_hidden and os.nice(0)>=10 and len(list(Path('/proc/self/task').iterdir()))==1
    assert not any(k in Path('/proc/self/maps').read_text() for k in
        ('libgarage_turn','libgarage_contact','libgazebo_ode','libcuda.so','librclcpp'))
    return dict(current_sha256=sha(path),checker_sha256=sha(Path(__file__)),n=597,unknown_hold=597,
        complete_local=358,missing_local=239,opposite_heading_projections=reverse,
        flat_zero=True,v94_without_score_layers_identical=True,v95_has_no_motion_gate=True,
        current_v94_v95_bound_to_previous_raw_grids=True,no_ros_cuda_or_ode_runtime=no_hidden,
        scope='Mathematical and archive consistency checks only. Opposite-heading identities are '
              'algebraic checks of a fixed same-frame gradient and do not invent a reverse HT observation.')


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('assertions required')
    parser=argparse.ArgumentParser()
    parser.add_argument('input',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    result=check(args.input)
    with args.output.open('x') as f:
        json.dump(result,f,indent=2)
        f.write('\n')
