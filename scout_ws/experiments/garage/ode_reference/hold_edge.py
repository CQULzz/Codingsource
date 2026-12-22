#!/usr/bin/env python3
"""Offline contrast of one original high-score front and the stationary same-site material grid."""
import json
from hold_review import (E,RUN,OBS,HZ,sha,read,save,geometry,np,math,Path,argparse)

REPORT='e645119c1272384ae86ef8a4fe153717b7d959420b99903feca33e485b845930'


def compare(folder):
    assert sha(folder/'report.json')==REPORT
    q=read(folder/'report.json')
    p=read(folder/'protocol.json')
    assert all(sha(Path(name))==value for name,value in q['edge']['sources_sha256'].items())
    pose=p['initial_xyz_wxyz']['terminal']
    a,b=q['edge']['frames']
    assert a['v']==94 and b['v']==95 and a['word']=='F' and b['word']==''
    assert b['at_final_goal'] and b['scored_gates']==0 and a['scored_gates']==2
    assert a['prior_gates']==a['swept_prior']==b['prior_gates']==b['swept_prior']==0
    assert math.dist(b['world_xyz_rpy'][:3],pose[:3])<1.e-9
    assert math.dist(a['world_xyz_rpy'][:3],b['world_xyz_rpy'][:3])<.04000001
    assert np.max(abs(np.array(a['world_xyz_rpy'][3:])-b['world_xyz_rpy'][3:]))<1.e-12
    archive=[json.loads(line) for line in (RUN/'trajectory.jsonl').read_bytes().splitlines()]
    measured=read(OBS/'motion.json')['result']['steps'][-1]
    assert measured['authorized_v']==94 and measured['observed_v']==95 and measured['sweep_gap_lower_m']>0.
    assert measured['action']=='forward' and measured['plan_ok'] and measured['ht_before_sha256']==a['ht_cdr_sha256']
    native=read(OBS/'native.json')['result']
    assert native['passed_native_geometry'] and native['unsupported_width_probes']==0
    # Archive XYZ are map points. Restore the source world's horizontal translation only.
    origin=np.array([archive[0]['x'],archive[0]['y'],0.])
    normal=geometry.rotation(b['world_xyz_rpy'])[:,2]
    samples=[]
    for frame in (a,b):
        row=archive[frame['v']-1]
        assert row['cloud_sha256']==frame['cloud_sha256'] and row['points']==frame['points_count']
        times=[]
        for beam in row['beams']:
            x=np.array(beam[:3])+origin
            dist=math.dist(x[:2],pose[:2])
            discrepancy=abs(math.dist(beam[:3],beam[5:8])-beam[8])
            assert discrepancy<1.e-5
            times.append(beam[4])
            samples.append(dict(v=frame['v'],beam_id=beam[3],offset_ns=beam[4],map_origin_xyz=beam[5:8],
                map_hit_xyz=beam[:3],world_hit_xyz=x.tolist(),range_m=beam[8],wire_error_m=discrepancy,
                distance_xy_to_terminal_m=dist,signed_normal_distance_to_terminal_plane_m=float((x-pose[:3])@normal)))
        assert times==sorted(times) and len(times)==9
    boundary=[s for s in samples if s['distance_xy_to_terminal_m']<=.8]
    cases=[]
    for row in q['rows']:
        if row['site']!='terminal':
            continue
        f=folder/(row['name']+'.npz')
        assert sha(f)==row['raw_sha256']
        raw=np.load(f,allow_pickle=False)['readback']
        assert raw.shape==(6*HZ,100) and not np.any(raw[:,20:24])
        radius=np.linalg.norm(raw[:,11:13]-np.array(pose[:2]),axis=1)
        def exceed(threshold):
            idx=np.flatnonzero(radius>threshold)
            return float(raw[idx[0],0]) if len(idx) else None
        cases.append(dict(name=row['name'],friction=row['friction'],held=row['held'],
            first_offset_above_2cm_s=exceed(.02),first_offset_above_4cm_s=exceed(.04),
            max_xy_offset_m=float(radius.max()),xy_offset_t_0p1_0p5_1_2_4_6_s_m=radius[[23,119,239,479,959,1439]].tolist(),
            lateral_drift_t2_to_6_m=row['hold_delta_along_left_m'][1],signed_x_drift_t2_to_6_m=row['hold_delta_along_left_m'][0],
            during_hold_mean_abs_axial_slip_m_s=row['hold_abs_axial_slip_mean_m_s'],
            max_abs_wheel_rate_t2_to_6_rad_s=row['hold_abs_rate_peak_rad_s'],
            all_motor_targets_zero=row['zero_motor_targets'],last_0p5s_peak_speed_m_s=row['terminal_max_speed_m_s'],
            geometric_pass=row['geometry_passed'],inside_old_qualified_area=row['original_turn_geometry']['within_prequalified_xy'],
            raw_sha256=row['raw_sha256']))
    assert len(cases)==4
    return dict(source_report_sha256=REPORT,reviewer_sha256=sha(Path(__file__)),
        motion_sha256=sha(OBS/'motion.json'),source_frames=[a,b],step=measured,terminal_start_xyz_wxyz=pose,
        native_width_probes=native['width_probes'],native_unsupported=native['unsupported_width_probes'],
        nearby_hits_within_0p8_m=boundary,archived_hits=samples,independent_holds=cases,
        scope='The only historical gate is the 4 cm v94 -> v95 forward translation. 18 archived '
              'beam samples are checked, not re-projected as a new scan. These endpoints have one '
              'common historical front reading. Hold worlds start independently at the terminal deck '
              'with a 15 mm vertical clearance, at zero speed from rest. The forward test and the '
              'post-hoc hold are different objectives. There is no synchronized score on a sliding '
              'trajectory and no reason to assign a subsequent historical grade to a deviated pose.')


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('assertions required')
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    save(args.output,compare(args.folder))
