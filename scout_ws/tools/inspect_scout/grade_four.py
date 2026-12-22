"""Audit the four frozen native Garage 10 m trials and the selected point loop.

No simulation, ROS, new planning, state estimation or GPU. Inputs are read-only.
Writes reports only after all four recordings and the release receipt agree.
"""
import json
from math import atan2, dist, pi, remainder, tau
from collections import Counter
from pathlib import Path
from grade_run import ROOT, NEW, digest, read, check
import grade_seal
import grade_control
import grade_pair

WS=ROOT.parents[1]
OUT=ROOT.parent/'visual'
ENGINE=NEW/'pinned/scout_navigation/engine.py'
ENGINE_ID='84e3a665a8ac843c40c4f9625f4e04d31eb8439529aa36f56c37ca03c2c08a41'
NAMES=grade_seal.ORDER
def wrap(a):return remainder(a,tau)

def pivot_audit(group):
    """Test frozen Engine._remaining's initial pose/arc checks. No planning."""
    key='grade10_down_probe_01'
    rows=group['frames']
    n=read(ROOT/key/'run.json')
    controls=group['controller_sha256']
    for k,h in controls.items():
        check(n['code_sha256'][k]==h,'control hash in archive')
    check(digest(ENGINE)==n['code_sha256'][str(ENGINE.relative_to(WS))]==ENGINE_ID,'navigation rules')
    check(len(rows)==320 and group['first_full']['frame']==169 and
          rows[144]['status']=='verified_prefix' and rows[144]['prefix_source']=='measured_hub' and
          rows[144]['word']=='F'*24 and rows[144]['prior_gates']==0 and
          rows[144]['swept_measured_cells']==931 and rows[144]['scored_gates']==25 and
          all(r['feedback']['action']=='forward' for r in rows[144:168]),'downhill prefix')
    new=rows[168]; old=rows[169]
    pos=new['pose']
    address=group['first_full']['root_pose']
    d=dist(pos[:2],address[:2])
    dxy=[address[i]-pos[i] for i in range(2)]
    heading=wrap(atan2(dxy[1],dxy[0])+pi)
    yaw=wrap(heading-pos[2])
    check(1.e-10<d<1.e-5 and 1.e-6<abs(yaw)<1.16e-6 and abs(d*1.e9-.3725642)<1.e-6
          and abs(yaw-new['feedback']['turn_rad'])<1.e-12 and
          abs(d-old['control']['tests'][0]['xy_gap_m'])<1.e-15,'residual connector')
    summary,=group['alternating_pivots']
    check(summary['first_decision']==169 and summary['last_feedback']==320 and
          summary['intervals']==151 and summary['sign_reversals']==150 and
          summary['selected_indices']=={'1':76,'2':75} and
          summary['xy_polyline_m']==summary['xyz_polyline_m']==summary['surface_path_m']==0.,'pivot evidence')
    route_changes=[]
    for r in rows[168:]:
        i=r['frame']
        odd=i%2==1
        check(r['ok'] and not r['at_final_goal'] and r['full_route'] and not r['intermediate']
              and r['word']==('-R+' if odd else 'R+')+'F'*82
              and r['status']==('verified' if odd else 'revalidated')
              and r['path_poses']==(86 if odd else 85) and abs(r['path_m']-3.28)<1.e-7
              and r['prior_gates']==r['swept_prior_cells']==0 and r['scored_gates']==84
              and r['gate_margin']>0 and r['swept_measured_cells']==2033 and
              r['pose'][:2]==pos[:2] and r['planned_end']==[0.,10.,pi/2],'full plan v'+str(i))
        if i==len(rows):
            check(r['feedback'] is None and r['control'] is None,'invented last action')
            break
        q=r['feedback']
        tests=r['control']['tests']
        check(q['frame']==i+1 and q['source_version']==i and q['action']=='pivot' and
              q['signed_m']==0 and q['recorded_waypoint']==q['selected_action_1based']==(1 if odd else 2)
              and q['selected_symbol']==('-' if odd else '+') and
              abs(q['turn_rad']-(yaw if odd else -yaw))<1.e-12,'actuation v'+str(i))
        check([t['skip'] for t in tests]==([False] if odd else [True,False]) and
              abs(tests[-1]['target_yaw_error_rad'])>1.e-6 and
              all(t['xy_gap_m']<1.e-5 for t in tests),'controller selection')
        nav_next=rows[i]
        qs=nav_next['published']
        # Only original Path summary fields are needed to test the first arc.
        cur,next_pose=(*r['published']['start'][:2],r['published']['start_yaw']),(*r['published']['next_xy'],r['published']['next_yaw'])
        actual=q['pose']
        check(dist(actual[:2],qs['start'][:2])<1.e-10 and abs(wrap(actual[2]-qs['start_yaw']))<1.e-10,
              'entity vs next Path start')
        errors=[dict(distance_m=dist(u[:2],actual[:2]),yaw_rad=abs(wrap(u[2]-actual[2]))) for u in (cur,next_pose)]
        matched=[e['distance_m']<=1.e-6 and e['yaw_rad']<=1.e-6 for e in errors]
        rejected_by_arc=(not any(matched) and r['word'][0] in 'FR' and errors[0]['yaw_rad']>1.e-6)
        check((matched[1] and nav_next['revalidated']) if odd else
              (rejected_by_arc and not nav_next['revalidated'] and nav_next['ingress']=='-R+'),
              'first arc rejection v'+str(i+1))
        physical_angle=wrap(q['pose'][2]-r['pose'][2])
        physical_step=dist(q['pose'][:2],r['pose'][:2])
        check(physical_step==0 and abs(physical_angle-q['turn_rad'])<3.e-15 and
              ((physical_angle<0)==odd),'physical pose difference')
        route_changes.append(dict(decision=i,feedback=i+1,word_head=r['word'][:3],waypoint=q['recorded_waypoint'],
                               tests=tests,turn_rad=physical_angle,translation_xy_m=physical_step,
                               command_turn_rad=q['turn_rad'],command_signed_m=q['signed_m'],pose=q['pose'],
                               feedback_to_old_start_and_next=errors,first_old_segment_matched_end=matched[1],
                               first_old_translation_wrong_yaw=rejected_by_arc,
                               next_revalidated=nav_next['revalidated'],next_ingress=nav_next['ingress']))
    changes=Counter((r['first_old_segment_matched_end'],r['first_old_translation_wrong_yaw']) for r in route_changes)
    check(changes=={(True,False):76,(False,True):75},'carry test count')
    return dict(run=key,episode=summary,local_xyz_m=new['xyz_map'],root_m_rad=address,
           pose_to_root_xy_m=dxy,root_gap_m=d,computed_reverse_heading_rad=heading,computed_first_delta_rad=yaw,
           ingress_position_cutoff_m=1.e-10,executor_position_cutoff_m=1.e-5,executor_yaw_cutoff_rad=1.e-6,
           remaining_position_and_angle_tolerance=1.e-6,full_route_frames=len(rows[168:]),
           full_route_min_margin=min(q['gate_margin'] for q in rows[168:]),full_route_max_margin=max(q['gate_margin'] for q in rows[168:]),
           last_unpaired_frame=320,checked_transitions=route_changes,
           maximum_command_readback_difference_rad=max(abs(u['command_turn_rad']-u['turn_rad']) for u in route_changes),
           readback_xy_m=sum(u['translation_xy_m'] for u in route_changes),
           absolute_readback_turn_rad=sum(abs(u['turn_rad']) for u in route_changes),
           frozen_sources={**controls,str(ENGINE.relative_to(WS)):ENGINE_ID},
           rules=['冻结版 engine.py 的 ingress 与 Engine._remaining，execute_path.py 的 next_motion。',
                  '用同一版本的 source_version、nav_ack_ns 与 path_stamp_ns 锁定下一帧执行回执。选点序号取自执行回执，实际转角和平移取实体姿态差，与命令分开存储。',
                  '跳点与旧余段首动作不匹配的原因由原始 Path 首点、下一点、下一帧实姿及冻结规则复算。第二动作姿态从动作串展开。',
                  '纳米值是仿真浮点数残差，未声称传感器达到此精度。最后一帧没有下一次执行回读。'])

def cases(seal,control,pair):
    results={}
    for name in NAMES:
        arm=seal['runs'][name]
        route=control['runs'][name]
        lane=pair['runs'][name]
        counters=route['checks']
        checks=arm['checks']
        rows=route['frames']
        body=arm['frames']
        check(lane['frames']==len(body)==len(rows)==counters['intervals']+1 and
              lane['mission_passed']==arm['result']['mission_passed']==route['mission_passed'] and
              lane['arrived']==arm['result']['arrived'] and
              all(lane['hashes'][k]==route['raw_sha256'][k]==arm['input_sha256'][k]
                  for k in ['trajectory.jsonl','navigation.jsonl']),'streams '+name)
        for u,v in zip(body,rows,strict=True):
            check(u['stamp_ns']==v['stamp_ns'] and u['status']==v['status'] and
                  abs(u['map_y']-v['pose'][1])<1.e-10 and u['word']==v['word'] and
                  u['path_poses']==v['path_poses'] and u['planned_end']==v['planned_end'],'frame streams '+name)
        full_start=route['first_full']['frame'] if route['first_full'] else None
        check((checks['first_full_plan_ns']//10**8 if checks['first_full_plan_ns'] else None)==full_start,
              'first complete route')
        first_translation=next((r['feedback']['frame'] for r in rows if r['full_route'] and
                                r['feedback'] and r['feedback']['signed_m']),None)
        check(first_translation==(checks['first_translation_on_full_plan_ns']//10**8
                                  if checks['first_translation_on_full_plan_ns'] else None),'translation milestone')
        sign=1 if route['direction']=='down' else -1
        series=[dict(frame=r['frame'],s=r['stamp_ns']/1.e9,y=q['y'],progress_m=sign*q['map_y'],z=q['z'],
                     azimuth_rad=r['pose'][2],full=r['full_route'],status=r['status'],prefix=r['prefix_source'],
                     measured_m2=q['measured_m2'],distance_remaining_m=r['remaining_goal_m'],
                     prior_gates=r['prior_gates'],scored_gates=r['scored_gates'],path_m=r['path_m'],
                     command_for_next_tick=(None if not r['feedback'] else {k:r['feedback'][k] for k in
                     ('frame','recorded_waypoint','selected_symbol','action','signed_m','turn_rad')}))
                for q,r in zip(body,rows,strict=True)]
        results[name]=dict(name=name,series=series,checks=checks,control=counters,
                           first_full_decision=full_start,first_full_translation_readback=first_translation,
                           alternating=route['alternating_pivots'],arrived=lane['arrived'],passed=lane['mission_passed'],
                           middle=lane['middle'],first_beyond=lane['first_beyond'],v145=lane['v145'],
                           tracked=lane['tracked'],probe=lane['probe'],time_range=lane['archive_utc'],
                           inputs=arm['input_sha256'],scope='执行区间由当前决策至下一帧回读，末帧不计执行。')
    return results

def review():
    seal=grade_seal.audit()
    check(seal['complete'],str((seal['pending'],seal['invalid'],seal['seal']['release_pending'])))
    control=grade_control.audit()
    pair=grade_pair.audit()
    check(control['all_four_closed'] and pair['complete'] and
          seal['plan']['plan_sha256']==control['plan_sha256']==pair['plan_sha256'] and
          pair['release']['sha256']==seal['four_arm_release']['sha256']==control['four_arm_release']['sha256'],
          str((control['invalid'],pair['invalid'],pair['pending'])))
    arms=cases(seal,control,pair)
    paired={}
    for way in ('down','up'):
        names=[f'grade10_{way}_{profile}_01' for profile in ('progress','probe')]
        a,b=[arms[n] for n in names]
        cmp=seal['comparisons'][' vs '.join(names)]
        def first(test):
            return next((r['frame'] for r,s in zip(a['series'],b['series']) if test(r,s)),None)
        d=cmp['first_difference_frame']
        fork=first(lambda r,s:any(r[k]!=s[k] for k in ('status','path_m','prefix','full')))
        shift=first(lambda r,s:abs(r['progress_m']-s['progress_m'])>1.e-8)
        raw=NEW/(way+'_same_version.json')
        official={}
        if raw.is_file():
            data=read(raw)
            check(data['same_recorded_code'] and not data['same_recording'] and
                  all(data[k]['run']==n for k,n in zip(['reference','candidate'],names)),'pair identity')
            official={k:v['first_difference_v'] for k,v in data['comparison'].items()}
            check(official['route']==fork and official['ht_cdr']==d['ht_sha256'] and
                  official['sensor']==min((v for v in [d['cloud_sha256'],d['points'],d['odom_xyz']] if v is not None),default=None),
                  'paired comparison')
        paired[way]=dict(runs=names,route_difference=fork,progress_difference=shift,all_fields=cmp,
                         official=official,reference_sha256=digest(raw) if raw.is_file() else None)
    pivot=pivot_audit(control['runs']['grade10_down_probe_01'])
    report=dict(runs=arms,paired=paired,centre=pair['pairs'],slope_segment_y_m=pair['middle_world_y_m'],
                pivot=pivot,release=seal['four_arm_release'],plan=seal['plan'],closure=seal['seal'],
                scope=['只比较同一冻结版本同向的 progress 与 probe。两端原生坐标为 (40,39)、(40,49) m。',
                       '局部进度取下坡 +map_y、上坡 −map_y。所有平移和微转均由实际回读计算。每组仿真仅一次。',
                       '按方向独立计算起点 3 m 先验。双向比较只在相同原生世界边上计数。中央区间按车心定义，两端先验外整车净空另算。',
                       '几何与光束检查复核已归档的采样、计数与标志，没有重算网格相交或接触动力学。'])
    # Upstream summary is checked last, after independently deriving all four results.
    upstream=read(NEW/'report.json')
    check(upstream['frozen_revision']==seal['plan']['pinned_revision']
          and [e['run'] for e in upstream['arms']]==list(NAMES)
          and all(digest(NEW/k)==h for k,h in upstream['files_sha256'].items()),'upstream study identity')
    for source in upstream['arms']:
        key=source['run']
        r=arms[key]
        check(all(digest(ROOT/key/k)==h for k,h in source['file_sha256'].items())
              and source['action_counts']==r['control']['actions']
              and source['frames']==len(r['series']) and source['arrived']==r['arrived']
              and source['mission_passed']==r['passed'] and source['beam_count']==r['checks']['checked_hits']
              and source['observed_union_m2']==r['series'][-1]['measured_m2']
              and abs(source['path_m']-r['control']['xyz_polyline_m'])<1.e-7
              and source['remaining_m']==r['series'][-1]['distance_remaining_m'],'upstream study arm '+key)
        if key==pivot['run']:
            event=source['ingress']
            check(event['first_final_route_v']==r['first_full_decision'] and
                  event['first_final_route_ingress']=='-R+' and event['feedback_steps']==pivot['episode']['intervals']
                  and event['opposite_turn_pairs']==pivot['episode']['sign_reversals'],'upstream pivot')
    for way,item in upstream['comparisons'].items():
        check(item['same_version_identical_inputs_through_v145']
              and {k:t['first_difference_v'] for k,t in item['first_differences'].items()}==paired[way]['official'],
              'upstream route fork '+way)
    for name,path in upstream['opposed'].items():
        check(path['common_verified_edges']==pair['pairs'][name]['verified']['j'] and
              path['common_length_xy_m']==pair['pairs'][name]['verified']['length_xy_m'],'upstream shared edges')
    report['upstream_study_sha256']=digest(NEW/'report.json')
    return report,control,pair

def write(data,file,indent=1):
    fn=OUT/file
    fn.write_text(json.dumps(data,indent=indent,ensure_ascii=False,allow_nan=False)+'\n')
    return digest(fn)

def save(report,control,pair):
    hashes={file:write(data,file) for data,file in [(control,'grade_control.json'),(pair,'grade_pair.json')]}
    report['independent_reports']=hashes
    write(report,'grade10_four.json')
    print(OUT/'grade10_four.json')

if __name__=='__main__':
    save(*review())
