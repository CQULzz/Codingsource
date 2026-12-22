#!/usr/bin/env python3
"""Finite-aperture audit of archived Indoor recovery readbacks, no ROS or simulation.

Run with OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/recovery_geometry.py from scout_ws.
Use --check-reference to run a read-only regression on the old sensor01 record.
"""
from collections import Counter
from hashlib import sha256
from math import cos, dist, fsum, hypot, remainder, sin, tau
from pathlib import Path
from zipfile import ZipFile
import argparse
import json

from sensor_geometry import (BODY, PLAN, DT, FIXTURE, WS, geometry, continuous,
                             fixture, check, close, digest, segments)
from ingress_wire import decode

BASE = Path('/mnt/data/scout_research_20261219/sim77')
RUN = BASE/'indoor_door_recovery01'
REFERENCE = BASE/'indoor_door_sensor01'
OUT = WS/'evidence/visual/recovery_geometry.json'
REQUIRED = ('released.json','result.json','sweep.json','passage.json','rejection_cdr.json',
            'rejection_cdr.zip','wire.json','wire.zip','history.json','location.json',
            'trajectory.jsonl','audit.jsonl','receipts.jsonl')
EPS=1e-10


def read(path): return json.loads(path.read_bytes())
def rows(path): return list(map(json.loads,path.read_bytes().splitlines()))
def near(a,b):
    return dist(a[:2],b[:2])<1e-8 and abs(remainder(a[2]-b[2],tau))<1e-8


def ready(p):
    missing = [k for k in REQUIRED if not (p/k).is_file() or not (p/k).stat().st_size]
    check(not missing, f'archive not ready, missing {missing}')
    released=read(p/'released.json')
    check(released['GPU_use_released'] and released['owned_simulations_running']==0 and
          released['domain']==77, 'resources not released')


def load(p):
    ready(p)
    history, sweep, passage, result, location, raw, wire = (
        read(p/(k+'.json')) for k in ('history','sweep','passage','result','location','rejection_cdr','wire'))
    paths=sorted(set(REQUIRED)|set(history['sha256']))
    hashes={k:digest(p/k) for k in paths}
    check(all(hashes[k]==v for k,v in history['sha256'].items()) and
          hashes['trajectory.jsonl']==sweep['trajectory_sha256']==passage['trajectory_sha256'] and
          hashes['audit.jsonl']==passage['audit_sha256'] and
          hashes['rejection_cdr.zip']==raw['sha256'] and hashes['wire.zip']==wire['sha256'] and
          location['trial']==passage['run']==p.name and Path(location['archive'])==p,'source bindings')
    scene=read(FIXTURE)
    opening=fixture(scene,sweep,location)
    check(opening['x_m']==passage['entry_x_m'] and
          opening['y_m']==[passage['entry_y_m'],passage['exit_y_m']] and
          scene['terminal_xyyaw']==result['goal_xyyaw']==passage['arrival']['expected_xyyaw'] and
          [sweep['envelope'][k+'_m'] for k in ['length','width']]==[2*d for d in BODY],
          'fixture, body or destination mismatch')
    tr=rows(p/'trajectory.jsonl')
    reports=[q['result'] for q in rows(p/'receipts.jsonl')]
    nav={n['version']:n for n in reports}
    audit=rows(p/'audit.jsonl')
    od=[r for r in audit if r['topic']=='odom']
    nav_audit=[q['result'] for q in audit if q['topic']=='navigation_status']
    check(len(tr)==history['entities']==sweep['poses']==passage['poses'] and
          len(reports)==len(nav)==history['reports']==result['actual_navigation_reports'] and
          all(nav[n['version']]==n for n in nav_audit) and
          [DT,len(tr)*DT]==sweep['checked_stamp_range_ns']==passage['stamp_range_ns'] and
          len(od)==len(tr) and raw['tick_ns']==DT,'entity or receipt range')
    poses=[[q[k] for k in ('x','y','yaw')] for q in tr]
    checks=0
    with ZipFile(p/'rejection_cdr.zip') as archive:
        for v,(q,pose,a) in enumerate(zip(tr,poses,od),1):
            ns=v*DT
            check(ns==q['stamp_ns']==a['stamp_ns'] and near(pose,q['odom_xyyaw']) and
                  near(pose,a['xyz'][:2]+[a['yaw']]) and close(a['xyz'][2],q['z']) and
                  close(q['z'],scene['floor_z_m']),f'entity v{v}')
            packet=raw['frames'].get(str(ns),{}).get('/scout/odom')
            if packet:
                blob=archive.read(packet['name'])
                check(len(blob)==packet['bytes'] and sha256(blob).hexdigest()==packet['sha256'],'odom hash')
                decoded=decode(blob,'odom',ns)
                check(near(pose,decoded['xyz'][:2]+[decoded['yaw']]) and
                      close(q['z'],decoded['xyz'][2]),f'raw odom v{v}')
                checks+=1
            if v in nav:
                n=nav[v]
                check(n['stamp_ns']==n['map_ns']==n['plan_ns']==ns and near(pose,n['measured_pose']),
                      f'same-stamp pose v{v}')
            if v>1:
                x,y,t=poses[v-2]
                ds,w=q['signed_m'],q['turn_rad']
                check(not(ds and w) and abs(ds)<=.06+EPS and abs(w)<=.12+EPS and
                      near(pose,[x+ds*cos(t),y+ds*sin(t),t+w]) and
                      (not(ds or w) or (nav[v-1]['ok'] and q['source_version']==v-1 and
                       q['source_plan_ns']==q['nav_ack_ns']==(v-1)*DT and q['source_status']==nav[v-1])),
                      f'actual movement v{v}')
    length=fsum(dist(a[:2],b[:2]) for a,b in zip(poses,poses[1:]))
    rotation=fsum(abs(q['turn_rad']) for q in tr)
    check(close(length,sweep['distance_m']) and close(rotation,sweep['absolute_turn_rad']), 'sweep path')
    sources=dict(hashes,fixture_sha256=digest(FIXTURE),mesh_sha256=sweep['mesh_sha256'])
    archive=dict(name=p.name,source=str(p),sources=sources,entities=len(tr),receipts=len(nav),
                 missing_receipt_v=[v for v in range(1,len(tr)+1) if v not in nav],
                 raw_odom_checked=checks,raw_pairs=raw['total_pairs'],raw_pair_prefix=raw['count'],
                 missing_raw_controls=[v for v in nav if str(v*DT) not in raw['frames']],sweep_ok=sweep['ok'],
                 mesh_triangles=sweep['triangles'],envelope=sweep['envelope'],ground=sweep['ground'],
                 path_m=length,rotation_rad=rotation,stop=result)
    return archive,opening,scene['terminal_xyyaw'],poses,tr,nav,passage


def interpolate(a,b,u):
    return [a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]),a[2]+u*remainder(b[2]-a[2],tau)]


def instant(v,u,pose,side):
    return dict(from_v=v,to_v=v+1,fraction=u,stamp_s=(v+u)/10,elapsed_s=(v-1+u)/10,
                pose=pose,boundary=side)


def transition(poses,v,opening,half,enter):
    """Locate the first/last positive overlap within a bracket of successive measured poses."""
    a,b=poses[v-1:v+1]
    (left,right),(low,high)=opening['x_m'],opening['y_m']
    def inside(p):
        if half:
            return bool(geometry(p,half,opening)['inside_polygon'])
        return left<=p[0]<=right and low<=p[1]<=high
    check(inside(a)!=enter and inside(b)==enter, f'contact bracket {v}')
    u0,u1=0.,1.
    for _ in range(49):
        mid=(u0+u1)/2
        if inside(interpolate(a,b,mid))==enter: u1=mid
        else: u0=mid
    u=(u0+u1)/2
    pose=interpolate(a,b,u)
    if half:
        row=geometry(pose,half,opening)
        levels=[row['y_max_m']-low,row['y_min_m']-high]
    else:
        levels=[pose[1]-low,pose[1]-high]
    side='entrance' if abs(levels[0])<1e-8 else 'exit' if abs(levels[1])<1e-8 else 'lateral'
    return instant(v,u,pose,side)


def center(poses,opening):
    (l,r),(a,b)=opening['x_m'],opening['y_m']
    spans=segments([v for v,(x,y,_) in enumerate(poses,1) if l<x<r and a<y<b])
    events=[]
    for i,j in spans:
        before=transition(poses,i-1,opening,None,True) if i>1 else None
        after=transition(poses,j,opening,None,False) if j<len(poses) else None
        vmax=max(range(i,j+1),key=lambda v:poses[v-1][1])
        events.append(dict(first=i,last=j,enter=before,leave=after,peak_v=vmax,
                           max_depth_m=poses[vmax-1][1]-a))
    y_peak=max(range(len(poses)),key=lambda v:poses[v][1])
    through=[v for v,(x,y,_) in enumerate(poses,1) if y>b and l<x<r]
    return dict(ranges=spans,events=events,first_inside=spans[0][0] if spans else None,
                peak_v=y_peak+1,maximum_y_m=poses[y_peak][1],maximum_y_minus_entry_m=poses[y_peak][1]-a,
                first_beyond_exit_between_sides_v=through[0] if through else None,
                crossed_from_inside=any(e['leave'] and e['leave']['boundary']=='exit' for e in events),
                final_pose=poses[-1],final_y_minus_entry_m=poses[-1][1]-a,final_to_exit_m=b-poses[-1][1])


def support(i,j,nav):
    missing, mixed, invalid, measured=[],[],[],[]
    for v in range(i,j+1):
        n=nav.get(v)
        if n is None: missing.append(v)
        elif n['executed_support_cells']<=0 or any(n['executed_'+k+'_cells'] for k in
               ('hard','unsupported','expired_prior')): invalid.append(v)
        elif n['executed_prior_cells']: mixed.append(v)
        elif n['executed_support_cells']==n['executed_measured_cells']: measured.append(v)
        else: invalid.append(v)
    return dict(bracket=[i,j],matched=j-i+1-len(missing),entirely_measured=len(measured),
                mixed_or_prior_v=mixed,missing_v=missing,invalid_v=invalid)


def envelope(poses,opening,half,nav):
    geo=[dict(v=v,**geometry(p,half,opening)) for v,p in enumerate(poses,1)]
    spans=segments([r['v'] for r in geo if r['overlap_m2']>EPS])
    cont=continuous(poses,half,opening)
    check(len(spans)==len(cont['events']), 'between-readback event needs separate inspection')
    events=[]
    for (i,j),bounds in zip(spans,cont['events']):
        check([bounds['first_segment'],bounds['last_segment']]==[max(i-1,1),min(j,len(poses)-1)],
              'continuous bracket differs from readbacks')
        part=geo[i-1:j]
        before=transition(poses,i-1,opening,half,True) if i>1 else None
        after=transition(poses,j,opening,half,False) if j<len(poses) else None
        deepest=max(part,key=lambda r:r['penetration_m'])
        narrowest=min(part,key=lambda r:r['section_clearance_m'])
        min_side=bounds['minimum_lateral_clearance_interval_m']
        max_depth=bounds['greatest_depth_interval_m']
        check(min_side[0]<=min_side[1]+EPS and min_side[1]<=narrowest['section_clearance_m']+EPS and
              max_depth[1]+EPS>=max_depth[0]>=deepest['penetration_m']-EPS,'continuous extrema')
        inside=[r['v'] for r in part if r['centre_inside']]
        exit_lead=[r['v'] for r in part if r['y_max_m']>opening['y_m'][1]]
        end=('still_overlapping' if not after else 'withdrew' if after['boundary']=='entrance'
             else 'cleared_exit' if after['boundary']=='exit' else 'left_side')
        crossed=bool(before and before['boundary']=='entrance' and end=='cleared_exit' and inside and
                     min_side[0]>0 and geo[j]['y_min_m']>opening['y_m'][1])
        events.append(dict(first=i,last=j,entry_contact=before,leave_contact=after,end=end,
                           peak_v=deepest['v'],max_sampled_depth_m=deepest['penetration_m'],
                           min_side_v=narrowest['v'],min_sampled_side_m=narrowest['section_clearance_m'],
                           center_inside_ranges=segments(inside),first_leading_beyond_exit_v=exit_lead[0] if exit_lead else None,
                           first_fully_beyond_exit_v=j+1 if crossed else None,continuous=bounds,
                           support=support(max(i-1,1),min(j+1,len(poses)),nav),crossed=crossed))
    selected=sorted({v for i,j in spans for v in range(max(i-1,1),min(j+1,len(poses))+1)})
    return dict(half_m=list(half),positive_overlap_ranges=spans,events=events,final=geo[-1],
                continuous=cont,passed=any(e['crossed'] for e in events),
                keyframes={str(v):geo[v-1] for v in selected})


def audit(p=RUN):
    archive,opening,target,poses,tr,nav,passage=load(p)
    centre=center(poses,opening)
    shapes={k:envelope(poses,opening,half,nav) for k,half in [('body',BODY),('planning',PLAN)]}
    final=poses[-1]
    pos=dist(final[:2],target[:2])
    yaw=abs(remainder(final[2]-target[2],tau))
    goal=passage['arrival']
    check(close(pos,goal['position_error_m']) and close(yaw,goal['yaw_error_rad']) and
          near(final,goal['last_xyyaw']), 'goal error')
    still=all(not (q['signed_m'] or q['turn_rad']) for q in tr[-2:])
    reached=still and all(q['state']=='reached' for q in tr[-2:])
    in_goal=pos<=goal['position_tolerance_m'] and yaw<=goal['yaw_tolerance_rad']
    for k,data in shapes.items():
        gt=passage['passage'][k]
        check([gt['length_m']/2,gt['width_m']/2]==data['half_m'] and
              close(gt['final_rear_beyond_exit_m'],-data['final']['full_clearance_shortfall_m']),
              'registered dimensions or rear clearance')
        data.update(registered_first_entry_v=gt['first_entry_ns']//DT if gt['first_entry_ns'] else None,
                    registered_passed=gt['passed'],registered_agrees=gt['passed']==data['passed'])
    terminal=dict(goal=target,pose=final,error_m=pos,yaw_error_rad=yaw,within_tolerance=in_goal,
                  stationary_two_readbacks=still,stationary_reached_two_readbacks=reached,
                  registered_arrival=goal['confirmed'],registered_goal_ack_ns=goal['audited_at_expected_goal_ns'],
                  last_two_states=[t['state'] for t in tr[-2:]],last_two_source_versions=[t['source_version'] for t in tr[-2:]])
    return dict(archive=archive,opening=opening,center=centre,**shapes,terminal=terminal,
                scope=['仅离线核验 Indoor 仿真实体及网格。预登记的壁面三角形仅作事后几何核验，非在线观测。',
                       '向 +Y 穿过。车体或规划包络与有限狭口有正面积交集才计入，侧余量限于入口和出口之间的截面。',
                       '按实测相邻回读间的直线平移或原地旋转计算。旋转按每段不超过 0.0002 rad 的角度分割，计入弦误差。',
                       '接触时刻由相邻回读内插。stamp_s 沿用原仿真时钟，elapsed_s 以首帧为零。连续上下界按数值顺序。',
                       '穿越要求自入口进入、车心位于有限开区间、连续侧余量有正下界并从出口整车离开。仅车心进入、越出口或全车退回均另计。',
                       '既有场景扫体只核对网格与轨迹绑定，不重跑仿真。到达独立列示原审计结论、目标误差和末两次回读。'])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-reference',action='store_true')
    opt=parser.parse_args()
    report=audit(REFERENCE if opt.check_reference else RUN)
    if opt.check_reference:
        previous=read(WS/'evidence/visual/sensor_geometry.json')
        for k in ('body','planning'):
            check(previous[k]['sampled']['ranges']==report[k]['positive_overlap_ranges'] and
                  previous[k]['continuous']==report[k]['continuous'] and not report[k]['passed'],'reference regression')
        check(report['center']['ranges']==previous['center']['ranges'],'reference center')
        print('sensor01 regression passed. No output written.')
    else:
        OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
        print(OUT,digest(OUT))
    for k in ('body','planning'):
        print(k,report[k]['positive_overlap_ranges'],report[k]['passed'])
    print(report['center'],report['terminal'])
