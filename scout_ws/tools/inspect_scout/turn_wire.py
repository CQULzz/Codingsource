"""Read-only five-topic audit of the recorded Garage turn, without ROS or a GPU.

From scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/turn_wire.py
audit() returns a JSON-compatible dictionary. Only the CLI writes its output.
"""
from collections import Counter, defaultdict
from hashlib import sha256
from itertools import groupby
from math import asin, atan2, cos, degrees, dist, fsum, hypot, pi, remainder, sin, tau
from pathlib import Path
import gzip
import json
import re

import numpy as np
from garage_hits import CDR, check, digest
from grade_run import axes
from grade_control import controller
from ingress_wire import decode


WS=Path(__file__).resolve().parents[2]
TRIAL=WS/'evidence/garage/turn32x24_01'
PROTOCOL=TRIAL.parent/'turn_protocol_01'
RAW=Path('/mnt/data/scout_research_20261219/garage/turn32x24_01')
OUT=WS/'evidence/visual/turn_wire.json'
TICK=100_000_000
N=95
TOPICS=('odom','execution_status','ht','path','navigation_status')
GOAL=[3.2,2.4,0.]
S=.04
INDEX_DIGEST='a29cad95ea667c134fd0262075f71f40ec11fa3dd7406458990090fe1aa883d9'
TRACE_DIGEST='17e40edda713c1d08235527002d996aa63beacead61dc306c61111afff508671'
NAV_DIGEST='1922e34b984fabe298dfb0c6009f633ae7f4427743fdd9330792c57b3b7a0ace'


def read(p):return json.loads(p.read_bytes())
def rows(p):return list(map(json.loads,p.read_bytes().splitlines()))
def select(q,keys):return {k:q[k] for k in keys}
def angle(v):return remainder(v,tau)
def sha(b):return sha256(b).hexdigest()


def check_files():
    paths=[TRIAL/k for k in ('trajectory.jsonl','navigation.jsonl','run.json','finish.log',
              'beams.json','sweep.json','server.log')]
    paths.extend(PROTOCOL/k for k in ('manifest.json','geometry.json','console.log','launch.json','observer.log'))
    paths.extend(RAW/k for k in ('summary.json','records.jsonl','ready.json'))
    hashes={str(p):digest(p) for p in paths}
    launch=read(PROTOCOL/'launch.json')
    run=read(TRIAL/'run.json')
    manifest=read(PROTOCOL/'manifest.json')
    ready=read(RAW/'ready.json')
    summary=read(RAW/'summary.json')
    check(hashes[str(TRIAL/'trajectory.jsonl')]==TRACE_DIGEST and
          hashes[str(TRIAL/'navigation.jsonl')]==NAV_DIGEST and
          hashes[str(RAW/'records.jsonl')]==summary['records_sha256']==INDEX_DIGEST,'unexpected raw evidence')
    check(all(manifest['control_sha256'][f]==hashes[str(PROTOCOL/f)] for f in ('launch.json','geometry.json'))
          and launch['run']==TRIAL.name==manifest['run'] and launch['ok'] and
          launch['arguments']==run['arguments'] and launch['assets_sha256']==run['assets_sha256'] and
          launch['runtime_sha256']==run['code_sha256'] and launch['planner_parameters']['sim_prior']
          and launch['fixed_start_prior_cells']==17393 and list(map(float,run['arguments']['goal'].split(',')))==GOAL,
          'launch or runtime mismatch')
    check(run['domain_id']==ready['domain']==79 and run['localhost_only'] and ready['localhost_only'] and
          set(ready['topics'])==set(TOPICS) and ready['script_sha256']==manifest['auxiliary_sha256']['capture_turn.py']
          and summary['ok'] and summary['stop']=='run_finished' and not summary['gaps']
          and summary['frames']==N and summary['samples']==6*N and summary['last']=={k:N for k in TOPICS},
          'independent observer')
    return hashes


def observation():
    obs,clock=defaultdict(list),defaultdict(dict)
    for q in rows(TRIAL/'navigation.jsonl'):
        t=q['topic']
        if t not in TOPICS+('points',):continue
        obj=q.get('result',q)
        v,r=divmod(obj['stamp_ns'],TICK)
        check(not r and 1<=v<=N,'off clock')
        obs[v,t].append(obj)
        if t in ('points','ht','navigation_status'):
            clock[v][t]=q['received_ns']
    log=(PROTOCOL/'console.log').read_text()
    starts=re.findall(r'^\[INFO\] \[([^]]+)\]: process started with pid \[(\d+)\]',log,re.M)
    stops=re.findall(r'^\[INFO\] \[([^]]+)\]: process has finished cleanly \[pid (\d+)\]',log,re.M)
    check(len(starts)==len(dict(starts))==5 and sorted(starts)==sorted(stops),'process logs')
    scans={}
    for l in log.splitlines():
        if '[scout_perception]: {' not in l:continue
        a=json.loads(l.split('[scout_perception]: ')[1])
        if 'frame' in a:
            check(a['frame'] not in scans,'duplicate perception log')
            scans[a['frame']]=a
    missing=[v for v in range(1,N+1) if not obs[v,'ht']]
    check(missing==[37] and sorted(scans)==list(range(1,N+1)) and
          all(len(obs[v,t])==(2 if t=='execution_status' else 0 if t=='ht' and v==37 else 1)
              for v in range(1,N+1) for t in TOPICS+('points',)),'main record extent')
    for v,s in scans.items():
        check(s['source']=='sim' and v*TICK==s['ns'] and s['points']==obs[v,'points'][0]['points'],'frame or point count')
    error='ValueError: inconsistent frame, source, topics or point count at 3700000000'
    check(error in log and 'collect_timing.py' in log and not (PROTOCOL/'released.json').exists()
          and set(clock[37])=={'points','navigation_status'},'original timing failure')
    timing=dict(original_monitor_passed=False,error=error,failed_at_v=37,missing_main_ht=missing,
                original_release_present=False,main_received_ns_v37=clock[37],v37_source=scans[37]['source'],
                v37_points=scans[37]['points'],v37_main_ht_received_ns=None,processes_finished_cleanly=dict(stops),
                reason='原计时订阅缺第 37 帧 HT。其余帧序、仿真来源、点数与话题齐全。独立订阅不能补原回调时刻。')
    return obs,scans,timing


def grid(raw,stamp,scan,orig,seen,primary):
    """Decode the actual GridMap. Basic layer validity and directional validity are distinct."""
    c=CDR(raw,stamp)
    res,lx,ly,cx,cy,cz,qx,qy,qz,qw=[c.number('d') for _ in range(10)]
    check((res,lx,ly,cz,qx,qy,qz,qw)==(S,S*241,S*241,0.,0.,0.,0.,1.) and
          all(abs(round(x/S)*S-x)<1e-8 for x in (cx,cy)),'geometry')
    keys=[c.string() for _ in range(c.number('I'))]
    basic=[c.string() for _ in range(c.number('I'))]
    check(len(keys)==c.number('I')==20 and len(set(keys))==20 and basic==['h'],'layer layout')
    a={}
    for key in keys:
        dims=[(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
        check(dims==[('column_index',241,241**2),('row_index',241,241)] and c.number('I')==0
              and c.number('I')==241**2,'grid extent')
        a[key]=np.frombuffer(c.take(241**2*4),dtype='<f4').reshape(241,241).T
    check(c.number('H')==c.number('H')==0 and c.at==len(c.data),'circular buffer')
    flags=('me','v','ph','hard','ob','fresh','expired')
    check(all(np.all((a[k]==0)|(a[k]==1)) for k in flags),'nonbinary mask')
    mask=(a['me']==1)&(a['v']==1)&(a['ph']==1)&(a['ob']==0)
    check(all(np.all((a['s'+str(k)][mask]>=0)&(a['s'+str(k)][mask]<=1)) for k in range(8)),'score domain')
    count={k:int(a[k].sum()) for k in flags}
    count['all_eight_valid']=int(mask.sum())
    check(all(scan[j]==count[k] for j,k in [('measured','me'),('scored','all_eight_valid'),('hard','hard'),
            ('fresh','fresh'),('obstacles','ob')]),'perception log vs HT')
    i,j=np.nonzero(a['me'])
    # One fixed world grid. The 241-by-241 windows have descending native x and y axes.
    x=round(cx/S)+120-i
    y=round(cy/S)+120-j
    check(np.all((y>=-1000)&(y<1000)),'union encoding range')
    cells=(x*2000+y).tolist()
    seen.update(cells)
    if orig:
        primary.update(cells)
        check(orig['ht_sha256']==sha(raw) and keys==orig['layers'] and [cx,cy,cz]==orig['center']
              and all(orig[k]==count[k] for k in count if k in orig) and
              orig['measured_union']==len(primary),'primary HT cross-check')
    missing=sorted(seen-primary) if orig and stamp>=38*TICK else []
    check(len(missing)==(12 if stamp>=38*TICK else 0),'primary union difference')
    return dict(primary_union_cells=len(primary) if orig else None,
                missing_in_primary_grid_xy=[[(k+1000)//2000,(k+1000)%2000-1000] for k in missing] if orig else None,center_m=[cx,cy],main_ht_sha256=orig['ht_sha256'] if orig else None,
                main_summary_present=bool(orig),cdr_sha256=sha(raw),measured_union_cells=len(seen),
                measured_m2=round(len(seen)*S**2,4),**count)


def unpack(records,obs,scans,tr):
    counts,seen,wire=Counter(),set(),defaultdict(dict)
    indices=defaultdict(dict)
    primary=set()
    check(len(records)==6*N and len({r['file'] for r in records})==6*N and
          {r['file'] for r in records}=={f.name for f in RAW.glob('*.cdr.gz')},'file inventory')
    for r in records:
        v,t,i=r['version'],r['topic'],r['index']
        ns=v*TICK
        check(1<=v<=N and t in TOPICS and r['file']==f'v{v:03d}_{t}_{i:02d}.cdr.gz'
              and ns==r['stamp_ns']==tr[v-1]['stamp_ns'] and (t,i) not in wire[v],'record identity')
        blob=(RAW/r['file']).read_bytes()
        raw=gzip.decompress(blob)
        check(sha(blob)==r['gzip_sha256'] and len(raw)==r['cdr_bytes'] and sha(raw)==r['cdr_sha256'],
              'file checksum '+r['file'])
        base=obs[v,t][i-1] if obs[v,t] else None
        if t=='ht':
            check(v==counts[t]+1,'HT stream out of order')
            z=grid(raw,ns,scans[v],base,seen,primary)
        else:
            z=decode(raw,t,ns)
            if t.endswith('_status'):check(z==base,'status mismatch')
            if t=='odom':
                check(z['xyz']==base['xyz']==tr[v-1]['odom_xyz'] and z['xyzw']==base['xyzw']==tr[v-1]['odom_xyzw'],
                      'odometry mismatch')
            if t=='path':
                check(len(z)==base['poses'] and z[0][:3]==base['start'] and z[-1][:3]==base['end'] and
                      abs(angle(z[0][3]-base['start_yaw']))<1e-8 and abs(angle(z[-1][3]-base['end_yaw']))<1e-8 and
                      abs(fsum(dist(a[:2],b[:2]) for a,b in zip(z,z[1:]))-base['length_xy_m'])<1e-8,
                      'path mismatch')
        wire[v][t,i]=z
        indices[v][f'{t}_{i}']=select(r,('file','cdr_sha256','gzip_sha256','cdr_bytes'))
        counts[t]+=1
    check(counts==Counter({k:N*(2 if k=='execution_status' else 1) for k in TOPICS}) and
          all(len(w)==6 for w in wire.values()) and len(wire)==N,'coverage')
    return wire,indices,dict(counts)


def attitude(q):
    x,y,z,w=q
    check(abs(hypot(*q)-1)<1e-10,'unit quaternion')
    return [atan2(2*(w*x+y*z),1-2*(x*x+y*y)),asin(2*(w*y-z*x)),atan2(2*(w*z+x*y),1-2*(y*y+z*z))]


def support(n,prefix):
    d={k:n[prefix+'_'+k+'_cells'] for k in ('support','measured','prior','hard','unsupported','expired_prior')}
    check(d['support']==d['measured']+d['prior']>0 and not any(d[k] for k in ('hard','unsupported','expired_prior')),
          'invalid support')
    d['source']='prior_only' if not d['measured'] else 'mixed' if d['prior'] else 'measured_only'
    return d


def frame(v,tr,wire,indices,normal):
    q,w=tr[v-1],wire[v]
    n,odom,path,ht,ex,ack=[w[k,1] for k in ('navigation_status','odom','path','ht','execution_status')]+[w['execution_status',2]]
    rpy=[q[k] for k in ('roll','pitch','yaw')]
    er=max(dist(attitude(quat),rpy) for quat in (odom['xyzw'],q['entity_xyzw']))
    xyz=odom['xyz'];pose=q['odom_xyyaw'];fwd,up,lower=axes(q)
    check(er<1e-9 and dist(up,normal)<1e-8 and dist(xyz,[q['x']-40.,q['y']-39.,q['z']])<1e-8
          and dist(xyz,[q['map_x'],q['map_y'],q['z']])<1e-9 and dist(pose,[*xyz[:2],q['yaw']])<1e-9,
          'attitude or coordinate transformation')
    check(n['map_ns']==n['plan_ns']==v*TICK and n['ok'] and n['path_poses']==len(path)==len(n['word'])+1
          and n['version']==v and n['measured_cells']==ht['measured_union_cells'] and
          n['measured_m2']==ht['measured_m2'] and n['target']==GOAL and
          n['prior_cells']==17393 and n['prior_gates']+n['scored_gates']==n['directional_gates'] and
          dist(n['measured_pose'][:3],pose)<1e-9 and dist(path[0][:2],pose[:2])<1e-9
          and abs(angle(path[0][3]-pose[2]))<1e-9 and dist([*path[-1][:2],path[-1][3]],n['planned_end'])<1e-8,
          'matched map, odometry, path and navigation')
    check(dist(ex['entity_xyyaw'],pose)<1e-8 and dist(ack['entity_xyyaw'],pose)<1e-8 and
          ex['state']==q['state'] and ex['reason']==q['reason'] and ex['nav_ack_ns']==q['nav_ack_ns'] and
          ex['path_stamp_ns']==q['source_plan_ns'] and ack['path_stamp_ns']==v*TICK,
          'execution_status pair '+str(v))
    d,a=q['signed_m'],q['turn_rad']
    incoming=None
    if v>1:
        last=tr[v-2]
        delta=[b-a for a,b in zip(last['odom_xyz'],xyz)]
        xy=hypot(*delta[:2])
        forward=axes(last)[0]
        err=dist(delta,[d*u for u in forward])
        check(q['source_version']==ex['source_version']==v-1 and q['source_plan_ns']==q['nav_ack_ns']==(v-1)*TICK
              and err<1e-8 and abs(angle(rpy[2]-last['yaw']-a))<1e-8 and ((d>0 and not a) or (a<0 and not d)),
              'actual motion and authority')
        bearing=degrees(atan2(delta[1],delta[0])) if d else None
        role='pivot'
        if d:
            axis=abs(degrees(angle(atan2(delta[1],delta[0])-atan2(normal[1],normal[0]))))
            role='cross' if abs(axis-90.)<=15 else 'down' if axis<=15 else 'up' if axis>=165 else 'oblique'
        incoming=dict(from_v=v-1,to_v=v,delta_xyz_m=delta,xy_m=xy,xyz_m=hypot(*delta),bearing_deg=bearing,
                      kind=role,step_error_m=err)
    ctrl=None
    if v<N:
        b=tr[v]
        cmd=controller(q,[[x,y,h] for x,y,z,h in path],n['word'],1)
        ctrl=dict(to_v=v+1,selected=cmd['selected'],signed_m=cmd['signed_m'],turn_rad=cmd['turn_rad'],
                  signed_error_m=cmd['signed_m']-b['signed_m'],turn_error_rad=cmd['turn_rad']-b['turn_rad'])
        check(abs(ctrl['signed_error_m'])<1e-10 and abs(ctrl['turn_error_rad'])<1e-10
              and ctrl['selected']==wire[v+1]['execution_status',1]['waypoint'],'controller mismatch')
    return dict(v=v,stamp_ns=v*TICK,pose=pose,xyz=xyz,world_xyz=[q[k] for k in 'xyz'],rpy_rad=rpy,
                rpy_deg=list(map(degrees,rpy)),quaternion_error_rad=er,
                prism_min_radius_lower_bound_m=lower,prior_center_distance_m=hypot(*pose[:2]),
                signed_m=d,turn_rad=a,source_version=q['source_version'],nav_ack_ns=q['nav_ack_ns'],
                cloud_sha256=q['cloud_sha256'],points=q['points'],nav=select(n,(
                'version','map_ns','plan_ns','ok','at_final_goal','target','status','prefix_source','prior_checks',
                'path_m','word','planned_end','directional_gates','scored_gates','remaining_goal_m','remaining_goal_yaw',
                'measured_cells','measured_m2')),executed_support=support(n,'executed'),planned_support=support(n,'swept'),
                prior_gates=n['prior_gates'],path_poses=len(path),ht=ht,incoming=incoming,next_control=ctrl,
                execution_status=[ex,ack],files=indices[v])


def motion(frames):
    legs=[]
    for (kind,heading),group in groupby(frames[1:],lambda r:(r['incoming']['kind'],
            round(r['incoming']['bearing_deg'],5) if r['signed_m'] else None)):
        group=list(group)
        start=frames[group[0]['v']-2]
        last=group[-1]
        legs.append(dict(from_v=start['v'],first_readback=group[0]['v'],to_v=last['v'],steps=len(group),
                         kind=kind,bearing_deg=heading,from_xyz=start['xyz'],to_xyz=last['xyz'],
                         xy_m=fsum(r['incoming']['xy_m'] for r in group),
                         xyz_m=fsum(r['incoming']['xyz_m'] for r in group),
                         dz_m=last['xyz'][2]-start['xyz'][2],start_rpy_deg=start['rpy_deg'],end_rpy_deg=last['rpy_deg']))
    check([r['kind'] for r in legs]==['pivot','oblique','pivot','oblique','pivot','cross'] and
          [r['to_v'] for r in legs]==[8,56,59,83,87,95] and
          [r['bearing_deg'] for r in legs[1::2]]==[45.,26.56505,0.],'actual travel segments')
    prior={name:[q['v'] for q in frames if predicate(q)] for name,predicate in (
          ('executed_prior_only',lambda q:q['executed_support']['source']=='prior_only'),
          ('executed_mixed',lambda q:q['executed_support']['source']=='mixed'),
          ('executed_direct_only',lambda q:q['executed_support']['source']=='measured_only'),
          ('gates_using_prior',lambda q:q['prior_gates']>0),('planned_with_prior',lambda q:q['planned_support']['prior']>0))}
    check(prior['executed_prior_only']==[1,2,3,8,9,10,11] and prior['executed_direct_only']==list(range(32,96))
          and prior['gates_using_prior']==list(range(1,19)) and prior['planned_with_prior']==list(range(1,31)),
          'support windows')
    return dict(segments=legs,translation_steps=sum(r['signed_m']>0 for r in frames),
                pivot_steps=sum(r['turn_rad']<0 for r in frames),xy_m=fsum(l['xy_m'] for l in legs),
                xyz_m=fsum(l['xyz_m'] for l in legs),delta_z_m=frames[-1]['xyz'][2]-frames[0]['xyz'][2],
                net_yaw_deg=degrees(fsum(q['turn_rad'] for q in frames)),
                roll_range_deg=[min(r['rpy_deg'][0] for r in frames),max(r['rpy_deg'][0] for r in frames)],
                first_center_outside_v=next(q['v'] for q in frames if q['prior_center_distance_m']>3+1e-9),
                first_prism_certified_outside_v=next(q['v'] for q in frames if q['prism_min_radius_lower_bound_m']>3+1e-9),
                final_prism_min_radius_lower_bound_m=frames[-1]['prism_min_radius_lower_bound_m'],
                prior=prior,first_down_then_cross=None,grade_axis_tolerance_deg=15,
                max_step_error_m=max(r['incoming']['step_error_m'] for r in frames[1:]),
                max_rpy_error_rad=max(r['quaternion_error_rad'] for r in frames))


def audit():
    hashes=check_files()
    obs,scans,timing=observation()
    tr=rows(TRIAL/'trajectory.jsonl')
    check(len(tr)==N and all(q['stamp_ns']==v*TICK and q['points']==scans[v]['points']
                             for v,q in enumerate(tr,1)),'trajectory stamps')
    wire,indices,counts=unpack(rows(RAW/'records.jsonl'),obs,scans,tr)
    normal=read(PROTOCOL/'geometry.json')['primary']['deck_normal']
    frames=[frame(v,tr,wire,indices,normal) for v in range(1,N+1)]
    m=motion(frames)
    finish=json.loads((TRIAL/'finish.log').read_text().removeprefix('GARAGE_DONE '))
    z=frames[-1]
    check(finish['reason']=='at_final_goal' and finish['frames']==N and finish['at_final_goal']
          and finish['stamp_ns']==finish['nav_ack_ns']==N*TICK and
          finish['map_xyz']==z['xyz'] and finish['rpy']==z['rpy_rad'] and
          [q['v'] for q in frames if q['nav']['at_final_goal']]==[N] and dist(z['pose'],GOAL)<1e-8
          and z['path_poses']==1 and z['signed_m']>0 and not z['nav']['word'],'terminal goal')
    sweep,beams=read(TRIAL/'sweep.json'),read(TRIAL/'beams.json')
    check(beams['trajectory_sha256']==sweep['trajectory_sha256']==TRACE_DIGEST and
          sweep['mesh_sha256']==beams['mesh_sha256']==read(PROTOCOL/'geometry.json')['mesh_sha256'] and
          abs(sweep['distance_m']-m['xyz_m'])<1e-9 and abs(sweep['delta_z_m']-m['delta_z_m'])<1e-9 and
          sweep['ok'] and beams['ok'] and beams['checked_hits']==855 and not beams['flagged_hits'],
          'archived geometry and sampled beam report')
    capture=dict(counts=counts,samples=sum(counts.values()),frames=N,main_ht_matched=N-1,
                 raw_hashes_checked=sum(counts.values()),gzip_hashes_checked=sum(counts.values()),
                 path_poses=sum(f['path_poses'] for f in frames),matched_controls=N-1,
                 max_signed_error_m=max(abs(r['next_control']['signed_error_m']) for r in frames[:-1]),
                 max_turn_error_rad=max(abs(r['next_control']['turn_error_rad']) for r in frames[:-1]),
                 measured_union_cells=z['ht']['measured_union_cells'],measured_m2=z['ht']['measured_m2'],
                 full_ht_stream=True,main_monitor_complete=False,execution_reports_per_stamp=2,
                 primary_union_final=z['ht']['primary_union_cells'],primary_shortfall_frames=[38,95],
                 primary_shortfall_cells=len(z['ht']['missing_in_primary_grid_xy']),primary_shortfall_m2=.0192,
                 only_measured_in_v37_grid_xy=z['ht']['missing_in_primary_grid_xy'])
    check(all(q['ht']['missing_in_primary_grid_xy']==capture['only_measured_in_v37_grid_xy']
              for q in frames[37:]),'different missing cells')
    check(capture['path_poses']==1372 and capture['measured_union_cells']==52005,'wire totals')
    terminal=dict(finish=finish,goal=GOAL,position_error_m=dist(z['pose'][:2],GOAL[:2]),
                  heading_error_rad=abs(angle(z['pose'][2]-GOAL[2])),at_final_goal=z['nav']['at_final_goal'],
                  arrival_v=N,stationary_followup_available=False,last_readback_signed_m=z['signed_m'],
                  executed_support=z['executed_support'],static_plan_support=z['planned_support'])
    check(hashes==check_files(),'archive changed during audit')
    return dict(run=TRIAL.name,source_sha256=hashes,capture=capture,timing=timing,motion=m,
                frames=frames,terminal=terminal,archived_sweep=sweep,archived_beams=beams,
                scope=['按原始五话题 CDR 逐包核对。主订阅缺第 37 帧 HT，未补回调时间，原计时审计失败。',
                       '按原始 Path 和当前姿态计算下一次控制，实驶 94 个间隔。第 95 帧同戳确认终点，没有再采一帧静止回读。',
                       '高度取实体与里程计。横滚、俯仰和航向由四元数复算。按原生坡面法线及 15° 范围区分斜行、正下与横坡。',
                       '车心和含余量的三维规划包络离开先验分开计。包络半径用迎向原点的投影下界。执行支撑、整段规划支撑与方向门分别计列。',
                       '扫体和抽样束引用已绑定同一轨迹的存档结果。无仿真复跑，不验证轮胎接触动力学。'])


if __name__=='__main__':
    report=audit()
    OUT.write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(OUT,digest(OUT))
    print(report['capture'])
