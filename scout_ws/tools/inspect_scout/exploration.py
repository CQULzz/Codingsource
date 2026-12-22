"""Plot recorded Gazebo exploration decisions and measured area. No ROS imports.

From scout_ws, for a completed trial:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/exploration.py indoor_explorewire01
"""
import argparse
from collections import Counter, defaultdict
import json
from math import ceil, cos, degrees, dist, floor, isclose, log10, pi, sin
from pathlib import Path

from draw import (Page, WS, OUT, S, INK, MUTED, TRACK, GOAL, ACCENT, PATH,
                  require, sha)

LINE = '#D3E0E6'
PRIOR = '#74859B'
MISSING = '#81909A'
REVERSE = '#007987'


def pair_close(a, b):
    return dist(a[:2], b[:2]) < 1e-5


def load(trial):
    require(trial == Path(trial).name and trial not in ('.', '..'), 'expected a trial name')
    folder = WS / 'evidence/sim' / trial
    files = {k: folder / k for k in ('cmd.json', 'trajectory.jsonl', 'audit.jsonl',
                                     'result.json', 'sweep.json')}
    cmd = json.loads(files['cmd.json'].read_text())
    require('exploration.launch.py' in cmd and not any(s.startswith('goal:=') for s in cmd),
            'not autonomous exploration')
    scene = next(x.split(':=')[1] for x in cmd if x.startswith('scene:='))
    sweep = json.loads(files['sweep.json'].read_text())
    require(sha(files['trajectory.jsonl']) == sweep['trajectory_sha256'], 'trajectory hash')
    traj = list(map(json.loads, files['trajectory.jsonl'].open()))
    stamps = [t['stamp_ns'] for t in traj]
    require(len(stamps) == sweep['poses'] and stamps == sorted(set(stamps))
            and [stamps[0], stamps[-1]] == sweep['checked_stamp_range_ns'], 'time order')
    tracks = {t['stamp_ns']: t for t in traj}
    streams = defaultdict(dict)
    for event in map(json.loads, files['audit.jsonl'].open()):
        topic = event['topic']
        if topic not in ('navigation_status', 'goal', 'ht', 'odom', 'points', 'path'):
            continue
        row = event.get('result', event)
        ns = row['stamp_ns']
        require(ns not in streams[topic], f'duplicate {topic} at {ns}')
        require(row.get('frame', 'map') == 'map', 'unexpected frame')
        streams[topic][ns] = row
    nav = streams['navigation_status']
    require(nav and list(nav) == sorted(nav) and nav.keys() <= tracks.keys(), 'navigation order')
    prev_cells = 0
    previous = None
    visits = []
    samples = []
    spatial = {}
    distance = 0.
    for i, t in enumerate(traj):
        ns = t['stamp_ns']
        pose = [t['x'], t['y'], t['yaw']]
        require(pair_close(pose, t['odom_xyyaw']) and
                abs((pose[2]-t['odom_xyyaw'][2]+pi)%(2*pi)-pi) < 1e-5, 'entity/odometry')
        require(pair_close(pose, streams['odom'][ns]['xyz']), 'odom sync')
        if ns in streams['points']:
            require(streams['points'][ns]['points'] == t['points'], 'cloud count')
        else:
            require(t['points']>0 and len(t['cloud_sha256'])==64, 'no source cloud evidence')
        if i:
            ack = t['nav_ack_ns']
            require(ack == t['source_plan_ns'] and ack < ns and ack in nav and
                    t.get('source_version') == nav[ack]['version'], 'execution ack')
            d = dist(pose[:2], samples[-1]['pose'][:2])
            require(abs(d-abs(t['signed_m'])) < 1e-5, 'step length mismatch')
            distance += d
        sample = dict(stamp_ns=ns, pose=pose, state=t['state'], executed_m=distance,
                      signed_m=t['signed_m'], turn_rad=t['turn_rad'],
                      nav_ack_ns=t['nav_ack_ns'], source_version=t.get('source_version'),
                      status=None, target=None, measured_m2=None, goal_id=None)
        samples.append(sample)
        if t['state']=='reached':
            goal=nav[t['nav_ack_ns']]['target']
            require(goal and pair_close(goal,pose) and
                    abs((goal[2]-pose[2]+pi)%(2*pi)-pi)<1e-5, 'reached pose')
            sample['arrived_id']=spatial[tuple(goal)]
            episode=next(v for v in reversed(visits) if v['id']==sample['arrived_id'])
            episode.setdefault('arrived_ns',ns)
        if ns not in nav:
            previous = None
            continue
        n = nav[ns]
        require(ns in streams['ht'] and isclose(streams['ht'][ns]['resolution'], S,
                                               abs_tol=1e-8), 'HT sync')
        require(n['map_ns'] == ns and n['plan_ns'] >= ns and
                pair_close(n['measured_pose'], pose), 'planner sync')
        require(n['measured_cells'] >= prev_cells and
                abs(n['measured_m2'] - n['measured_cells'] * S**2) < 5.1e-6,
                'measured area mismatch')
        prev_cells = n['measured_cells']
        require(n['measured_cells'] >= streams['ht'][ns]['me'], 'coverage below current count')
        path = streams['path'][n['plan_ns']]
        require(path['poses'] == n['path_poses'] and bool(path['poses']) == bool(n['ok']),
                'path status mismatch')
        target = n['target']
        if target is not None:
            require(pair_close(target, streams['goal'][ns]['xyz']), 'goal disagreement')
            if n['ok']:
                require(pair_close(target, path['end']) and pair_close(pose, path['start']),
                        'path endpoints')
        if n['ok']:
            require(target is not None, 'verified exploration path lacks target')
            identity = tuple(target)
            gid = spatial.setdefault(identity, len(spatial)+1)
            if previous != identity or (n.get('decision_id') is not None and
                                        visits[-1].get('decision_id')!=n['decision_id']):
                decision=dict(id=gid, stamp_ns=ns, target=target, plan_ns=n['plan_ns'],
                              measured_m2=n['measured_m2'], path_m=n['path_m'])
                decision.update({k:n.get(k) for k in ('goal_type','bootstrap','decision_id',
                    'decision_status','decision_version','exploration_candidates','prior_checks',
                    'swept_prior_only_m2','successor','continuation_trials','verified_continuations',
                    'exploration_choice','last_feedback')})
                if n.get('decision_version') is not None:
                    require(n['decision_version']==n['version'] and
                            n['decision_status']=='selected', 'stale exploration choice')
                    require(n['verified_continuations'] <= n['continuation_trials'] and
                            n['bootstrap'] == (n['goal_type']=='bootstrap'), 'decision fields')
                    choice=n['exploration_choice']
                    require(pair_close([v*S for v in choice['end'][:2]],target) and
                            bool(choice['next_goal'])==bool(n['successor']), 'choice mismatch')
                visits.append(decision)
            sample['goal_id'] = gid
            previous = identity
        else:
            previous = None
        sample.update({k:n[k] for k in ('version','status','target','measured_cells','measured_m2',
                                         'observed_m2','prior_cells','prior_checks','path_m','ok')})
        sample.update({k:n.get(k) for k in ('executed_prior_only_m2','exploration_candidates',
                           'continuation_trials','swept_prior_only_m2','bootstrap','decision_id',
                           'goal_type','verified_continuations','successor','decision_version')})
    require(abs(distance - sweep['distance_m']) < 1e-4, 'sweep distance')
    prior = {n['prior_cells'] for n in nav.values()}
    require(len(prior)==1, 'starting prior changed')
    # Check whole cells of the fixed 3 m disk, independent of measured area.
    x0,y0 = samples[0]['pose'][:2]
    eligible = sum((abs(i*S-x0)+S/2)**2+(abs(j*S-y0)+S/2)**2 <= 9+1e-12
                   for i in range(round(x0/S)-76,round(x0/S)+77)
                   for j in range(round(y0/S)-76,round(y0/S)+77))
    require(prior == {eligible}, 'prior differs from fixed whole-cell disk')
    areas = [n['measured_m2'] for n in nav.values()]
    return dict(trial=trial, scene=scene, distance_m=distance, prior_cells=eligible,
                reverse_m=sum(max(-t['signed_m'],0.) for t in traj),
                max_radius_m=max(dist(q['pose'][:2],(x0,y0)) for q in samples),
                missing_ht_ns=sorted(tracks.keys()-streams['ht'].keys()),
                missing_audit_points_ns=sorted(tracks.keys()-streams['points'].keys()),
                arrivals=[(q['stamp_ns'],q['arrived_id']) for q in samples if 'arrived_id' in q],
                checked_inputs={k:sha(v) for k,v in files.items()},
                termination=json.loads(files['result.json'].read_text()),
                trajectory_poses=len(traj), unique_cloud_hashes=len({t['cloud_sha256'] for t in traj}),
                nav_reports=len(nav), missing_nav_ns=sorted(tracks.keys()-nav.keys()),
                statuses=dict(Counter(n['status'] for n in nav.values())),
                initial_measured_m2=areas[0], final_measured_m2=areas[-1],
                added_measured_m2=round(areas[-1]-areas[0],5),
                goals=[dict(id=v, pose=list(k)) for k,v in spatial.items()],
                target_episodes=visits, samples=samples)


def nice(v):
    p = 10**floor(log10(v))
    return next(i*p for i in (1, 2, 2.5, 5, 10) if i*p >= v)


def color(gid):
    return (GOAL, '#7749A5', '#8B4B18', '#236395')[(gid-1)%4]


def overview(p,result,pt):
    """Equal-aspect inset. The reference circle has 3 m radius at the first center."""
    rows=result['samples']
    points=[q['pose'] for q in rows]
    x0,y0=points[0][:2]
    # Keep the detail map free of obscured trajectory or goal symbols.
    full=points+[g['pose'] for g in result['goals']]
    choices=[(586,774),(586,408),(222,408),(222,774)]
    def clearance(center):
        return min(max(abs(pt(q)[0]-center[0]),abs(pt(q)[1]-center[1])) for q in full)
    cx,cy=max(choices,key=clearance)
    require(clearance((cx,cy))>122,'no clear inset corner')
    cy-=10
    scale=76/max(3.,result['max_radius_m'])
    def loc(q):
        return round(cx+(q[0]-x0)*scale),round(cy-(q[1]-y0)*scale)
    p.d.rectangle((cx-101,cy-90,cx+101,cy+115),fill='white',outline=LINE,width=2)
    r=3*scale
    p.rule(cx-r,cy,cx+r,LINE,1)
    p.d.line((cx,cy-r,cx,cy+r),fill=LINE,width=1)
    for angle in range(0,360,9):
        p.d.arc((cx-r,cy-r,cx+r,cy+r),angle,angle+6,fill=PRIOR,width=3)
    for a,b in zip(rows,rows[1:]):
        p.d.line((loc(a['pose']),loc(b['pose'])),fill=REVERSE if b['signed_m']<0 else TRACK,width=4)
    p.dot((cx,cy),4,'white',TRACK,2)
    for g in result['goals']:
        p.dot(loc(g['pose']),5,color(g['id']),'white',1)
    p.label(cx,cy+95,'起点先验  /  半径 3 m',18,INK,'Medium','mm')


def map_panel(p, result):
    samples, goals = result['samples'], result['goals']
    points = [q['pose'] for q in samples]
    x0,y0 = points[0][:2]
    left,top,size=108,294,594
    zoom=bool(goals) and result['distance_m']>1e-6
    if zoom:
        xs,ys,_=zip(*(points+[g['pose'] for g in goals]))
        x0,y0=(max(xs)+min(xs))/2,(max(ys)+min(ys))/2
        r=max(1.05, (max(xs)-min(xs))*.75, (max(ys)-min(ys))*.75)
    else:
        r=max([3.45]+[max(abs(x-x0),abs(y-y0))*1.15 for x,y,_ in
                      points+[g['pose'] for g in goals]])
    scale=size/2/r
    def pt(q):
        return round(left+size/2+(q[0]-x0)*scale),round(top+size/2-(q[1]-y0)*scale)
    p.label(72,222,'实体轨迹与已选目标',32,INK,'Bold')
    p.label(88,269,'y / m',21,MUTED,anchor='rm')
    p.d.rectangle((left,top,left+size,top+size),fill='#F5F8FA',outline=LINE,width=2)
    step=nice(r/3.5)
    for k in range(ceil((x0-r)/step),floor((x0+r)/step)+1):
        x,_=pt((k*step,y0))
        p.d.line((x,top,x,top+size),fill=LINE,width=2)
        p.label(x,top+size+25,f'{k*step:g}',20,MUTED,anchor='mm')
    for k in range(ceil((y0-r)/step),floor((y0+r)/step)+1):
        _,y=pt((x0,k*step))
        p.rule(left,y,left+size,LINE,2)
        p.label(left-17,y,f'{k*step:g}',20,MUTED,anchor='rm')
    p.label(left+size/2,top+size+58,'x / m',22,MUTED,anchor='mm')
    if not zoom:
        box=pt((x0-3,y0+3))+pt((x0+3,y0-3))
        for deg in range(0,360,6):
            p.d.arc(box,deg,deg+3.5,fill=PRIOR,width=3)
    path=[pt(q) for q in points]
    if result['distance_m']>1e-6:
        p.d.line(path,fill='white',width=11)
        for a,b,q in zip(path,path[1:],samples[1:]):
            p.d.line([a,b],fill=REVERSE if q['signed_m']<0 else TRACK,width=6)
        for xy,q in zip(path,samples):
            p.dot(xy,4,REVERSE if q['signed_m']<0 else TRACK,'white',1)
        p.dot(path[0],9,'white',TRACK,4)
        p.label(path[0][0],path[0][1]+40,'起点',22,TRACK,'Medium','mm')
    else:
        x,y=path[0]
        p.label(x,y+49,f'{len(points)} 条位置记录重合',23,TRACK,'Medium','mm')
    x,y=path[-1]
    p.dot((x,y),10,TRACK)
    yaw=points[-1][2]
    if not result['reverse_m']:
        p.arrow((x,y),(x+52*cos(yaw),y-52*sin(yaw)),TRACK,5,14)
    for g in goals:
        x,y=pt(g['pose'])
        c=color(g['id'])
        p.dot((x,y),17,c)
        p.label(x,y-1,g['id'],19,'white','Bold','mm')
        if len(goals)==2:
            dx,dy=(0,-100) if g['id']==1 else (-62,105)
            p.d.line((x,y+(-20 if dy<0 else 20),x+dx,y+dy+(-25 if dy>0 else 25)),fill=c,width=2)
            gx,gy,gyaw=g['pose']
            p.label(x+dx,y+dy,f'({gx:.2f}, {gy:.2f}) m',22,c,'Bold','mm')
            p.label(x+dx,y+dy+(-33 if dy<0 else 33),
                    f"目标 {g['id']}   /   {degrees(gyaw):.1f}°",22,c,'Medium','mm')
    p.d.line((86,1002,126,1002),fill=TRACK,width=5)
    if result['reverse_m']:
        p.label(138,1002,'前进',22,MUTED)
        p.rule(217,1002,257,REVERSE,5)
        p.label(269,1002,'倒车',22,MUTED)
    else:
        p.label(138,1002,'实体位置与末端朝向',22,MUTED)
    if zoom:
        p.label(384,1002,f"距起点最远 {result['max_radius_m']:.3f} m",22,MUTED)
        if len(result['target_episodes'])>=3:
            overview(p,result,pt)
    else:
        for x in (396,418):
            p.rule(x,1002,x+14,PRIOR,3)
        p.label(448,1002,'起点 3 m 先验边界',22,MUTED)


def charts(p, result):
    rows=result['samples']
    t0,t1=[q['stamp_ns']*1e-9 for q in (rows[0],rows[-1])]
    left,right,top,bottom=884,1740,329,652
    def tx(t):
        return left+(t-t0)/(t1-t0)*(right-left)
    def xp(q):
        return tx(q['stamp_ns']*1e-9)
    areas=[q['measured_m2'] for q in rows if q['measured_m2'] is not None]
    step=nice(max(areas+[.2])/4.6)
    ymax=ceil(max(areas+[.2])*1.08/step)*step
    def yp(value):
        return bottom-value/ymax*(bottom-top)
    p.label(811,222,'累计实测地面面积',32,INK,'Bold')
    p.label(1745,222,f"首帧 {areas[0]:.4f} m²   /   新增 {result['added_measured_m2']:.4f} m²",25,ACCENT,'Medium','rm')
    p.label(left-17,285,'m²',23,MUTED,anchor='rm')
    for k in range(round(ymax/step)+1):
        y=yp(k*step)
        p.rule(left,y,right,LINE)
        p.label(left-16,y,f'{k*step:g}',22,MUTED,anchor='rm')
    time_step=nice((t1-t0)/8.5)
    for k in range(ceil(t0/time_step-1e-7),floor(t1/time_step+1e-7)+1):
        x=tx(k*time_step)
        p.d.line((x,top,x,bottom),fill=LINE,width=1)
        p.label(x,bottom+27,f'{k*time_step:g}',22,MUTED,anchor='mm')
    p.label((left+right)/2,bottom+66,'仿真时间 / s',22,MUTED,anchor='mm')
    last=None
    for q in rows:
        if q['measured_m2'] is None:
            last=None
            continue
        x,y=xp(q),yp(q['measured_m2'])
        if last is not None:
            p.d.line([last,(x,last[1]),(x,y)],fill=ACCENT,width=4)
        p.dot((x,y),6 if len(rows)<45 else 3,ACCENT,'white',1)
        last=x,y
    good=[q for q in rows if q['measured_m2'] is not None]
    q=good[-1]
    p.label(xp(q),yp(q['measured_m2'])-26,f"{q['measured_m2']:.4f} m²",24,ACCENT,'Bold','rm')
    for b in result['target_episodes'][1:]:
        x=tx(b['stamp_ns']*1e-9)
        p.d.line((x,top,x,bottom),fill=color(b['id']),width=2)
        p.dot((x,top-27),16,color(b['id']))
        p.label(x,top-28,b['id'],18,'white','Bold','mm')
    p.label(811,783,'按仿真时间排列的目标选择',30,INK,'Bold')
    p.rule(left,853,right,LINE,3)
    spacing=(right-left)/len(rows)
    rad=min(13,max(3,int(spacing*.32)))
    for q in rows:
        x=xp(q)
        if q['status'] is None:
            p.dot((x,853),rad,'white',MISSING,3)
        elif q['goal_id'] is None:
            for sign in (-1,1):
                p.d.line((x-rad,853-rad*sign,x+rad,853+rad*sign),fill=PATH,width=4)
        else:
            c=color(q['goal_id'])
            p.dot((x,853),rad,c,c,1)
            if rad>=10:
                p.label(x,852,q['goal_id'],17,'white','Bold','mm')
    for k in range(ceil(t0/time_step-1e-7),floor(t1/time_step+1e-7)+1):
        p.label(tx(k*time_step),898,f'{k*time_step:g}',21,MUTED,anchor='mm')
    p.label(right+34,898,'s',20,MUTED)
    key=850
    if any(q.get('ok') is False for q in rows):
        p.label(key,952,'×',36,PATH,'Bold','mm')
        p.label(key+22,952,'无可执行目标',22,MUTED)
        key+=216
    if len(result['target_episodes'])<=3:
        for q in result['target_episodes']:
            p.dot((key,952),10,color(q['id']))
            p.label(key+20,952,f"{q['stamp_ns']*1e-9:g} s 选出目标 {q['id']}",22,MUTED)
            key+=225
    else:
        p.label(key,952,'颜色及编号对应下方逐次决策记录',22,MUTED)
        key+=390
    if result['missing_nav_ns']:
        p.dot((key,952),10,'white',MISSING,3)
        p.label(key+23,952,'无导航回执',22,MUTED)
    if list(result['statuses'])==['no_predicted_frontier']:
        text=f"全部 {result['nav_reports']} 次规划均未找到预测前沿，未下发路径。"
    elif len(result['target_episodes'])>=3:
        text=f"新选点 {len(result['target_episodes'])} 次，复核已有路径 {result['statuses'].get('revalidated',0)} 次。"
        if result['missing_nav_ns']==[rows[-1]['stamp_ns']]:
            text+=f"末次面积记录在 {good[-1]['stamp_ns']*1e-9:g} s。"
    elif len(result['arrivals'])==2:
        text='，'.join(f'{ts*1e-9:g} s 到达目标 {gid}' for ts,gid in result['arrivals'])+'。'
        if result['max_radius_m']<3:
            text+='车心全程在 3 m 先验范围内。'
    else:
        text=f"共 {result['nav_reports']} 次规划，{sum(bool(q.get('ok')) for q in rows)} 次有路径，选中 {len(result['goals'])} 个不同目标位姿。"
    p.label(815,1002,text,23,INK,'Medium')


def decision_table(p,result):
    episodes=result['target_episodes']
    cols=[100,225,476,712,885,1070,1280,1490,1670]
    p.label(73,1096,'逐次选点与到达记录',31,INK,'Bold')
    p.label(1765,1096,'时间取仿真时钟，到达以实体执行回执为准',23,MUTED,'Medium','rm')
    for x,t in zip(cols,['目标','来源','目标 (x, y) / m','朝向 / °','选点 / s','到达 / s',
                         '候选数','后继尝试','核验通过']):
        p.label(x,1154,t,22,MUTED,'Medium','mm')
    p.rule(72,1182,1770)
    y=1182
    for e in episodes:
        y+=31
        gx,gy,gyaw=e['target']
        source={'bootstrap':'启动选点','hub':'路网枢纽'}.get(e.get('goal_type'),'未记录')
        when=e.get('arrived_ns')
        vals=[e['id'],source,f'({gx:.2f}, {gy:.2f})',f'{degrees(gyaw):.1f}',
              f"{e['plan_ns']*1e-9:.1f}",f'{when*1e-9:.1f}' if when else '未回报',
              e.get('exploration_candidates'),e.get('continuation_trials'),e.get('verified_continuations')]
        p.dot((cols[0],y),16,color(e['id']))
        for i,(x,t) in enumerate(zip(cols,vals)):
            p.label(x,y-1,'未记录' if t is None else t,20 if i==0 else 23,
                    'white' if i==0 else INK,'Medium','mm')
        y+=31
        p.rule(72,y,1770,LINE,1)
    if all(q.get('continuation_trials')==q.get('verified_continuations')==0 and
           q.get('successor') is None for q in episodes):
        p.label(73,y+44,'本轮没有尝试规划后继目标。连续到达来自逐次选点，无法据此评价双目标策略。',23,INK,'Medium')
    else:
        p.label(73,y+44,'后继尝试和核验通过按每次新决策计数。通过核验的后继方案仍需后续执行回执才能计为到达。',23,INK,'Medium')
    return y+86


def render(result):
    extended=len(result['target_episodes'])>=3
    p=Page(1840,1409+62*len(result['target_episodes']) if extended else 1190)
    label=result['scene'].capitalize()
    stationary=result['distance_m']<1e-6
    title='车辆停在起点，未选出探索目标' if stationary and not result['goals'] else '探索目标、实体轨迹与地面覆盖'
    if len(result['arrivals'])==2 and len(set(q[1] for q in result['arrivals']))==2:
        title='连续到达两个目标，车心轨迹仍在起点先验内' if result['max_radius_m']<3 else '连续到达两个探索目标'
    if extended:
        title=f"{len(result['target_episodes'])} 次选点，收到 {len(result['arrivals'])} 次到达回执"
        if result['max_radius_m']<3:
            title+='，车心未驶出 3 m 先验范围'
    p.label(72,68,f'{label} 探索  /  {title}',46,INK,'Bold')
    p.label(74,140,f"Gazebo 仿真   ·   {result['trial']}   /   实体轨迹 {result['distance_m']:.3f} m   /   导航回执 {result['nav_reports']} 条   /   实体采样 {result['trajectory_poses']} 次",25,MUTED)
    p.rule(72,177,1770)
    map_panel(p,result)
    charts(p,result)
    p.rule(72,1049,1770)
    foot=decision_table(p,result) if extended else 1049
    p.label(73,foot+41,f"实测面积按历史直测地面格去重，每格 0.04 m × 0.04 m。起点先验 {result['prior_cells']:,} 格不单独计入，范围内实际测到的格只计一次。",23,MUTED)
    extra=f"审计端缺 {len(result['missing_audit_points_ns'])} 条点云摘要。" if result['missing_audit_points_ns'] else ''
    p.label(73,foot+92,'依据 trajectory.jsonl 实体查询和 audit.jsonl 同戳导航状态制图。缺回执处无面积值。'+extra+'短程试验不能说明长期探索收益。',22,MUTED)
    name='exploration_'+result['trial']
    p.save(name)
    (OUT/(name+'.json')).write_text(json.dumps(result,ensure_ascii=False,allow_nan=False,indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('trial',nargs='?',default='indoor_explorewire01')
    render(load(ap.parse_args().trial))
