"""Measured trials, decision frames and raw GridMaps for the two repaired runs.

From scout_ws: python3 -B tools/inspect_scout/ingress_plot.py --recheck
Works entirely from local records. No ROS, planner, inference or simulator.
"""
from collections import Counter
from math import dist, pi, remainder, tau
from pathlib import Path
import argparse
import json
import numpy as np
from PIL import Image
from draw import INK,MUTED,ACCENT,TRACK,BG,OUT,WS,Page,paint,rgb,require,sha,font
import ingress_lane
ROOT=WS/'evidence/garage'
STUDY=ROOT/'ingress_protocol_01'
DIRS=('down','up')
W,L,R=2330,78,2252
DOWN,UP,STOP,PIVOT,COMMON=TRACK,'#006E60','#A44618','#783786','#234660'
GRID,PALE,WARM,GRAY='#CBD9DD','#DDF0EB','#F7ECD3','#788D99'
NA,OBS='#E6EBEF','#544960'
RAMP=['#44649B','#90C4E8','#D5E9E1','#F7D892','#C4783D']
read=lambda p:json.loads(p.read_text())
def name(d):return f'grade10_{d}_ingress_01'
def trace(d):
    folder=ROOT/name(d)
    result=read(folder/'result.json')
    trajectory=list(map(json.loads,(folder/'trajectory.jsonl').open()))
    events=list(map(json.loads,(folder/'navigation.jsonl').open()))
    nav=[r['result'] for r in events if r['topic']=='navigation_status']
    exe=[r['result'] for r in events if r['topic']=='execution_status']
    stamps=[t['stamp_ns'] for t in trajectory]
    by_topic={}
    for k in ('ht','odom','points','path','elevation'):
        messages=[r for r in events if r['topic']==k]
        require([r['stamp_ns'] for r in messages]==stamps,'stamp alignment '+k)
        by_topic[k]=messages
    require(len(trajectory)==len(nav)==result['frames']==result['matched_sensor_map_path_status_frames']==251
            and result['arrived'] and result['mission_passed'] and result['audit_complete'] and
            result['sweep_ok'] and result['beams_ok'] and result['beam_samples_checked']==2259 and
            not result['executed_conflict_or_unsupported_ns'] and result['fixed_prior_cells']==17393
            and result['independent_measured_union_matches'] and result['finished']=='at_final_goal'
            and all(sha(folder/(k+'.jsonl'))==result[k+'_sha256'] for k in ['trajectory','navigation']),
            'sealed result '+d)
    rows=[]; sign=1 if d=='down' else -1
    for i,(t,n) in enumerate(zip(trajectory,nav,strict=True),1):
        ns=t['stamp_ns']
        require(n['version']==i and n['ok'] and n['stamp_ns']==n['map_ns']==n['plan_ns']==ns==i*100000000
                and n['at_final_goal']==(i==251) and
                abs(n['measured_cells']*.0016-n['measured_m2'])<1.e-7 and
                abs(abs(t['map_y'])-(i-1)*.04)<1.e-7 and abs(t['x']-40)<1.e-7 and
                abs(t['y']-t['map_y']-(39 if sign>0 else 49))<1.e-7 and
                n['path_poses']==by_topic['path'][i-1]['poses'] and not n['executed_hard_cells']
                and not n['executed_unsupported_cells'] and not n['executed_expired_prior_cells'],'frame '+str(i))
        actual=[t[k] for k in ('x','y','z')]
        delta=turn=dy=0.
        waypoint=None
        if i>1:
            prev=trajectory[i-2]
            delta=dist(actual,[prev[k] for k in ('x','y','z')])
            dy=sign*(t['y']-prev['y']);turn=remainder(t['yaw']-prev['yaw'],tau)
            q,=[u for u in exe if u['stamp_ns']==ns and u.get('source_version')==i-1 and
                u['path_stamp_ns']==u['nav_ack_ns']==ns-100000000]
            waypoint=q['waypoint']
            require(t['source_version']==i-1 and t['nav_ack_ns']==t['source_plan_ns']==ns-100000000
                    and nav[i-2]['word'].startswith('F') and waypoint==1 and q['sync_nav']
                    and t['signed_m']>0 and not t['turn_rad'] and abs(turn)<1e-8
                    and abs(dy-.04)<1e-8 and abs(delta-t['signed_m'])<1e-6
                    and n['executed_measured_cells']+n['executed_prior_cells']==494,'motion '+str(i))
        row=dict(frame=i,ns=ns,world_xyz=actual,map_xyz_m=[t['map_x'],t['map_y'],t['z']],
                 yaw_rad=t['yaw'],pitch_rad=t['pitch'],progress_m=sign*t['map_y'],
                 commanded_m=t['signed_m'],commanded_rad=t['turn_rad'],actual_progress_step_m=dy,
                 actual_xyz_step_m=delta,actual_yaw_step_rad=turn,authorized_by=i-1 if i>1 else None,
                 waypoint=waypoint,area_m2=n['measured_m2'],feedback_measured=n['executed_measured_cells'],
                 feedback_prior=n['executed_prior_cells'],plan_prior_gates=n['prior_gates'],
                 plan_scored_gates=n['scored_gates'],plan_measured=n['swept_measured_cells'],
                 plan_prior=n['swept_prior_cells'],arrival=n['at_final_goal'],poses=n['path_poses'],
                 word=n['word'],status=n['status'],root=n['grid_root'],ht_sha256=by_topic['ht'][i-1]['ht_sha256'])
        rows.append(row)
    require([r['frame'] for r in rows if r['feedback_prior']]==list(range(1,34))
            and all(r['feedback_measured']==494 for r in rows[33:])
            and [r['frame'] for r in rows if r['plan_prior_gates']]==list(range(1,13))
            and abs(sum(r['actual_xyz_step_m'] for r in rows)-result['distance_3d_m'])<1.e-8
            and round(result['distance_3d_m'],6)==10.030812 and round(abs(result['delta_z_m']),6)==.785612
            and rows[-1]['poses']==1 and rows[-1]['plan_measured']==475 and rows[-1]['feedback_measured']==494
            and rows[168]['word']=='F'*82 and rows[168]['poses']==83 and rows[168]['plan_measured']==2033
            and rows[168]['plan_scored_gates']==83 and not rows[168]['plan_prior']
            and [t['frame'] for t in rows if t['status']=='verified']==[169],'run checks '+d)
    return dict(rows=rows,result=result,hashes={k:sha(folder/k) for k in
                ('trajectory.jsonl','navigation.jsonl','result.json','run.json','direction.json','lane.bin')})

def verify(recheck):
    cache={k:OUT/f'ingress_{k}.json' for k in ('wire','lane','run')}
    if recheck:
        import ingress_run,ingress_wire
        for k,module in [('wire',ingress_wire),('lane',ingress_lane),('run',ingress_run)]:
            m=module.audit()
            require(m['complete'] and not m['invalid'] and not m['pending'],str((k,m['pending'],m['invalid'])))
            cache[k].write_text(json.dumps(m,indent=1 if k=='wire' else 2,ensure_ascii=False,allow_nan=False)+'\n')
    wire,lane,run=[read(f) for f in cache.values()]
    require(all(k['complete'] and not k['invalid'] and not k['pending'] for k in (wire,lane,run)),
            'three independent audits required')
    old=read(OUT/'grade10_four.json')
    ref=read(STUDY/'report.json')
    plan=read(STUDY/'preflight.json')['protocol']
    require(ref['changed_runtime_files']==plan['changed_files']==['src/scout_navigation/scout_navigation/engine.py']
            and plan['protocol_sha256']==old['plan']['protocol_sha256']
            and ref['patch']==plan['patch_sha256']==sha(WS/'evidence/navigation/grade_candidate/stable/ingress.patch')
            and ref['new_engine']==sha(STUDY/'pinned/scout_navigation/engine.py') and
            all(sha(STUDY/k)==v for k,v in ref['file_sha256'].items()) and
            sha(STUDY/'released.json')==run['release']['sha256'] and lane['common']['both_arrived'] and
            lane['common']['full_middle_both'] and lane['common']['verified']['j']==list(range(93,157))
            and ref['opposed']['travelled_both']['verified']==64 and ref['opposed']['common_length_xy_m']==2.56,'protocol roots')
    allruns={}
    for j,d in enumerate(DIRS):
        nm=name(d); r=trace(d); rows=r['rows']
        c=wire['runs'][nm]
        a=lane['runs'][d]
        official=ref['trials'][j]
        require(official['run']==nm and
                all(sha(ROOT/nm/k)==v for k,v in official['file_sha256'].items()) and
                official['actual_steps']=={'forward':250} and official['frames']==251 and
                official['coverage_direct_m2']==rows[-1]['area_m2']==[150.2768,148.832][j]
                and official['whole_prism_first_outside_ns']==[8900000000,9100000000][j]
                and abs(official['path_3d_m']-r['result']['distance_3d_m'])<1.e-10 and
                a['area']['measured_m2']==[x['area_m2'] for x in rows] and
                a['middle']['feedback_direct']==a['middle']['plans_scored_only']==a['middle']['intervals']==64 and
                a['v169']['direct']==2033 and a['v169']['valid']==a['v169']['readers']==83
                and c['window']['raw_ht_matches']==7,'audit source '+d)
        require(all(t['stamp_ns']==q['ns'] and t['ht_sha256']==q['ht_sha256'] and t['word']==q['word']
                    for t,q in zip(run['runs'][nm]['frames'],rows,strict=True)),'auxiliary trace '+d)
        dif=c['comparison']['first_difference_v']
        for k,v in a['fork']['first_difference_v'].items():
            require(dif[k]==official['first_difference_v'][k]==v,'difference '+d+' '+k)
        require(dif['grid_root']==[162,67][j] and dif['route']==dif['path_summary']==[169,73][j] and
                all(dif[k]==[170,None][j] for k in ('command','cloud','ht_cdr','entity','odometry')),
                'first difference '+d)
        sx=c['all_selections']
        require(sx['ingress']['waypoint_counts']=={'1':250} and
                sx['differing_command_decisions']==(list(range(169,251)) if d=='down' else []) and
                (d=='down' or (sx['differing_waypoint_decisions']==list(range(73,92)) and
                               sx['probe']['skipped_points']==57 and not sx['differing_physical_step_decisions'])),
                'command and point distinction '+d)
        frame=c['frames'][2];v=frame['ingress']
        require(frame['frame']==169 and v['raw_ht_sha256']==a['fork']['focus']['169']['old']['ht_sha256']
                ==rows[168]['ht_sha256']==v['summary_ht_sha256'] and len(v['path_xyz_yaw'])==83
                and abs(v['length_xy_m']-3.28)<1.e-7 and
                abs(v['feedback']['actual_xy_m']-.04)<1.e-8 and v['feedback']['receipt']['source_version']==169
                and v['feedback']['receipt']['waypoint']==1 and v['selection']['selected_symbol']=='F','raw evidence')
        oldruns=[old['runs'][f'grade10_{d}_{mode}_01'] for mode in ('progress','probe')]
        for o in oldruns:
            require(all(sha(ROOT/o['name']/k)==h for k,h in o['inputs'].items()),'prior record '+o['name'])
        require([round(s['series'][-1]['progress_m'],2) for s in oldruns]==[5.76,(6.72 if j==0 else 10.)],
                'historical endpoints')
        r.update(direction=d,fork=dif,all_selections=sx,prior=a['prior'],middle=a['middle'],
                 v169=a['v169'],path169=v['path_xyz_yaw'],v169_to_v170=v['feedback'],
                 previous=[dict(name=o['name'],arrived=o['arrived'],
                                progress_m=[q['progress_m'] for q in o['series']]) for o in oldruns])
        allruns[d]=r
    return dict(runs=allruns,code=plan['new_engine_sha256'],patch=plan['patch_sha256'],
                independent_reports={f.name:sha(f) for f in cache.values()},
                four_arm_summary_sha256=sha(OUT/'grade10_four.json'),study_sha256=sha(STUDY/'report.json'),
                release=run['release'],centre=lane['common'],
                scope=['同一原生坡段的两次独立运动学仿真，各自使用起点半径 3 m 先验。每个方向只跑一次。',
                       '全部运动取真实仿真实体位姿差，采用上一帧授权。每帧收到的路径只对下一步负责，末帧没有下一步回读。',
                       '新组仅 167–173 帧额外留存五个话题的原始 CDR。旧组第 169 帧只有 Path 摘要、动作串、HT 摘要及条带。',
                       '路点 Z 在同一份 Path 中恒定，图中沿坡真实高程取自逐帧实体回读，地图取原始 HT 的 h。'])

def note(p,x,y,t,col=INK,size=22,anchor='lm'):
    p.d.text((x,y),t,font=font(size,'Bold'),fill=col,anchor=anchor,stroke_width=5,stroke_fill=BG)
def vertical(p,x,y0,y1,col=GRID,w=2):p.d.line((x,y0,x,y1),fill=col,width=w)
def line(p,pts,col,w=6):p.d.line(pts,fill=col,width=w,joint='curve')
def segmented(p,pts,col,w=4):
    for j in range(0,len(pts)-1,4):
        line(p,pts[j:j+3],col,w)

def paths(p,m):
    p.label(L,224,'01    实体回读的水平进度',31,INK,'Bold')
    p.label(R,224,'同坡、同向、同一目标   ·   每个仿真间隔 0.1 s',23,MUTED,'Medium','rm')
    for ix,d in enumerate(DIRS):
        r=m['runs'][d]
        x=80+ix*1130; x0,x1=x+66,x+1014
        y0=810
        X=lambda n:x0+(x1-x0)*(n-1)/319
        Y=lambda a:y0-43*a
        p.label(x,304,['下坡  +y','上坡  −y'][ix],29,DOWN if not ix else UP,'Bold')
        p.label(x+1011,304,['旧版 6.72 m 微转，修复后到达','两版 probe 的实测进度重合'][ix],24,MUTED,'Medium','rm')
        for s in range(0,11,2):
            p.rule(x0,Y(s),x1,GRID)
            p.label(x0-16,Y(s),str(s),21,MUTED,anchor='rm')
        for n in (1,50,100,145,169,200,251,300,320):
            vertical(p,X(n),Y(10),y0,GRID,1)
            p.label(X(n),y0+29,f'{n/10:g}',20,MUTED,anchor='mm')
        p.label(x0-16,Y(10)-36,'m',22,MUTED,'Medium','rm')
        base,probe=[o['progress_m'] for o in r['previous']]
        repaired=[q['progress_m'] for q in r['rows']]
        require(len(base)==320 and len(probe)==(251 if ix else 320) and
                all(abs(a-b)<1e-8 for a,b in zip(base[:145],repaired[:145])) and
                all(abs(a-b)<1e-8 for a,b in zip(probe[:251 if ix else 169],repaired)),'time curves')
        def curve(values,k,z,col):
            pts=[(X(i),Y(values[i-1])) for i in range(k,z+1)]
            line(p,pts,col,7);p.dot(pts[-1],8,col,col,1)
        curve(base,1,145,COMMON)
        curve(base,145,320,STOP)
        if not ix:curve(probe,169,320,PIVOT)
        curve(repaired,145,251,UP if ix else DOWN)
        p.dot((X(145),Y(5.76)),10,COMMON)
        p.dot((X(169),Y(6.72)),10,UP if ix else DOWN)
        note(p,X(251)+19,Y(10)+7,'10.00 m',UP if ix else DOWN,24)
        note(p,x1-4,Y(5.76)+38,'5.76 m  预算耗尽',STOP,22,'rm')
        if not ix:
            note(p,x1-4,Y(6.72)-36,'6.72 m  微转',PIVOT,22,'rm')
            note(p,X(162)-20,Y(8.33),'第 169 帧获完整路线',DOWN,22,'rm')
            line(p,[(X(163)-24,Y(8.33)+21),(X(169),Y(6.72)-16)],DOWN,2)
        else:
            note(p,X(171)-12,Y(8.18),'修复前后均到达',UP,22,'rm')
        p.label(x0,881,'仿真时间 / s',21,MUTED)
    for x,c,t in [(85,COMMON,'共同实迹'),(464,STOP,'修复前 progress'),(984,PIVOT,'修复前下坡 probe'),(1511,DOWN,'修复后下坡'),(1910,UP,'两版上坡 probe')]:
        p.rule(x,949,x+65,c,7)
        p.label(x+84,949,t,23,c,'Medium')
    p.rule(L,1008,R)

def slope(p,m):
    p.label(L,1068,'02    同一坡面，两个方向分别走完 250 步',31,INK,'Bold')
    p.label(R,1068,'原生 x = 40 m   ·   按车心世界坐标绘制   ·   纵轴放大',23,MUTED,'Medium','rm')
    x0,x1=186,1454
    X=lambda v:x0+(v-39)/10*(x1-x0)
    Y=lambda z:1485-360*(z-2.3)
    for lo,hi,c,t in [(39,42,WARM,'下坡起点先验'),(42.72,45.28,PALE,'中央 2.56 m'),(46,49,WARM,'上坡起点先验')]:
        p.d.rectangle((X(lo),Y(3.25),X(hi),Y(2.3)),fill=c)
        p.label(X((lo+hi)/2),1119,t,22,INK,'Medium','mm')
    for s in (2.4,2.6,2.8,3.,3.2):
        p.rule(x0,Y(s),x1,GRID)
        p.label(x0-15,Y(s),f'{s:.1f}',22,MUTED,anchor='rm')
    p.label(x0-21,Y(3.25)-26,'z / m',21,MUTED,'Medium','rm')
    for i in (39,40,41,42,42.72,44,45.28,46,47,48,49):
        vertical(p,X(i),Y(3.25),Y(2.3),GRID,1)
        p.label(X(i),1516,f'{i:g}',21,MUTED,anchor='mm')
    a,b=[[t['world_xyz'] for t in m['runs'][k]['rows']] for k in DIRS]
    require(max(dist(x,y) for x,y in zip(a,b[::-1]))<2.e-6,'traces diverged on slope')
    pts=[(X(q[1]),Y(q[2])) for q in a]
    line(p,pts,COMMON,6)
    for j,c,rev in [(62,DOWN,False),(183,UP,True)]:
        u,v=[pts[j-11],pts[j+11]]
        if rev:u,v=v,u
        p.arrow(u,v,c,8,27)
    for i in (0,-1):p.dot(pts[i],10,COMMON)
    note(p,X(39.12),Y(3.1692)-33,'3.1692 m',COMMON)
    note(p,X(48.87),Y(2.3836)-41,'2.3836 m',COMMON,22,'rm')
    note(p,X(41.5),Y(2.79),'下坡 →',DOWN,24,'mm')
    note(p,X(46.45),Y(2.76),'← 上坡',UP,24,'mm')
    p.label(x0,1567,'原生 y / m',22,MUTED)
    p.label(x1,1567,'反向配对的两条实迹在图中重合',22,MUTED,'Medium','rm')
    for x,s,c in [(1530,'按实姿统计',INK),(1948,'下坡',DOWN),(2204,'上坡',UP)]:
        p.label(x,1150,s,24,c,'Bold','lm' if x==1530 else 'rm')
    for i,(title,v,w) in enumerate([('同戳回执 / 帧','251 / 251','251 / 251'),('三维里程 / m','10.030812','10.030812'),
             ('高程变化 / m','−0.785612','+0.785612'),('整车越过 3 m 先验','8.9 s','9.1 s'),
             ('累计实测 / m²','150.2768','148.8320'),('终点回执','第 251 帧','第 251 帧')]):
        y=1216+i*64
        p.rule(1530,y-31,R,GRID)
        p.label(1530,y,title,22,MUTED)
        p.label(1948,y,v,23,DOWN,'Medium','rm')
        p.label(2204,y,w,23,UP,'Medium','rm')
    p.rule(L,1623,R)

def closing(p,m):
    p.label(L,1683,'03    同向对照的首次差异',30,INK,'Bold')
    p.label(R,1683,'每帧决策对应下一帧的执行回读。旧版对照均用 probe。',23,MUTED,'Medium','rm')
    cols=(L,340,754,1160,1627)
    for x,t in zip(cols,('方向','虚拟根 grid_root','局部路径','实发运动与实姿','执行回执核对')):
        p.label(x,1752,t,22,MUTED,'Medium')
    for j,(direction,vals,c) in enumerate([('下坡',['第 162 帧','第 169 帧','第 170 帧','原地转向改为水平前进 4 cm'],DOWN),
                                      ('上坡',['第 67 帧','第 73 帧','251 帧均一致','19 次选点序号不同，均选前进'],UP)]):
        y=1825+j*74
        p.rule(L,y-37,R,GRID)
        for x,t in zip(cols,[direction,*vals]):p.label(x,y,t,25,c if x in (L,1160) else INK,'Bold' if x==L else 'Medium')
    p.rule(L,1941,R)
    p.label(L,1998,'起步仍使用先验。两向第 2–33 帧运动回读均含先验支撑，第 34–251 帧每步扫体 494 格均为实测。末帧静态包络为 475 格实测。',24,INK)
    p.label(L,2058,'中央 64 条边在两向均有完整的实测支撑、方向分、上一帧授权与下一帧实体回读。每轮只有自己起点的 3 m 先验，累计实测不计先验。',23,INK)
    p.label(L,2127,'来源   ingress_protocol_01 与 probe_protocol_01   ·   同坡运动学仿真，每个配置每向一次。计时取仿真戳，未据此推断实车性能或跨场景成功率。',22,MUTED)

def summary(m):
    p=Page(W,2186)
    p.label(L,60,'Garage 接入修复后，上下坡均在第 251 帧到达 10 m 目标',44,INK,'Bold')
    p.label(R,65,'同坡闭环仿真   /   修复后',25,UP,'Bold','rm')
    p.label(L,130,'同向对照只更改接入算法，并增加只读旁录。下坡消除了 6.72 m 处的交替微转。上坡路径有变化，发出的运动命令和实体轨迹逐帧相同。',25,MUTED)
    p.rule(L,177,R)
    paths(p,m);slope(p,m);closing(p,m)
    p.save('grade10_repaired')

def map169(p,left,d,r):
    a,(x0,y0),meta=ingress_lane.load_grid(d,169)
    require(meta['ht_sha256']==r['rows'][168]['ht_sha256'] and meta['stamp_ns']==16900000000,'map binding')
    sign=1 if d=='down' else -1
    base=39 if sign>0 else 49
    col=DOWN if d=='down' else UP
    top=337;unit=4;size=241*unit
    ok=a['me']&a['ph']&~a['ob']&np.isfinite(a['h'])
    raster=np.empty((241,241,3),dtype='uint8')
    raster[:]=rgb(NA);raster[a['ob']]=rgb(OBS)
    raster[ok]=paint(a['h'][ok],RAMP,2.3,3.3)
    pic=Image.fromarray(raster[::-1]).resize((size,size),getattr(Image,'Resampling',Image).NEAREST)
    p.im.paste(pic,(left,top))
    p.d.rectangle((left-1,top-1,left+size,top+size),outline=GRAY,width=2)
    def pt(x,y):
        return (round(left+unit*((x-40)/.04-x0+.5)-.5),
                round(top+unit*(y0+240-(y-base)/.04+.5)-.5))
    for x in [36,38,40,42,44]:
        v=pt(x,base)[0]
        vertical(p,v,top+size,top+size+9,MUTED)
        p.label(v,top+size+32,str(x),22,MUTED,anchor='mm')
    for y in range(36,53):
        v=pt(40,y)[1]
        if not top+16<v<top+size-16:continue
        p.d.line((left-10,v,left,v),fill=MUTED,width=2)
        p.label(left-18,v,str(y),22,MUTED,anchor='rm')
    p.label(left-15,top-21,'y / m',21,MUTED,'Medium','rm')
    p.label(left+size,top+size+33,'x / m',21,MUTED,'Medium','rm')
    q=r['v169']
    ys=sorted(q['local_body_y_j'])
    require(19*(ys[1]-ys[0]+1)==q['required']==2033 and
            ok[ys[0]-y0:ys[1]+1-y0,-9-x0:10-x0].all(),'body map')
    lx=left+unit*(-9-x0);rx=lx+19*unit-1
    ty=top+unit*(240+y0-ys[1]);by=ty+107*unit-1
    for padding,c,w in [(2,BG,6),(0,COMMON,3)]:
        p.d.rectangle((lx-padding,ty-padding,rx+padding,by+padding),outline=c,width=w)
    route=[pt(x+40,y+base) for x,y,z,h in r['path169']]
    line(p,route,BG,12);line(p,route,col,7)
    for k in range(5,82,5):p.dot(route[k],3,BG,col,1)
    x,y=route[0];gx,gy=route[-1]
    p.dot((x,y),10,col)
    p.arrow((x,y-sign*6),(x,y-sign*51),col,7,23)
    p.dot((gx,gy),14,BG,PIVOT,5)
    p.dot((gx,gy),5,PIVOT,PIVOT,1)
    for yy,label,c in [(y,f"实姿  y = {q['world_y_m']:.2f} m",INK),(gy,f'目标  y = {base+sign*10:.2f} m',PIVOT)]:
        p.d.line((x+15,yy,x+89,yy),fill=c,width=3)
        note(p,x+102,yy,label,c,23)
    # Bracket the actual extent of the front readers beside the path.
    # The x coordinate is unchanged in the numerical check and provided on the map.
    for j,s in zip(q['local_j'],q['score'],strict=True):
        require(a['valid'][j-y0,-x0] and float(a[q['channel']][j-y0,-x0])==s,'score alignment')
    e1=pt(40,base+q['local_j'][0]*.04)[1]; e2=pt(40,base+q['local_j'][-1]*.04)[1]
    for yy in (e1,e2):p.d.line((x-75,yy,x-50,yy),fill=INK,width=3)
    vertical(p,x-67,e1,e2,INK,3)
    note(p,x-90,(e1+e2)//2-19,'前缘读格范围',INK,22,'rm')
    note(p,x-90,(e1+e2)//2+20,'均在 x = 40 m',INK,22,'rm')
    p.label(left,1392,f"计划扫体 2,033 格均为实测，其中本帧命中 {q['fresh']} 格。",23,INK,'Medium')
    p.label(left,1443,f"{q['channel']} 方向 83 / 83 项均通过，最低分 {q['minimum']:.6f}，门槛 0.50。",23,col,'Bold')
    return dict(map=meta,body_y_extent_j=ys,raw_direct_height_cells=int(ok.sum()),
                min_m=float(a['h'][ok].min()),max_m=float(a['h'][ok].max()),
                plan_world_xy_m=[[x+40,y+base] for x,y,z,h in r['path169']])

def evidence(m):
    p=Page(W,2262)
    p.label(L,62,'修复后第 169 帧，两向都核准了余下 3.28 m 的直行路线',44,INK,'Bold')
    p.label(R,66,'Garage 同坡仿真   /   原始观测',24,UP,'Bold','rm')
    p.label(L,131,'两份独立记录按原生世界坐标绘制。底图为当帧 HT 中的实测高程，路线取同戳 Path 的 83 个原始姿态。边框表示此计划的扫体。',25,MUTED)
    p.rule(L,177,R)
    for j,(left,d) in enumerate(zip((146,1258),DIRS)):
        r=m['runs'][d]
        c=DOWN if not j else UP
        p.label(left,227,('下坡   /   s2，朝 +y' if not j else '上坡   /   s6，朝 −y'),30,c,'Bold')
        p.label(left+964,227,'16.9 s   ·   4 cm / 格',23,MUTED,'Medium','rm')
        p.label(left,278,'同一帧发布 82 个前进动作，第 170 帧实姿确认首步前进 4 cm。',22,MUTED)
        r['map169']=map169(p,left,d,r)
    p.label(L,1526,'高程 / m',23,INK,'Bold')
    p.im.paste(Image.fromarray(paint(np.linspace(2.3,3.3,436)[None,:],RAMP,2.3,3.3)).resize((436,22)),(244,1515))
    for i,k in enumerate(('≤ 2.30','2.55','2.80','3.05','≥ 3.30')):
        p.label(244+i*109,1560,k,19,MUTED,anchor='mm')
    p.key(775,1526,NA,'无实测支撑',22)
    p.key(1027,1526,OBS,'当帧否决',22)
    p.d.rectangle((1280,1514,1326,1538),outline=COMMON,width=3)
    p.label(1345,1526,'计划扫体',22,MUTED)
    p.label(R,1526,'世界坐标   ·   右 +x，上 +y   ·   格内无插值',22,MUTED,'Medium','rm')
    p.rule(L,1601,R)
    p.label(L,1660,'下坡   /   第 169 帧路径首次不同',29,DOWN,'Bold')
    p.label(1215,1660,'上坡   /   第 73 帧路径首次不同',29,UP,'Bold')
    for j,(ox,vals,col) in enumerate([(L,[('开头动作','− R +，再前进','直接前进'),('局部路径姿态数','86','83'),
                                           ('下一帧选点','第 1 点，转向','第 1 点，前进'),('下一帧水平位移','0 cm','4 cm')],DOWN),
                                       (1215,[('开头动作','+ R −，再前进','直接前进'),('局部路径姿态数','28','25'),
                                             ('下一帧选点','第 4 点，前进','第 1 点，前进'),('下一帧水平位移','4 cm','4 cm')],UP)]):
        for dx,t in [(0,'同向 probe'),(402,'修复前'),(754,'修复后')]:p.label(ox+dx,1723,t,22,MUTED,'Medium')
        for idx,items in enumerate(vals):
            y=1792+idx*64
            p.rule(ox,y-33,ox+1013,GRID)
            for dx,t in zip((0,402,754),items):
                p.label(ox+dx,y,t,24,col if dx==754 else INK,'Bold' if dx==754 else 'Medium')
    p.label(L,2060,'下坡第 169 帧新旧 HT 散列一致，第 170 帧实姿、点云和 HT 才分开。上坡在第 73–91 帧共 19 次选点序号不同，两次试验的实发命令逐帧一致。',23,INK)
    p.rule(L,2111,R)
    p.label(L,2154,'地图和路径只画修复后的第 169 帧。新增旁录涵盖第 167–173 帧，旧版和第 73 帧只用路径摘要、动作串与回执核对。图中路线是当时计划。',22,MUTED)
    p.label(L,2210,'来源   ingress_protocol_01 / down_capture、up_capture   ·   map 原点分别平移至原生 (40,39)、(40,49) m。三维实际里程由实体回读另算。',22,MUTED)
    p.save('grade10_repaired_maps')

def audit_examples(m):
    original=read(OUT/'ingress_run.json')
    entries={}
    for d,i,sz in [('down',169,(86,83)),('up',73,(28,25))]:
        a,b=[original['runs'][f'grade10_{d}_{k}_01']['frames'] for k in ('probe','ingress')]
        values=[]
        for j,rows in enumerate((a,b)):
            r=rows[i-1];t=rows[i]
            gap=dist([r['x'],r['y']],[t['x'],t['y']])
            require(r['path_poses']==sz[j] and r['word'].startswith('F' if j else ('-R+' if d=='down' else '+R-'))
                    and t['waypoint']==(4 if d=='up' and not j else 1) and t['source_version']==i
                    and abs(gap-(0 if not j and d=='down' else .04))<1.e-8,'event '+d)
            values.append(dict(decision=i,readback=i+1,word=r['word'],poses=r['path_poses'],root=r['grid_root'],
                    first_xy=r['next_xy'],first_yaw=r['next_yaw'],end=r['planned_end'],
                    waypoint=t['waypoint'],actual_xy_m=gap,actual_yaw_delta_rad=remainder(t['yaw']-r['yaw'],tau),
                    cmd_m=t['signed_m'],cmd_rad=t['turn_rad']))
        entries[d]=values
    require(entries['up'][0]['end']==entries['up'][1]['end'] and
            entries['up'][0]['cmd_m']==entries['up'][1]['cmd_m'],'same uphill command')
    m['event_examples_old_then_new']=entries

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--recheck',action='store_true')
    data=verify(ap.parse_args().recheck)
    audit_examples(data)
    summary(data)
    evidence(data)
    data['figures_sha256']={n:sha(OUT/n) for n in ('grade10_repaired.png','grade10_repaired_maps.png')}
    f=OUT/'grade10_repaired.json'
    f.write_text(json.dumps(data,indent=1,ensure_ascii=False,allow_nan=False)+'\n')
    print(f,flush=True)
