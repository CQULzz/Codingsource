"""Offline figure and synchronized audit for the recorded Indoor exploration run.

Uses only the on-disk entity, navigation/HT summaries, launch, sweep and screenshot
metadata. No past/future maps are reconstructed, and no planner is rerun.
"""
import json
from collections import Counter
from math import cos, sin, degrees, hypot, remainder, tau, isclose, dist
from itertools import groupby

from draw import Page, WS, OUT, INK, MUTED, ACCENT, TRACK, S, require, sha
from exploration import load

TRIAL = 'indoor_explorelongrvizcmu01'
FOLDER = WS / 'evidence/sim' / TRIAL
VIOLET, REV, WAIT, LINE = '#76529A', '#C15112', '#AD2450', '#CDDCE3'
TICK, R = 100_000_000, 3.
FIELDS = ('support', 'measured', 'prior', 'unsupported', 'hard', 'expired_prior')


def min_radius(q, length, width):
    x, y, yaw = q
    a = abs(x*cos(yaw)+y*sin(yaw))
    b = abs(y*cos(yaw)-x*sin(yaw))
    return hypot(max(a-length/2, 0.), max(b-width/2, 0.))


def audit():
    report = load(TRIAL)  # checks measured cells, input hashes, odometry, paths and arrivals
    rows, visits = report['samples'], report['target_episodes']
    sweep = json.loads((FOLDER/'sweep.json').read_text())
    cmd = json.loads((FOLDER/'cmd.json').read_text())
    nav = [a['result'] for a in map(json.loads, (FOLDER/'audit.jsonl').open())
           if a['topic']=='navigation_status']
    require('variance_profile:=cmu' in cmd and 'rviz:=true' in cmd and report['scene']=='indoor', 'run')
    require(report['missing_nav_ns']==report['missing_ht_ns']==[rows[-1]['stamp_ns']]
            and len(rows)==390 and len(nav)==389, 'unexpected record boundary')
    require(rows[0]['pose']==[0., 0., 0.] and report['termination']['rc']==0, 'origin or termination')
    require(sweep['ok'] and not any([sweep['envelope']['flagged_intervals'],sweep['ground']['missing'],
                                     sweep['ground']['height_flags']]), 'review sweep flags')
    length, width = (sweep['envelope'][key+'_m'] for key in ('length','width'))
    require((length, width)==(.93,.70), 'different body')
    for i, r in enumerate(rows, 1):
        x,y,yaw = r['pose']
        r.update(frame=i, centre_m=hypot(x,y), body_nearest_m=min_radius(r['pose'],length,width),
                 planner_nearest_m=min_radius(r['pose'],.97,.74))
        require(r['stamp_ns']==i*TICK, 'timestamp')
        if i>1:
            old = rows[i-2]
            require(r['nav_ack_ns']==old['stamp_ns'] and r['source_version']==i-1, 'execution source')
            require(abs(remainder(yaw-old['pose'][2]-r['turn_rad'],tau))<1e-6, 'turn')
        if i>len(nav):
            continue
        n=nav[i-1]
        require(n['version']==i and n['stamp_ns']==n['plan_ns']==n['map_ns']==i*TICK
                and abs(remainder(n['measured_pose'][2]-yaw,tau))<1e-6, 'navigation sync')
        cnt={key:n['executed_'+key+'_cells'] for key in FIELDS}
        require(all(isinstance(v,int) and v>=0 for v in cnt.values()) and cnt['support']>0
                and cnt['support']==cnt['measured']+cnt['prior']+cnt['unsupported']
                and cnt['expired_prior']<=cnt['prior']
                and isclose(n['executed_prior_only_m2'],cnt['prior']*S*S,abs_tol=1e-7), 'support')
        r['executed_cells']=cnt
        r['all_measured']=cnt['measured']==cnt['support'] and not any(cnt[k] for k in FIELDS[2:])
        require(n['decision_status']=='selected' and n['ok'] and not n['auto_failures']
                and not n['decision_causes'] and not n.get('why'), 'unexpected failure')
    require(isclose(sum(abs(t['turn_rad']) for t in rows),sweep['absolute_turn_rad'],abs_tol=1e-6), 'sweep turn')
    exits = {k:next(t['frame'] for t in rows if t[k]>R+1e-9)
             for k in ('centre_m','body_nearest_m','planner_nearest_m')}
    require(list(exits.values())==[162,183,183], 'crossing time')
    cross=rows[exits['body_nearest_m']-1]
    require(cross['turn_rad'] and cross['signed_m']==0 and
            all(r['body_nearest_m']>R+1e-9 for r in rows[182:]), 'unexpected crossing geometry')
    require(all(r['all_measured'] for r in rows[182:-1]), 'support outside')
    support=[]
    for valid, block in groupby(rows[:-1], key=lambda r:r['all_measured']):
        block=list(block)
        support.append(dict(first=block[0]['frame'],last=block[-1]['frame'],all_measured=valid))
    require([a['first'] for a in support]==[1,41,50,113] and
            all(r['all_measured'] or r['executed_cells']['prior']>0 for r in rows[:-1]), 'support history')
    require([v['decision_id'] for v in visits]==list(range(1,8)) and
            [g for _,g in report['arrivals']]==list(range(1,7)), 'decision sequence')
    for j,v in enumerate(visits):
        first=v['stamp_ns']//TICK
        end=v.get('arrived_ns',rows[-1]['stamp_ns'])//TICK
        stop=min(end,len(nav))
        same=nav[first-1:stop-1 if j<6 else stop]
        require(same[0]['status']=='verified' and all(n['decision_id']==v['decision_id'] and
                n['decision_version']==first for n in same), 'held decision')
        require(all(n['status']=='revalidated' for n in same[1:]), 'held status')
        if j:
            require(v['last_feedback']['decision_id']==j and v['last_feedback']['outcome']=='reached'
                    and v['stamp_ns']==visits[j-1]['arrived_ns'], 'feedback')
        if v['successor']:
            require(v['successor']['verified'] and visits[j+1]['target']!=v['successor']['target'],
                    'successor adopted as next goal')
        segment=rows[first:end] # steps assigned to decision from the preceding observation
        end_area=rows[stop-1]['measured_m2']
        v.update(end_frame=end,last_area_frame=stop,end_area_m2=end_area,
                 added_m2=round(end_area-v['measured_m2'],4),
                 reverse_m=sum(max(0,-t['signed_m']) for t in segment),
                 distance_m=sum(abs(t['signed_m']) for t in segment),
                 continuation_not_verified=v['continuation_trials']-v['verified_continuations'],
                 auto_failures=same[0]['auto_failures'],decision_causes=same[0]['decision_causes'])
    attempts=sum(v['continuation_trials'] for v in visits)
    verified=sum(v['verified_continuations'] for v in visits)
    require((attempts,verified)==(13,8) and [v['id'] for v in visits if v['successor']]==[4,5,6],
            'continuation evidence')
    require(isclose(sum(v['added_m2'] for v in visits),report['added_measured_m2'],abs_tol=1e-6)
            and isclose(sum(v['distance_m'] for v in visits),report['distance_m'],abs_tol=1e-6)
            and isclose(sum(v['reverse_m'] for v in visits),report['reverse_m'],abs_tol=1e-6), 'segments')
    target=visits[-1]['target']
    xy_frame=next(r['frame'] for r in rows if dist(r['pose'][:2],target[:2])<1e-6)
    rem=degrees(remainder(target[2]-rows[-1]['pose'][2],tau))
    require(xy_frame==388 and rows[-1]['state']=='tracking' and 4.68<=rem<4.69 and
            nav[-1]['word']=='+' and nav[-1]['path_m']==0, 'last segment changed')
    require(rows[-2]['measured_cells']==59000 and cross['measured_m2']==47.6928, 'area changed')
    screen=[]
    for path in sorted(FOLDER.glob('rviz_*.json')):
        meta=json.loads(path.read_text())
        ent=meta['latest_entity']
        r=rows[ent['stamp_ns']//TICK-1]
        require(r['stamp_ns']==ent['stamp_ns'] and
                dist(r['pose'],[ent[k] for k in ('x','y','yaw')])<1e-6, 'screenshot telemetry')
        screen.append(dict(path=str(path.with_suffix('.png').relative_to(WS)),
                           latest_entity_ns=ent['stamp_ns'],source=meta['source'],
                           sha256=sha(path.with_suffix('.png')),metadata_sha256=sha(path)))
    report.update(sweep=sweep,command=cmd,screenshots=screen,
                  state_counts=dict(Counter(t['state'] for t in rows)),
                  measured_source='navigation_status.measured_m2 verified against measured_cells × 0.04². '
                  'This trial has HT summaries but no cell-level HT replay here. No area after the last status.',
                  geometry=dict(frame='map',origin_m=[0,0],radius_m=R,body_m=[length,width],
                                planning_rectangle_m=[.97,.74],first_strictly_outside=exits,
                                rule='Sampled centre radius or minimum distance to yawed rectangle > 3 m + 1e-9 m.',
                                outside_pose_count=len(rows[182:]),outside_measured_statuses=len(rows[182:-1])),
                  executed_support_runs=support,
                  support_source='Same-stamp navigation_status.executed_* describes the preceding step '
                  'checked on the current map. Counts include current and retained measurements.',
                  continuation=dict(attempts=attempts,verified=verified,not_verified=attempts-verified,
                                    selected_with_successor=[v['id'] for v in visits if v['successor']],
                                    no_individual_rejection_cause=True,auto_failure_records=0),
                  last_segment=dict(first_xy_frame=xy_frame,remaining_yaw_deg=rem,
                                    last_path_word=nav[-1]['word'],last_status=rows[-1]['state']))
    return report


def badge(p,xy,i,c=ACCENT,r=18,empty=False):
    p.dot(xy,r+3,'white','white',1)
    p.dot(xy,r,'white' if empty else c,c,3)
    p.label(*xy,i,r+3,c if empty else 'white','Bold','mm')


def trajectory(p,rep):
    rows=rep['samples']
    p.label(78,224,'实体轨迹与目标',33,INK,'Bold')
    for x,c,t in [(416,TRACK,'前进'),(580,REV,'倒车'),(739,VIOLET,'起点 3 m 先验边界')]:
        if c==VIOLET:
            for pos in (x,x+20,x+40):
                p.rule(pos,224,pos+11,c,4)
        else:
            p.rule(x,224,x+49,c,7)
        p.label(x+66,224,t,24,MUTED)
    p.label(1385,224,'右为 +x，向上为 +y',23,MUTED,'Regular','rm')
    left,top,ppm=130,294,90
    def pt(q):
        return round(left+(q[0]+3.5)*ppm),round(top+(3.5-q[1])*ppm)
    right,bottom=pt((10.5,-3.5))
    p.d.rectangle((left,top,right,bottom),fill='#F4F8FA',outline=LINE,width=2)
    for x in range(-3,11):
        X=pt((x,0))[0]
        p.d.line((X,top,X,bottom),fill=LINE,width=1 if x else 2)
        p.label(X,bottom+27,x,22,MUTED,'Regular','mm')
    for y in range(-3,4):
        Y=pt((0,y))[1]
        p.rule(left,Y,right,LINE,1 if y else 2)
        p.label(left-17,Y,y,23,MUTED,'Regular','rm')
    p.label(left-14,top-17,'y / m',22,MUTED,'Medium','rm')
    p.label(right+6,bottom+28,'x / m',22,MUTED,'Medium')
    for a in range(0,360,5):
        p.d.arc((*pt((-3,3)),*pt((3,-3))),a,a+3,fill=VIOLET,width=4)
    for w in (13,7):
        for a,b in zip(rows,rows[1:]):
            if abs(b['signed_m'])<1e-9:
                continue
            c='white' if w==13 else REV if b['signed_m']<0 else TRACK
            p.d.line([pt(a['pose']),pt(b['pose'])],fill=c,width=w)
    for i,j in [(121,127),(218,224),(307,314),(358,364)]:
        p.arrow(pt(rows[i-1]['pose']),pt(rows[j-1]['pose']),REV if rows[j-1]['signed_m']<0 else TRACK,6,19)
    x0,y0=pt((0,0))
    p.dot((x0,y0),9,'white',TRACK,4)
    p.label(x0-18,y0-23,'起点',23,INK,'Medium','rm')
    offsets=[(-49,-55),(67,18),(-21,66),(25,-69),(-65,-22),(0,-54),(29,-58)]
    for v,(dx,dy) in zip(rep['target_episodes'],offsets):
        x,y=pt(v['target'])
        c=ACCENT if 'arrived_ns' in v else WAIT
        p.d.line((x,y,x+dx,y+dy),fill=c,width=2)
        p.dot((x,y),7,'white' if c==WAIT else c,c if c==WAIT else 'white',2)
        badge(p,(x+dx,y+dy),v['id'],c,17,c==WAIT)
    x,y=pt(rows[182]['pose'])
    p.d.line((x,y,x+55,y-38,x+88,y-38),fill=VIOLET,width=3)
    p.dot((x,y),5,VIOLET,'white',2)
    p.label(x+97,y-39,'18.3 s  整车首次完全在圈外',24,VIOLET,'Bold')
    p.label(x+99,y+4,'原地转向，最近点距起点 3.028 m',22,MUTED)
    x,y=pt(rows[161]['pose'])
    p.dot((x,y),7,'white',VIOLET,3)
    p.d.line((x,y,x-24,y+31,x-78,y+31),fill=VIOLET,width=2)
    p.label(x-84,y+31,'16.2 s  车心出圈',22,VIOLET,'Medium','rm')
    x,y=pt(rows[-1]['pose'])
    p.label(x-20,y+42,'7 号位置已到，仍在转向',23,WAIT,'Medium','rm')
    p.label(130,997,'实心编号为已确认到达的目标，空心编号为未完成目标。轨迹按实体采样点连接。',23,MUTED)


def area(p,rep):
    rows=rep['samples'][:-1]
    left,right,top,bottom=1532,2314,315,734
    X=lambda t:round(left+t/40*(right-left))
    Y=lambda a:round(bottom-a/100*(bottom-top))
    p.label(1465,224,'累计实测面积  /  m²',32,INK,'Bold')
    p.label(right,225,'0.1–38.9 s',24,MUTED,'Medium','rm')
    for y in range(0,101,20):
        p.rule(left,Y(y),right,LINE)
        p.label(left-18,Y(y),y,23,MUTED,'Regular','rm')
    for t in range(0,41,5):
        p.d.line((X(t),top,X(t),bottom),fill=LINE,width=1)
        p.label(X(t),bottom+28,t,22,MUTED,'Regular','mm')
    Xc=X(18.3)
    for k in range(top,bottom,17):
        p.d.line((Xc,k,Xc,k+9),fill=VIOLET,width=3)
    p.label(Xc-12,top+25,'整车出圈',23,VIOLET,'Medium','rm')
    p.label(Xc-12,top+61,'18.3 s',22,VIOLET,'Medium','rm')
    step=[]
    for r in rows:
        x=X(r['frame']/10)
        y=Y(r['measured_m2'])
        if step:
            step.append((x,step[-1][1]))
        step.append((x,y))
    p.d.line(step,fill=ACCENT,width=5)
    for ns,i in rep['arrivals']:
        r=rows[ns//TICK-1]
        x,y=X(ns/1e9),Y(r['measured_m2'])
        p.d.line((x,y,x,y+44),fill=ACCENT,width=2)
        p.dot((x,y),6,ACCENT,'white',2)
        badge(p,(x,y+53),i,ACCENT,14)
    p.dot((Xc,Y(47.6928)),7,'white',VIOLET,3)
    p.label(Xc-32,Y(47.6928)-39,'47.69',23,VIOLET,'Medium','rm')
    p.dot(step[-1],8,ACCENT,'white',2)
    p.label(step[-1][0]-13,step[-1][1]-34,'94.40 m²',27,ACCENT,'Bold','rm')
    p.label(left+17,bottom-19,'3.81',22,ACCENT,'Medium')
    p.label(right,814,'仿真时间 / s',22,MUTED,'Regular','rm')
    p.label(1470,819,'执行扫体的支撑来源',26,INK,'Bold')
    for block in rep['executed_support_runs']:
        c=ACCENT if block['all_measured'] else '#9571B3'
        p.d.rectangle([X((block['first']-.5)/10),865,X((block['last']+.5)/10)-1,888],fill=c)
    p.key(1471,928,'#9571B3','部分或全部依靠先验',23)
    p.key(1855,928,ACCENT,'全由直测支撑，含历史直测',23)
    p.label(1470,992,'11.3 s 起连续全直测。末次同步记录在 38.9 s。',23,MUTED)


def figure(rep):
    p=Page(2400,1910)
    p.label(77,63,'Indoor 自主探索  |  7 次选点，6 次确认到达，第 7 次仍在转向',47,INK,'Bold')
    p.label(2322,64,'仿真记录  /  离线数据图',27,ACCENT,'Bold','rm')
    p.label(79,137,f"indoor_explorelongrvizcmu01   ·   实体行程 {rep['distance_m']:.3f} m，含倒车 {rep['reverse_m']:.3f} m   ·   390 次实体采样，389 次同步导航记录   ·   图中时间均为仿真时钟",26,MUTED)
    p.rule(78,180,2322)
    trajectory(p,rep)
    area(p,rep)
    p.rule(78,1040,2322)
    p.label(78,1092,'每次实际选点与执行结果',32,INK,'Bold')
    p.label(2322,1092,'1 号为启动目标，2–7 号来自路网枢纽。面积按每段结束时的最后一次同步记录计算。',24,MUTED,'Regular','rm')
    columns=[109,234,454,684,893,1116,1339,1540,1760,2115]
    labels=['编号','选点 / s','目标 (x, y) / m','目标朝向 / °','到达 / s','累计实测 / m²','本段新增 / m²','倒车 / m','后继通过 / 尝试','入选方案的后继 (x, y) / m']
    for x,label in zip(columns,labels):
        p.label(x,1157,label,23,MUTED,'Medium','mm')
    p.rule(78,1189,2322)
    for j,v in enumerate(rep['target_episodes']):
        x,y,a=v['target']
        next_goal=v['successor']['target'] if v['successor'] else None
        t=1219+j*55
        c=ACCENT if 'arrived_ns' in v else WAIT
        badge(p,(columns[0],t),v['id'],c,16,c==WAIT)
        table=[f"{v['stamp_ns']/1e9:.1f}",f"({x:.2f}, {y:.2f})",f'{degrees(a):.1f}',
               f"{v['arrived_ns']/1e9:.1f}" if 'arrived_ns' in v else '未完成',
               f"{v['end_area_m2']:.4f}",f"+{v['added_m2']:.4f}",f"{v['reverse_m']:.3f}",
               f"{v['verified_continuations']} / {v['continuation_trials']}" if v['continuation_trials'] else '未尝试',
               f"({next_goal[0]:.2f}, {next_goal[1]:.2f})" if next_goal else '无']
        for i,(cx,val) in enumerate(zip(columns[1:],table),1):
            fg=c if i==4 else REV if i==7 and v['reverse_m'] else INK
            p.label(cx,t,val,24,fg,'Medium','mm')
        p.rule(78,t+28,2322,LINE,1)
    p.label(78,1625,'后继评估',26,INK,'Bold')
    p.label(272,1625,'13 次尝试中 8 次通过，5 次未通过，日志未列逐次原因。4–6 号方案带后继，下一次选点均另选目标。未记录导航失败或失败回退。',24,INK)
    p.label(78,1681,'采样结束',26,WAIT,'Bold')
    p.label(272,1681,'38.8 s 抵达 7 号目标的位置。39.0 s 车头与目标朝向还差 4.68°，执行状态仍为 tracking。末帧没有同戳地图或导航回执。',24,INK)
    p.rule(78,1725,2322)
    p.label(78,1770,'面积取导航记录 measured_m2，按 0.04 m 世界格去重。首帧 3.8112 m²，后续新增 90.5888 m²。起点先验本身不计入实测，未估算覆盖率。',23,MUTED)
    p.label(78,1820,'越界按 0.93 × 0.70 m 车体矩形到起点的最短距离判定。第 183–389 帧共 207 次同步回执显示，执行扫体全由直测支撑。',23,MUTED)
    e,g=rep['sweep']['envelope'],rep['sweep']['ground']
    p.label(78,1870,f"定高平面运动学仿真。事后静态网格检查了 {e['intervals']:,} 个扫体区间和 {g['probes']:,} 个地面采样点，未见异常标记。未验证轮胎和接触动力学。",23,MUTED)
    p.save('long_explore')


if __name__=='__main__':
    result=audit()
    figure(result)
    (OUT/'long_explore.json').write_text(json.dumps(result,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
