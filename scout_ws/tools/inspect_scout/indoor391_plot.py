"""Two separate Indoor process plots and the TARE→Scout hand-off diagnostic.

Read the original archived receipts, same-stamp controls and independently
decoded CDR summaries. Never fill a missing map, score a pair, or invoke ROS.
"""
from collections import Counter
from math import cos, sin, hypot, dist, ceil, remainder, tau
from pathlib import Path
import json
import subprocess
import sys

from draw import WS, OUT, Page, font, INK, MUTED, BG, TRACK, ACCENT, require
from frontier_plot import equal_xy_transform, check_xy_fit
from ticks_run import digest, read

ROOT=Path('/mnt/data/scout_research_20261219/sim77')
REF=WS/'evidence/exploration/tunnel120'
T,S='tare39_01','scout39_01'
TICK=100000000
BLUE,TEAL,RED,AMBER,PURPLE=TRACK,ACCENT,'#A62B36','#A7470A','#79379F'
GRID,FRAME,PALE,ORANGE_BG='#CFDCE3','#90A7B2','#EAF2F6','#FBEDE2'
C={'forward':BLUE,'reverse':PURPLE,'left':TEAL,'right':AMBER,'wait':'#667989'}
SOURCES={}


def src(p,lines=False):
    SOURCES[str(p.relative_to(WS) if p.is_relative_to(WS) else p)]=digest(p)
    if lines:
        with p.open() as f: return [json.loads(x) for x in f]
    return read(p)


def near(x,y,tol=1e-7): return abs(x-y)<tol

def mode(ds,da):
    if abs(ds)>1e-8: return 'forward' if ds>0 else 'reverse'
    if abs(da)>1e-8: return 'left' if da>0 else 'right'
    return 'wait'


def closest(x,y,a):
    # Exact horizontal minimum radius over the oriented physical vehicle rectangle.
    return hypot(max(0,abs(x*cos(a)+y*sin(a))-.465),max(0,abs(y*cos(a)-x*sin(a))-.35))


def load_run(name):
    path=ROOT/name
    tare=name==T
    raw=src(path/'feedback/trajectory.jsonl',True)
    term=src(path/'feedback/terminal.json')
    audit=src(path/'audit.jsonl',True)
    sweep=src(path/'sweep.json')
    cap=src(path/'capture.json')
    result=src(path/'result.json')
    rel=src(path/'released.json')
    require(sweep['trajectory_sha256']==digest(path/'feedback/trajectory.jsonl') and
            sweep['ok'] and sweep['poses']==len(raw)==term['frames']==term['published_steps']==391
            and term['intervals']==390 and term['locked'] and not term['motion_issued'] and
            rel['owned_simulations_running']==0 and rel['GPU_use_released'],'controller boundary')
    require(result['entity_frames_at_stop']==391 and result['terminal_verified']==tare and
            cap['complete']==tare and cap['ready']==tare and cap['continuous_pairs']==(391 if tare else 76)
            and cap['missing_ns']['/scout/ht']==([] if tare else [77*TICK]) and
            cap['counts']['/scout/ht']==(391 if tare else 390) and
            all(not miss for k,miss in cap['missing_ns'].items() if k!='/scout/ht'),'capture status')
    require((path/'feedback/seal.json').is_file()==(path/'feedback/closed.json').is_file()==tare,
            'closure status')
    if tare:
        require(result['reason']=='terminal_receipt_sealed' and result['safety_ok'] and
                rel['native_exit']['codes']==dict(terrain=-6,extended=-6,native=0)
                and not rel['native_exit']['all_clean_shutdown'] and rel['native_exit']['all_reaped'],
                'TARE seal and shutdown')
    else:
        require(result['reason']=='incomplete' and 'incomplete observation' in result['error']
                and result['safety_ok'] is None, 'failed archive must remain unsealed')
    by={}
    for name1 in ('ht','odom','points','navigation_status','path'):
        messages=[r.get('result',r) for r in audit if r['topic']==name1]
        by[name1]={r['stamp_ns']:r for r in messages}
        require(len(messages)==len(by[name1])==391,'observer completeness '+name1)
    status=[x['source_status'] for x in raw[1:]]+[term['source_status']]
    rows=[]
    for v,(q,n) in enumerate(zip(raw,status,strict=True),1):
        ns=v*TICK
        nxt=raw[v] if v<391 else term
        h=by['ht'][ns]
        odom=by['odom'][ns]
        pose=[q[k] for k in ('x','y','yaw')]
        require(q['stamp_ns']==n['stamp_ns']==nxt['source_plan_ns']==nxt['nav_ack_ns']==ns and
                n['version']==nxt['source_version']==v and n==by['navigation_status'][ns] and
                dist(odom['xyz'][:2],pose[:2])<1e-7 and near(odom['yaw'],pose[2]) and
                dist(q['odom_xyyaw'],pose)<1e-7 and dist(n['measured_pose'][:3],pose)<1e-7 and
                by['points'][ns]['points']==q['points'] and by['path'][ns]['poses']==n['path_poses'] and
                near(n['measured_m2'],n['measured_cells']*.0016) and h['resolution']==.04 and
                all(n[k]==0 for k in ('executed_unsupported_cells','executed_expired_prior_cells','executed_hard_cells')),
                f'{name} v{v} entity/observer')
        row=dict(v=v,t_s=(v-1)/10,pose=pose,relative_body_radius_m=closest(*pose),state=q['state'],
                 prior_cells=n['executed_prior_cells'],measured_cells=n['measured_cells'],
                 nav_measured_m2=n['measured_m2'],observer_local_me=h['me'],raw_ht=tare or v!=77,
                 source_status=n['status'],goal=n['target'],prefix=n.get('intermediate_target'),
                 ticks=n.get('exploration_choice',{}).get('control_ticks'),outgoing=None)
        if v<391:
            ds=nxt['signed_m']; da=nxt['turn_rad']
            require(near(dist(pose[:2],[nxt['x'],nxt['y']]),abs(ds)) and
                    near(remainder(nxt['yaw']-pose[2],tau),da) and
                    (abs(ds)<1e-8 or abs(da)<1e-8) and (n['ok'] or (ds==0 and da==0)),
                    f'{name} v{v} signed motion')
            row['outgoing']=dict(d_m=ds,d_rad=da,action=mode(ds,da),readback_v=v+1)
        rows.append(row)
    motions=[x['outgoing'] for x in rows[:-1]]
    stats=Counter(e['action'] for e in motions)
    distance=sum(abs(e['d_m']) for e in motions)
    reverse=sum(-min(0,e['d_m']) for e in motions)
    turn=sum(abs(e['d_rad']) for e in motions)
    require(near(distance,sweep['distance_m']) and near(turn,sweep['absolute_turn_rad']),'sweep summary')
    outside=[r['v'] for r in rows if r['relative_body_radius_m']>3]
    require(outside==list(range(108 if tare else 103,392)),'body exit')
    last_move=max(m['readback_v'] for m in motions if abs(m['d_m'])>1e-8)
    last_gain=max(b['v'] for a,b in zip(rows,rows[1:]) if a['measured_cells']<b['measured_cells'])
    require(all(b['measured_cells']>=a['measured_cells'] for a,b in zip(rows,rows[1:])),'measured count')
    reached=[r['v'] for r in rows if r['state']=='reached']
    dispatch=[r['v'] for r in rows if r['source_status'].startswith('verified')]
    if tare:
        require(dispatch==list(range(5,391,5)) and not reached and last_move==230 and last_gain==236 and
                all(q['pose'][:2]==[8.36,0.] for q in rows[229:]) and
                stats['forward']==209 and stats['wait']==4 and stats['left']+stats['right']==177
                and rows[235]['measured_cells']==46663 and rows[229]['measured_cells']==46595 and
                [x['action'] for x in motions[:4]]==['wait']*4,'pivot onset or initial waiting')
    else:
        require(dispatch==[1,22,85,196,314] and reached==dispatch[1:] and
                all(dist(rows[r-1]['pose'],rows[s-1]['goal'])<1e-7 and r-s==rows[s-1]['ticks']
                    for r,s in zip(reached,dispatch)) and
                rows[313]['ticks']==119 and rows[-1]['state']=='tracking' and
                rows[76]['observer_local_me']==28002 and rows[76]['measured_cells']==28008 and
                rows[75]['measured_cells']==27845 and
                near(dist(rows[-1]['pose'][:2],rows[313]['goal'][:2]),hypot(1.52,1.48)) and
                all(r['outgoing']['action']=='reverse' for r in rows[-60:-1]) and
                near(reverse,3.3375440072),'Scout receipt-only findings')
    return dict(name=name,rows=rows,status=result,capture=cap,raw_sealed=tare,
            native_exit=rel.get('native_exit'),first_body_outside=outside[0],last_position_readback=last_move,
            last_growth_readback=last_gain,dispatch=dispatch,reached=reached,actions=dict(stats),
            distance_m=distance,reverse_m=reverse,absolute_turn_rad=turn,
            last_target_distance_m=dist(rows[-1]['pose'][:2],rows[-1]['goal'][:2]),
            terminal_motion_issued=term['motion_issued'],actual_intervals=len(motions),task_seconds=39.,
            terminal_state=rows[-1]['state'],area_source='raw world-grid union' if tare else
            'world-grid union through v76 only. Navigation receipts v78–391 marked separately. No v77 substitution.')


def bridge(run):
    d=ROOT/T/'bridge/evidence/tare'/T
    native=src(d/'native.jsonl',True)
    decisions=src(d/'decisions.jsonl',True)
    by={(q['event'],q['index']):q for q in native if q['event'] in ('local_path','global_path','way_point')}
    resid=src(REF/'indoor391_residual.json')
    tangent=src(REF/'indoor391_tangents.json')
    waiting=src(REF/'indoor391_waits.json')
    bounds={e['version']:e for e in resid['boundaries']}
    rows=run['rows']; updates=[]
    require(all(tangent['sha256'][k]==digest(d/(k+'.jsonl')) for k in ('decisions','native','receipts'))
            and waiting['closure']==resid['binding']['closure'] and
            waiting['closure']['trajectory_sha256']==digest(ROOT/T/'feedback/trajectory.jsonl'),
            'source fingerprints')
    for v,(a,r) in enumerate(zip(decisions,rows,strict=True),1):
        n=a['navigation']
        require(v==a['index']==n['version'] and n['measured_cells']==r['measured_cells'] and
                a['tare']['goal']==r['goal'] and n.get('intermediate_target')==r['prefix'],'bridge binding')
        if v%5: continue
        wp=by['way_point',v]['xyz']
        require(a['tare']['state']=='new' and a['tare']['sensor_xyz']==wp and
                dist(a['path'][-1],r['prefix'])<1e-7 and dist(a['path'][0],r['pose'])<1e-7,
                'native waypoint and published Path')
        turn_steps=[]
        for p,q in zip(a['path'],a['path'][1:]):
            if dist(p[:2],q[:2])>1e-8: break
            da=remainder(q[2]-p[2],tau)
            for j in range(ceil(abs(da)/.12-1e-9)):
                turn_steps.append(min(.12,abs(da)-.12*j)*(1 if da>0 else -1))
        u=dict(v=v,t_s=r['t_s'],original_xyz=wp,lattice=n['lattice_goal'],prefix=r['prefix'],
               start_pose=r['pose'],leading_turns_rad=turn_steps,first_translation_step=1+len(turn_steps),
               actual=[z['outgoing'] for z in rows[v-1:min(v+4,390)]])
        if v>=230:
            b=bounds[v]
            require(all(by[k,v]['xyz']==by[k,230]['xyz'] for k in ('local_path','global_path'))
                    and n['prefix_source']=='measured_hub' and n['intermediate'] and
                    b['old']['residual_valid'] and b['old']['every_substep_passes'] and b['different_first']
                    and b['selected_end']==r['prefix'] and b['new_target']==n['lattice_goal'] and
                    b['old']['tick_to_translation']==(1 if v%10==0 else 3) and
                    b['selected']['tick_to_translation']==len(turn_steps)+1==(8 if v%10==0 else 6) and
                    len(u['actual'])==(1 if v==390 else 5) and
                    all(q['d_m']==0 and near(q['d_rad'],turn_steps[i])
                        for i,q in enumerate(u['actual'])), 'prefix pivot checks')
            u['old_first_translation_step_on_single_map']=b['old']['tick_to_translation']
            u['old_single_map_valid']=b['old']['residual_valid']
            u['selected_path_xy']=[p[:2] for p in a['path']]
        updates.append(u)
    first=updates[:2]
    require(first[0]['original_xyz']==first[1]['original_xyz'] and
            first[0]['lattice']==first[1]['lattice'] and
            dist(first[0]['prefix'][:2],[.80,0])<1e-7 and dist(first[1]['prefix'][:2],[1.56,.12])<1e-7
            and [q['action'] for q in first[1]['actual']]==['left']*4+['forward'],'early turn')
    last=[u for u in updates if u['v']>=230]
    dr=dist(last[1]['original_xyz'][:2],last[2]['original_xyz'][:2])
    ds=dist(last[1]['prefix'][:2],last[2]['prefix'][:2])
    moves=[q for u in last for q in u['actual']]
    flips=sum(a['action']!=b['action'] for a,b in zip(moves,moves[1:]))
    require(len(last)==33 and flips==32 and len(moves)==161 and
            all(u['original_xyz']==last[1+(i-1)%2]['original_xyz'] and
                u['prefix']==last[1+(i-1)%2]['prefix'] for i,u in enumerate(last) if i) and
            near(dr,.030587436) and near(ds,.96) and near(sum(abs(q['d_rad']) for q in moves),18.796723,1e-6)
            and near(sum(q['d_rad'] for q in moves),.12) and
            [len(by[k,230]['xyz']) for k in ('local_path','global_path')]==[105,5] and
            tangent['sign_changes']==flips and tangent['last_growth']==236 and
            resid['pivot_from_230']['residual_valid']==33,'pivot geometry and archive crosscheck')
    return dict(updates=updates,after_v235_waypoint_gap_m=dr,after_v235_prefix_gap_m=ds,
                pivot_reversals=flips,pivot_steps=len(moves),pivot_absolute_turn_rad=sum(abs(q['d_rad']) for q in moves),
                pivot_net_turn_rad=sum(q['d_rad'] for q in moves),path_xyz_unchanged_over_33_updates=True,
                control='Native TARE every five scans, Scout path selection, simulation path tracker.',
                note='Old-path single-map feasibility comes from indoor391_residual.json. No old continuation was executed.')


def bind_cdr(runs,detail):
    maps=src(OUT/'indoor391_map.json')
    checks=src(OUT/'indoor391_bridge.json')
    for name,run in runs.items():
        decoded=maps['runs'][name]['frames']
        for row,f in zip(run['rows'],decoded,strict=True):
            v=row['v']
            require(v==f['v'] and dist(row['pose'],f['pose'])<1e-7 and
                    near(row['nav_measured_m2'],f['nav_measured_m2']),'wire status or pose')
            if row['raw_ht']:
                require(near(row['observer_local_me']*.0016,f['local_measured_m2']),'local HT')
            else: require(f['local_measured_m2'] is None,'no v77 replacement')
            if name==T or v<=76:
                require(near(f['union_m2'],row['nav_measured_m2']),'independent world-grid union')
            else: require(f['union_m2'] is None,'no inferred union')
            row['independent_world_m2']=f['union_m2']
    for r,b in zip(runs[T]['rows'],checks['frames'],strict=True):
        require(r['v']==b['v'] and dist(r['pose'],b['pose'])<1e-7 and
                r['measured_cells']==b['measured_cells'],'second readback')
    for u in detail['updates']:
        f=checks['frames'][u['v']-1]
        require(dist(f['sensor_xyz'],u['original_xyz'])<1e-7 and
                dist(f['prefix'],u['prefix'])<1e-7,'bridge frame crosscheck')


class Sheet(Page):
    """Detect text clipping and collisions on the final raster, including the footer."""
    def __init__(self,w,h):
        super().__init__(w,h); self.labels=[]
    def label(self,x,y,t,size=25,color=INK,weight='Regular',anchor='lm'):
        box=self.d.textbbox((x,y),str(t),font=font(size,weight),anchor=anchor)
        l,b,r,d=box
        require(l>=15 and b>=15 and r<self.im.width-15 and d<self.im.height-15,'off page '+str(t))
        for (x0,y0,x1,y1),other in self.labels:
            require(min(x1,r)<=max(x0,l) or min(y1,d)<=max(y0,b),'text overlap '+str(t)+' / '+other)
        self.labels.append((box,str(t)))
        super().label(x,y,t,size,color,weight,anchor)


def header(p,title,sub,tag,tagcolor):
    p.label(75,72,title,49,INK,'Bold')
    p.label(2085,74,tag,26,tagcolor,'Bold','rm')
    p.label(77,145,sub,27,MUTED)
    p.rule(75,194,2085)


def map_plot(p,run):
    tare=run['name']==T
    rows=run['rows']
    xb=(-3.85,15.5);yb=(-3.9,3.9)
    xy,b,scale=equal_xy_transform(xb,yb,155,330,1220,507)
    left,top,right,bottom=b
    pts=[r['pose'][:2] for r in rows]
    check=check_xy_fit(pts+[(a,b) for a in (-3,3) for b in (-3,3)]+([] if tare else [rows[-1]['goal'][:2]]),
                       xb,yb,b,xy,13.)
    p.label(76,251,'01   车心实际轨迹',34,INK,'Bold')
    p.label(1373,253,'世界坐标  ·  横纵等比例  ·  灰圈为起点 3 m 先验边界',23,MUTED,'Medium','rm')
    for x in range(-2,16,2):
        u=xy(x,0)[0]; p.d.line((u,top,u,bottom),fill=GRID,width=1)
        p.label(u,bottom+27,x,22,MUTED,anchor='mm')
    for y in (-3,-2,-1,0,1,2,3):
        v=xy(0,y)[1]; p.rule(left,v,right,GRID)
        p.label(left-17,v,y,22,MUTED,anchor='rm')
    p.label(left-15,top-25,'y / m',22,MUTED,'Medium','rm')
    p.label(right+12,bottom+26,'x / m',22,MUTED,'Medium')
    p.d.rectangle(b,outline=FRAME,width=2)
    p.d.ellipse([xy(-3,3),xy(3,-3)],outline='#758994',width=3)
    for a,c in zip(rows,rows[1:]):
        if a['outgoing']['action'] in ('forward','reverse'):
            p.d.line([xy(*a['pose'][:2]),xy(*c['pose'][:2])],fill=C[a['outgoing']['action']],width=8)
    for v in [1,391]+([] if tare else run['reached']):
        r=rows[v-1]; p.dot(xy(*r['pose'][:2]),10,INK if v in (1,391) else BLUE,BG,3)
    def call(v,dx,dy,txt,col=INK):
        u,w=xy(*rows[v-1]['pose'][:2]); a=u+dx;b=w+dy
        p.d.line((u,w,a,b),fill=col,width=2)
        p.label(a,b+(-26 if dy<0 else 24),txt,23,col,'Bold','mm')
    call(1,-29,74,'起点')
    if tare:
        call(391,72,-80,'v230–391 车心不动',TEAL)
        p.label(*xy(8.36,-1.15),'(8.36, 0) m',24,INK,'Bold','mm')
        p.label(*xy(5.73,.88),'前进',22,BLUE,'Bold','mm')
        x,y=xy(4.65,.49);p.arrow((x,y),xy(6.8,.49),BLUE,4,16)
    else:
        for v,dx,dy,lab in [(22,20,-61,'v22'),(85,60,-67,'v85'),(196,0,67,'v196'),(314,-76,47,'v314'),(391,-64,-75,'v391')]:
            call(v,dx,dy,lab)
        gx,gy=xy(*rows[-1]['goal'][:2])
        p.d.polygon([(gx,gy-12),(gx+12,gy),(gx,gy+12),(gx-12,gy)],outline=RED,width=4)
        p.label(gx,gy-40,'未达目标',22,RED,'Bold','mm')
        p.label(*xy(13.18,-1.64),'倒行',23,PURPLE,'Bold','mm')
        p.label(*xy(5.96,1.85),'前进',23,BLUE,'Bold','mm')
    p.label(1460,253,'任务记录',31,INK,'Bold')
    lines=([('391 次观测，390 个控制间隔',INK),('任务时长 39.0 s，实驶 8.379 m',INK),
           ('0.0–0.4 s 等待首批五扫路点',MUTED),('v108 车身首次完全离开先验圈',MUTED),
           ('22.9 s 后连续原地转向',TEAL),('161 步均获准，32 次换向',INK),
           ('末次实测增加在 23.5 s',INK),('随后 15.5 s 没有新增实测格',MUTED)]
           if tare else
           [('391 次实体回读，390 个控制间隔',INK),('任务时长 39.0 s，实驶 15.488 m',INK),
           ('v103 车身首次完全离开先验圈',MUTED),('选定 5 个目标，回执确认到达 4 个',INK),
           ('v314 起追踪最后一个目标',PURPLE),('已执行 77 / 119 步，末段倒行',INK),
           ('末帧车心 (12.88, 0.40) m',INK),('距目标 (14.40, 1.88) m 仍有 2.122 m',MUTED)])
    for j,(line,color) in enumerate(lines):
        p.label(1460,342+61*j+(41 if j>=4 else 0),line,26,color,'Bold' if j in (0,4) else 'Regular')
    p.rule(1460,560,2075)
    return dict(box_px=list(b),bounds_m=[xb,yb],scale=scale,check=check)


def area_plot(p,run):
    tare=run['name']==T; rows=run['rows']
    p.label(76,949,'02   累计实测面积与逐步动作',34,INK,'Bold')
    p.label(2081,948,'世界格去重  ·  每格 0.04 × 0.04 m  ·  不计先验  ·  任务从 v1 开始',24,MUTED,'Medium','rm')
    l,t,w,h=157,1055,1890,351
    X=lambda v:l+w*(v-1)/390
    Y=lambda a:t+h-a*h/120.
    if tare:p.d.rectangle((X(230),t,X(391),t+h),fill='#E8F4EF')
    else:p.d.rectangle((X(77),t,X(391),t+h),fill='#FDF4EB')
    for a in (0,20,40,60,80,100,120):
        p.rule(l,Y(a),l+w,GRID,2)
        p.label(l-17,Y(a),a,22,MUTED,anchor='rm')
    for s in (0,5,10,15,20,25,30,35,39):
        u=X(1+s*10)
        p.d.line((u,t,u,t+h),fill=GRID,width=1)
        p.label(u,1510,s,22,MUTED,anchor='mm')
    p.label(l-14,t-37,'面积 / m²',22,MUTED,'Medium','rm')
    p.label(l-14,1452,'动作',23,MUTED,'Medium','rm')
    p.label(l+w,1561,'任务时间 / s',23,MUTED,'Medium','rm')
    solid=[(X(r['v']),Y(r['independent_world_m2'])) for r in rows if r['independent_world_m2'] is not None]
    p.d.line(solid,fill=BLUE,width=6,joint='curve')
    p.dot(solid[0],7,BLUE);p.dot(solid[-1],8,BLUE)
    if tare:
        p.d.line((X(230),t,X(230),t+h),fill=TEAL,width=3)
        p.label(X(230)-20,Y(106),'22.9 s  停止平移',25,TEAL,'Bold','rm')
        p.label(X(236)+36,Y(106),'23.5 s  最后一次增长',25,TEAL,'Bold')
        p.label(X(382),Y(87),'74.6608 m²',25,BLUE,'Bold','rm')
        p.dot((X(236),Y(rows[235]['independent_world_m2'])),9,TEAL)
        p.label(X(242),Y(45),'车心停止平移后再增 68 格，合计 0.1088 m²',24,TEAL,'Medium')
        p.label(X(13),Y(88),'391 张原始 HT 地图均可复算',24,BLUE,'Bold')
    else:
        p.d.line((X(77),t,X(77),t+h),fill=RED,width=3)
        # This is an entirely separate stream, starting v78. No segment crosses the HT gap.
        for j in range(77,len(rows)-1,5):
            seg=[(X(r['v']),Y(r['nav_measured_m2'])) for r in rows[j:min(len(rows),j+4)]]
            if len(seg)>1:p.d.line(seg,fill=AMBER,width=5,joint='curve')
        p.dot((X(391),Y(rows[-1]['nav_measured_m2'])),8,AMBER)
        p.label(X(77)+25,Y(105),'v77  缺原始 HT',26,RED,'Bold')
        p.label(X(77)+25,Y(90),'任务 7.6 s，消息戳 7.7 s',23,RED)
        p.label(X(74),Y(61),'v76  44.5520 m²',23,BLUE,'Bold','rm')
        p.label(X(195),Y(33),'橙色虚线仅为 v78 起的导航累计回执',25,AMBER,'Bold')
        p.label(X(195),Y(18),'无法用原始地图复核这段历史并集',23,MUTED)
    for r in rows[:-1]:
        v=r['v'];p.d.rectangle((X(v),1435,X(v+1),1468),fill=C[r['outgoing']['action']])
    labels=[('forward','前进'),('reverse','倒行'),('left','左转'),('right','右转'),('wait','等待首批路点' if tare else '到达后静止')]
    x=l
    for k,label in labels:
        if k not in run['actions']:continue
        p.d.rectangle((x,1551,x+30,1572),fill=C[k])
        p.label(x+44,1561,f"{label} {run['actions'][k]} 步",23,INK,'Medium')
        x+=294
    if tare:
        p.label(78,1647,'78 批原版 TARE 路点交由 Scout 规划和控制。第 391 帧只签收，未继续执行。',27,INK,'Bold')
        p.label(78,1700,'原生规划进程退出码为 0。两地形进程退出码均为 −6，全部进程已回收。此次封存不代表进程均正常退出。',24,MUTED)
    else:
        p.label(78,1647,'v77 主订阅留有 28,002 格局部实测摘要，旁路没有对应的原始地图，独立累计止于 v76。',26,RED,'Bold')
        p.label(78,1700,'第 391 帧有末次签收，正式封存失败。未补地图，未将导航回执作为独立实测，也未计算配对分数。',24,MUTED)
    p.rule(76,1755,2080)
    p.label(77,1805,f"来源   {run['name']}   /   Indoor 运动学闭环仿真   /   位置和动作取实体回读   /   100 ms 每步   /   离线复核",22,MUTED)


def render_run(run):
    p=Sheet(2160,1870)
    if run['name']==T:
        header(p,'五扫路点交给 Scout 后，末段 16.1 秒只转不移',
               '原版 TARE 每五扫输出一个路点。Scout 选择中间目标并规划，仿真跟踪器逐步执行。结果仅代表这套组合。',
               'Indoor 闭环仿真   /   已封存',TEAL)
        name='indoor391_tare'
    else:
        header(p,'Scout 走完 39 秒，原始地图在第 77 帧缺一张',
               '本轮保留了实体轨迹和控制回执。缺帧中断独立面积核验，末态未封存，不能作为正式对照。',
               'Indoor 闭环仿真   /   归档失败',RED)
        name='indoor391_scout'
    run['map_layout']=map_plot(p,run)
    area_plot(p,run)
    p.save(name)
    return dict(name=name,sha256=digest(OUT/(name+'.png')),checked_text_boxes=len(p.labels))


def focus_graph(p,run,detail):
    row=run['rows']
    u={a['v']:a for a in detail['updates']}
    p.label(75,252,'01   从最后 5 步前进，到第一轮反复转向',34,INK,'Bold')
    p.label(2080,254,'任务 22.4–25.9 s  ·  每列 5 个控制间隔  ·  每步 0.1 s',24,MUTED,'Medium','rm')
    l=382;w=1624;X=lambda v:l+(v-225)*w/35
    for j,v in enumerate(range(225,260,5)):
        if j%2:p.d.rectangle((X(v),341,X(v+5),971),fill=PALE)
    for v in range(225,261,5):
        x=X(v)
        p.d.line((x,340,x,971),fill=FRAME if v==230 else GRID,width=3 if v==230 else 2)
        p.label(x,314,'v'+str(v),24,TEAL if v==230 else MUTED,'Bold','mm')
        p.label(x,1010,f'{(v-1)/10:.1f}',23,MUTED,'Medium','mm')
    p.label(76,314,'更新帧',23,MUTED,'Medium')
    p.label(76,1010,'任务时间 / s',23,MUTED,'Medium')
    for y,lab,unit in [(405,'TARE 原始路点','y / m'),(578,'Scout 前缀终点','y / m'),
                       (755,'车体航向回读','弧度 / rad'),(922,'实际动作','各步逐次回读')]:
        p.label(76,y-16,lab,26,INK,'Bold');p.label(76,y+27,unit,22,MUTED)
    # Every native observation is plotted at its batch boundary and subsequently held.
    for key,y0,y1,top,height,fmt,col in [('original_xyz',2.14,2.25,365,106,'.4f',PURPLE),
                                         ('prefix',0,1.0,548,98,'.2f',BLUE)]:
        Y=lambda a:top+(y1-a)*height/(y1-y0)
        for value in ([2.15,2.23] if key=='original_xyz' else [0.,.96]):
            p.rule(l,Y(value),l+w,GRID,1)
            p.label(l-16,Y(value),f'{value:.2f}',20,MUTED,'Medium','rm')
        for v in range(225,260,5):
            y=Y(u[v][key][1]); yn=Y(u[v+5][key][1])
            p.rule(X(v),y,X(v+5),col,5)
            if v<255:p.d.line((X(v+5),y,X(v+5),yn),fill=col,width=3)
            p.dot((X(v),y),8,col,BG,2)
            p.label(X(v+2.5),y+(-26 if y>top+57 else 29),format(u[v][key][1],fmt),22,col,'Bold','mm')
        p.rule(75,top+height+31,2079,GRID,1)
    Y=lambda a:836-a*193
    for v in (0.,.3,.6):
        p.rule(l,Y(v),l+w,GRID,1);p.label(l-16,Y(v),f'{v:.1f}',20,MUTED,'Medium','rm')
    p.d.line([(X(v),Y(row[v-1]['pose'][2])) for v in range(225,261)],fill=INK,width=4)
    for v in range(225,261):p.dot((X(v),Y(row[v-1]['pose'][2])),6,INK,BG,1)
    p.rule(75,868,2079,GRID,1)
    for v in range(225,260):
        q=row[v-1]['outgoing']; a=q['action']; color=C[a]
        p.d.rectangle((X(v)+1,891,X(v+1)-1,925),fill=color)
    for v in range(225,260,5):
        a=row[v-1]['outgoing']['action']
        p.label(X(v+2.5),952,dict(forward='前进 20 cm',left='左转 5 步',right='右转 5 步')[a],22,C[a],'Bold','mm')
    p.label(77,1082,'v235 起，两个原始路点的平面距离为 3.06 cm。量化车心目标相差 4 cm，Scout 选定的前缀终点相差 96 cm。',26,INK,'Bold')
    p.label(77,1131,'图中前两行仅显示 y 坐标。v230 是单独一批，未计入 3.06 cm。末段 33 批的原生局部路径和全局路径各自保持相同的有序 XYZ。',23,MUTED)


def focus_paths(p,detail):
    p.label(75,1227,'02   当批路径何时才能平移',34,INK,'Bold')
    p.label(2080,1228,'实色为实体回读  ·  空框为原路径后续动作，未执行',24,MUTED,'Medium','rm')
    u={a['v']:a for a in detail['updates']}
    xb=(8.14,9.90);yb=(-.26,1.23)
    xy,b,ppm=equal_xy_transform(xb,yb,153,1342,675,528)
    check=check_xy_fit(u[230]['selected_path_xy']+u[235]['selected_path_xy'],xb,yb,b,xy,12)
    left,top,right,bottom=b
    for x in (8.4,8.8,9.2,9.6):
        xx=xy(x,0)[0];p.d.line((xx,top,xx,bottom),fill=GRID,width=1)
        p.label(xx,bottom+26,f'{x:.1f}',21,MUTED,anchor='mm')
    for y in (0,.4,.8,1.2):
        yy=xy(8,y)[1];p.rule(left,yy,right,GRID,1)
        p.label(left-15,yy,f'{y:.1f}',21,MUTED,anchor='rm')
    p.label(left-14,top-25,'y / m',21,MUTED,'Medium','rm');p.label(right+10,bottom+26,'x / m',21,MUTED,'Medium')
    p.d.rectangle(b,outline=FRAME,width=2)
    for v,color in [(230,TEAL),(235,AMBER)]:
        q=u[v]['selected_path_xy']
        points=[xy(*p0)for p0 in q]
        for j,(a,b1) in enumerate(zip(points,points[1:])):
            if dist(a,b1)<1:continue
            c=tuple(i+.72*(k-i) for i,k in zip(a,b1))
            p.d.line([a,c],fill=color,width=5)
        p.dot(points[-1],11,BG,color,4)
    start=xy(8.36,0)
    p.dot(start,12,INK,BG,3)
    p.label(*xy(8.43,-.145),'固定车心',22,INK,'Bold','mm')
    p.label(*xy(9.42,1.106),'v230  (9.60, 0.96)',22,TEAL,'Bold','mm')
    p.label(*xy(9.38,.15),'v235  (9.60, 0)',22,AMBER,'Bold','mm')
    p.label(*xy(8.51,.804),'核准的路径',22,MUTED,'Medium','mm')
    p.label(*xy(8.51,.677),'平移均未执行',22,MUTED,'Medium','mm')
    p.label(935,1344,'同一批路径的步号',26,INK,'Bold')
    begin=1160;dx=109
    for j in range(8):p.label(begin+dx*j+dx/2,1401,str(j+1),23,MUTED,'Medium','mm')
    for y,v,col,sign in [(1467,230,TEAL,'左转'),(1581,235,AMBER,'右转')]:
        p.label(935,y,'v'+str(v),27,col,'Bold')
        q=u[v];before=q['first_translation_step']-1
        for j in range(before+1):
            a=begin+dx*j+3; fill=col if j<5 else BG
            color=col if j<before else BLUE
            p.d.rectangle((a,y-32,a+dx-7,y+32),fill=fill,outline=color,width=3)
            p.label(a+(dx-7)/2,y,'平移' if j==before else sign,22,BG if j<5 else color,'Bold','mm')
    split=begin+dx*5
    p.d.line((split,1363,split,1643),fill=RED,width=3)
    p.label(split,1676,'第 5 步后收到下一批路点',24,RED,'Bold','mm')
    p.label(935,1751,'v230 计划先左转 7 步，下一批到来时只转了 5 步。',25,TEAL,'Bold')
    p.label(935,1804,'v235 计划先右转 5 步，准备平移时又收到新路点。',25,AMBER,'Bold')
    p.label(935,1856,'32 批各执行 5 步。v390 末批只执行 1 步，v391 仅签收。',23,MUTED)
    p.rule(76,1960,2082)
    p.label(76,2017,'首转与持续停滞发生在不同时刻',30,INK,'Bold')
    p.label(76,2077,'v5 与 v10 的原始路点都在 (8.8725, 0.30) m。Scout 前缀终点从 (0.80, 0) 变为 (1.56, 0.12) m，v10 起左转 4 步后恢复平移。',24,INK)
    p.label(76,2133,'v230–391 车心固定在 (8.36, 0) m。161 步原转，换向 32 次，累计绝对转角 18.797 rad，净转角 +0.120 rad。v236 后实测面积不再增加。',24,INK)
    p.label(76,2189,'旧路径余段在 33 次换点的当帧地图上均通过离线核查，首个平移步为第 1 或 3 步。后续能否继续获准、实测面积如何变化均未知。',23,MUTED)
    p.rule(76,2243,2082)
    p.label(76,2295,'来源   tare39_01  ·  原生消息、Scout 路径、实体回读  ·  旧路径单图核验引用 indoor391_residual.json  ·  离线数据图',22,MUTED)
    return dict(bounds_m=[xb,yb],box_px=list(b),scale=ppm,check=check)


def render_focus(run,detail):
    p=Sheet(2160,2355)
    header(p,'每 5 步重选前缀，平移要等到第 6 或第 8 步',
           '原版 TARE 每五扫更新路点，Scout 规划并控制。下图对齐组合系统的末段记录，不能将停滞单独归因于 TARE。',
           'Indoor 闭环仿真   /   末段放大',TEAL)
    focus_graph(p,run,detail)
    detail['layout']=focus_paths(p,detail)
    name='indoor391_pivot'
    p.save(name)
    return dict(name=name,sha256=digest(OUT/(name+'.png')),checked_text_boxes=len(p.labels))


def main():
    require(sys.argv[1:] in ([],['--recheck']),'only --recheck is supported')
    if '--recheck' in sys.argv:
        for name in ('indoor391_bridge','indoor391_map'):
            subprocess.run([sys.executable,'-B',str(Path(__file__).with_name(name+'.py'))],check=True)
    meta=src(REF/'indoor391_result.json')
    require(not meta['complete'] and meta['scout_minus_tare_m2_s'] is None and
            'seal.json' in meta['problems']['pair_path_ticks'],'no matched result')
    runs={n:load_run(n) for n in (T,S)}
    focus=bridge(runs[T])
    bind_cdr(runs,focus)
    figs=[render_focus(runs[T],focus)]+[render_run(run) for run in runs.values()]
    require(runs[T]['map_layout']['box_px']==runs[S]['map_layout']['box_px'],'shared map axes')
    report=dict(scope='Indoor 39 s. Separate process diagnostics only. No paired score or endpoint difference.',
                timing='v1 is task zero. Outgoing[v] maps to entity v+1. v391 is terminal receipt only.',
                area='0.04 m world cells from raw HT.me. No prior. Scout independent union ends at v76.',
                paired_result=None,source_sha256=SOURCES,figures=figs,runs=runs,hand_off=focus)
    (OUT/'indoor391_plot.json').write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(figs)


if __name__=='__main__':main()
