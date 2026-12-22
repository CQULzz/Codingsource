"""Offline paired Indoor probe audit. Reads sealed simulation data only."""
import json
import sys
from math import atan2, cos, sin, dist, pi, tau, degrees, hypot, remainder
from itertools import product
from draw import OUT, WS, Page, require, sha, INK, MUTED, TRACK, ACCENT, BG, GOAL
from door_plot import header, js, SIM, PHYSICAL, NAV, point, OLD
from door_run import load, digest, TICK
from door_overlap import geometry

NAMES=('detour02','probe01')
BLUE,TEAL,ORANGE,PURPLE=TRACK,ACCENT,'#B65115','#803C99'
TINT,GRID,NEUTRAL='#E1EDF2','#D6E2E8','#516777'


def read_pair(k,recheck):
    folder=SIM/('indoor_door_'+k)
    cache=OUT/f'door_{k}_run.json'
    if recheck or not cache.exists():
        r=load(folder.name)
        require(r['finished'],'not sealed '+k)
        cache.write_text(json.dumps(r,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    r=js(cache)
    for file,expected in r['input_sha256'].items():
        require(digest(folder/file)==expected,'raw input '+k+'/'+file)
    tr=[json.loads(s) for s in (folder/'trajectory.jsonl').read_text().splitlines()]
    nav=[json.loads(s)['result'] for s in (folder/'receipts.jsonl').read_text().splitlines()]
    require(len(tr)==len(nav)+1==len(r['frames']),'receipt range')
    for i,(t,q) in enumerate(zip(tr,r['frames'],strict=True),1):
        require(t['stamp_ns']==q['stamp_ns']==i*TICK and all(t[z]==q[z] for z in
                ('x','y','yaw','signed_m','turn_rad','cloud_sha256','points')),'recorded series changed')
        if i>1:
            n=nav[i-2]
            require(t['source_status']==n and n['version']==i-1 and q['source_version']==i-1 and
                    t['source_plan_ns']==n['map_ns']==n['plan_ns']==n['stamp_ns']==(i-1)*TICK,'control clock')
    return folder,cache,r,tr,nav


def extrema(rows,half,g):
    """Bound corner y on every segment that could intersect the opening.

    For translation the maximum is at an endpoint. For a pure pivot include
    stationary maxima of u sin(theta)+v cos(theta). If the global upper
    bound lands inside the finite x-interval it is attained, hence tight.
    """
    (left,right),(lower,upper)=g['x_m'],g['y_m']
    radius=hypot(*half)
    best=None
    for a,b in zip(rows,rows[1:]):
        x0,y0,h0=point(a)
        x1,y1,h1=point(b)
        if (min(x0,x1)-radius>right or max(x0,x1)+radius<left or
                max(y0,y1)+radius<lower or min(y0,y1)-radius>upper):continue
        d=b['turn_rad']
        require(abs(remainder(h1-h0-d,tau))<1e-8 and (abs(d)<1e-12 or dist((x0,y0),(x1,y1))<1e-8),'kinematics')
        for u,v in product((half[0],-half[0]),(half[1],-half[1])):
            fs=[0.,1.]
            if d:
                for k in range(-2,3):
                    f=(atan2(u,v)+k*tau-h0)/d
                    if 0<f<1:fs.append(f)
            for f in fs:
                theta=h0+d*f
                x=x0+f*(x1-x0)+u*cos(theta)-v*sin(theta)
                y=y0+f*(y1-y0)+u*sin(theta)+v*cos(theta)
                if best is None or y>best['corner_xy_m'][1]:
                    best=dict(corner_xy_m=[x,y],frame_fraction=a['frame']+f,yaw_rad=theta,
                              depth_m=y-lower,local_corner_m=[u,v])
    x,y=best['corner_xy_m']
    require(left<=x<=right and lower<y<upper,'maximum outside finite section')
    return best


def segment_touches(a,b,g):
    lo,hi=0.,1.
    for z in ('x','y'):
        l,r=g[z+'_m']
        p=a[z]
        d=b[z]-p
        if not d:
            if not l<=p<=r:return False
        else:
            lower,upper=sorted([(l-p)/d,(r-p)/d])
            lo,hi=max(lo,lower),min(hi,upper)
    return hi>=lo


def section(k,run,g,cont,review,finite):
    rows=run['frames']
    out={}
    for src in (cont,review,finite):
        require(src['trajectory_sha256']==run['input_sha256']['trajectory.jsonl'],'geometry trajectory')
    require(run['sweep']['mesh_sha256']==cont['mesh_sha256']==review['mesh_sha256'] and
            g==cont['opening'] and not any(segment_touches(a,b,g) for a,b in zip(rows,rows[1:]))
            and review['segments_touching_closed_aperture']==0,'GT geometry or centre crossing')
    (left,right),(bottom,top)=g['x_m'],g['y_m']
    near=min(hypot(t['x']-max(left,min(right,t['x'])),t['y']-bottom) for t in rows)
    side=[r['x'] for r in rows if bottom<=r['y']<=top]
    require(abs(near-review['min_recorded_centre_to_entry_m'])<1e-9 and min(side)>right,'finite entrance')
    for title,half in [('body',PHYSICAL),('planning',NAV)]:
        shapes=[geometry(t,half,g) for t in rows]
        hits=[q for q in shapes if q['overlap_m2']>1e-10]
        peak=max(hits,key=lambda q:q['penetration_m'])
        start,end=hits[0]['frame'],hits[-1]['frame']
        gt=review['aperture'][title]
        env=cont['envelopes'][title]
        actual=extrema(rows,half,g)
        l,r=env['greatest_depth_interval_m']
        support=rows[start-2:end+1]
        require(start==(711 if title=='body' else 710) and end==(730 if k=='detour02' and title=='body' else 731)
                and [t['frame'] for t in hits]==list(range(start,end+1)) and l-1e-10<=actual['depth_m']<=r+1e-10
                and peak['frame']==725 and not gt['registered_entry'] and not gt['registered_passage']
                and env['confirmed_from_approach_and_back']
                and abs(peak['penetration_m']-finite['events'][title][0]['max_depth']['depth_m'])<1e-10
                and all(q['executed_support_cells']==q['executed_measured_cells']>0 and
                        not any(q['executed_'+z+'_cells'] for z in ('hard','prior','expired_prior','unsupported'))
                        for q in support),'shape and support')
        out[title]=dict(first_frame=start,last_frame=end,clear_frame=end+1,continuous_peak=actual,
                        sampled_peak_m=peak['penetration_m'],sampled_peak_frame=peak['frame'],
                        minimum_lateral_interval_m=env['minimum_lateral_clearance_interval_m'],
                        depth_interval_m=[l,r],sampled_shapes=shapes[708:733],
                        fully_measured_support_through_brackets=[start-1,end+1],
                        registered_entry=gt['registered_entry'],registered_passage=gt['registered_passage'])
    return dict(envelopes=out,centre_to_entry_m=near,centre_segments_touching=0,x_span_at_gap_y_m=[min(side),max(side)])


def gather(refresh=False):
    pairs=[read_pair(k,refresh) for k in NAMES]
    source={}
    def track(p):
        source[str(p.relative_to(WS))]=digest(p)
        return js(p)
    gt=track(SIM/'door_preflight/geometry.json')
    ref=track(pairs[1][0]/'comparison.json')
    if refresh or not (OUT/'probe_actions.json').exists():
        from probe_actions import audit
        (OUT/'probe_actions.json').write_text(json.dumps(audit(),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    actions=track(OUT/'probe_actions.json')
    for rel,h in actions['inputs'].items():
        if not rel.endswith('.zip'):require(digest(WS/rel)==h,rel)
    manifests=[track(a[0]/'sources.json') for a in pairs]
    changes=sorted(k for k in set(manifests[0])|set(manifests[1]) if manifests[0].get(k)!=manifests[1].get(k))
    require(changes==ref['source_changes'] and len(changes)==6 and
            len({tuple(s for s in r['command'] if not s.startswith(('record:=','prefix_profile:=')))
                 for _,_,r,_,_ in pairs})==1,'source or launch variants')
    def difference(stream,key,fn=lambda a,b:a!=b):
        return next((i for i,(a,b) in enumerate(zip(pairs[0][stream],pairs[1][stream]),1)
                     if fn(a[key],b[key])),None)
    first={'entity.'+k:difference(3,k) for k in ['odom_xyyaw','turn_rad','cloud_sha256','signed_m','points']}
    first.update({'command.'+k:difference(4,k) for k in
                  ['word','prefix_source','intermediate_target','status','ingress','measured_pose','measured_cells','ok']})
    a,b=[z[2]['frames'] for z in pairs]
    joint=list(zip(a,b))
    for topic in ('odom','ht'):
        first['/scout/'+topic+'.cdr']=next(i for i,(u,v) in enumerate(joint,1) if u[topic+'_sha256']!=v[topic+'_sha256'])
    require(first==ref['first_differences'] and len(joint)==943 and len(pairs[0][4])==942 and
            first['command.word']==719 and first['/scout/odom.cdr']==723 and first['/scout/ht.cdr']==724,
            'first divergence')
    first.update(action_symbol=next(i for i,(u,v) in enumerate(zip(pairs[0][4],pairs[1][4]),1)
                                    if u['word'][:1]!=v['word'][:1]),
                 pose_above_1e_8=next(i for i,(u,v) in enumerate(joint,1) if dist(point(u)[:2],point(v)[:2])>1e-8
                                      or abs(remainder(u['yaw']-v['yaw'],tau))>1e-8),
                 xy_above_1e_8_m=next(i for i,(u,v) in enumerate(joint,1) if dist(point(u)[:2],point(v)[:2])>1e-8))
    require(first['action_symbol']==723 and first['pose_above_1e_8']==first['xy_above_1e_8_m']==724,'meaningful movement')
    runs={}
    for k,(folder,cache,r,tr,nav) in zip(NAMES,pairs,strict=True):
        source[str(cache.relative_to(WS))]=digest(cache)
        c=r['checks']
        require(gt['mesh_sha256']==r['sweep']['mesh_sha256'] and c['terminal_stationary'] and
                not c['arrived'] and not c['body_passed'] and c['moving_steps']==c['matched_moving_steps']
                and c['controller_raw_prefix_frames']==len(nav) and r['result']['goal_xyyaw']==gt['terminal_xyyaw'],
                'closed movement')
        shape=section(k,r,gt['opening'],*[track(folder/(q+'.json')) for q in
                         ('continuous_overlap','gate_review','finite_overlap')])
        bad=[n['version'] for n in nav if not n['ok']]
        require(bad==list(range(len(tr)-8,len(tr))) and all(n['status']=='no_verified_prefix'
                and len(n['prefix_trials'])==9 and all(t[1]=='hybrid_budget' for t in n['prefix_trials'])
                for n in nav[-8:]),'rejection')
        items=[]
        for i in range(719,729):
            row=nav[i-1]
            nxt=tr[i]
            item=dict(version=i,pose=tr[i-1]['odom_xyyaw'],result_version=i+1,result_pose=nxt['odom_xyyaw'],
                      signed_m=nxt['signed_m'],turn_rad=nxt['turn_rad'],result_cloud_sha256=nxt['cloud_sha256'])
            item.update({z:row[z] for z in ('word','ingress','prefix_source','intermediate_target','status','path_m')})
            items.append(item)
            if k=='probe01':
                j=actions['rows'][i-719]
                require(all(j[z]==item[z] for z in ('word','ingress','pose','result_pose','signed_m','turn_rad')),
                        'probe action alignment')
        via=next(q['frame'] for q in r['frames'][718:] if dist(point(q),[3.84,14.4,0.])<1e-7)
        require(via==(825 if k=='detour02' else 829),'detour target')
        runs[k]=dict(provenance=r['input_sha256'],checks=c,geometry=shape,window=items,rejected=bad,
                     detour_target_reached=via,last_measured_m2=nav[-1]['measured_m2'],
                     recorded_xy_from_719=[point(q)[:2] for q in r['frames'][718:]])
    delta=b[722]['turn_rad']-a[722]['turn_rad']
    require(abs(delta)<2e-14 and dist(point(a[723])[:2],point(b[723])[:2])>.05999 and
            abs(actions['prediction']['length_xy_m']-.6494427191)<1e-8 and
            actions['withdrawal']['probe_abs_translation_m']==0 and
            dist(actions['prediction']['path'][2],point(b[724]))<1e-7,'early movement')
    return dict(source_sha256=source,goal=gt['terminal_xyyaw'],opening=gt['opening'],runs=runs,
                probe_actions=actions,common_entity_frames=len(joint),common_commands=len(joint)-1,
                first_difference=first,delta_turn_rad_at_723=delta,source_changes=changes,
                comparison_tolerances=dict(xy_m=1e-8,yaw_rad=1e-8),
                scope='相同场景目标，源码清单六项有差异。第 k 帧决策对应 k+1 实体回读。最大深度按相邻位姿直移或原地转向求角点极值。'
                      '侧余量区间引用连续复核。GT 仅用于事后量距。旧方案撤销原因来自同档复核，原始回执未明示。')


def dash(p,a,b,c,w=3,stride=15):
    length=dist(a,b)
    if length<.1:return
    for k in range(0,int(length)+1,stride):
        vals=[[(v-u)*min(d/length,1)+u for u,v in zip(a,b)] for d in (k,k+.57*stride)]
        p.d.line(tuple(vals[0]+vals[1]),fill=c,width=w)


def scene(p,m):
    p.label(73,237,'01   从入口撤回后，两轮都向右绕行',32,INK,'Bold')
    p.label(75,293,'第 719 帧至停车的车心实迹   ·   平面坐标 / m',24,MUTED)
    def xy(x,y):return 148+(x-.25)*225,357+(16.68-y)*225
    for i in range(1,9):
        x=i/2
        p.d.line(xy(x,16.68)+xy(x,13.16),fill=GRID,width=1)
        p.label(*xy(x,13.035),f'{x:g}',21,MUTED,anchor='mm')
    for i in range(27,34):
        y=i/2
        p.d.line(xy(.25,y)+xy(4.4,y),fill=GRID,width=1)
        p.label(*xy(.185,y),f'{y:g}',21,MUTED,anchor='rm')
    p.d.rectangle(xy(.25,16.68)+xy(4.4,13.16),outline='#A4B7C0',width=2)
    p.label(103,353,'+y',21,MUTED,'Bold','mm')
    p.label(*xy(4.36,13.035),'+x',21,MUTED,'Bold','mm')
    (l,r),(low,hi)=m['opening']['x_m'],m['opening']['y_m']
    p.d.rectangle(xy(l,hi)+xy(r,low),fill=TINT)
    for u in (l,r):p.d.line(xy(u,low)+xy(u,hi),fill=INK,width=4)
    for y in (low,hi):dash(p,xy(l,y),xy(r,y),INK)
    p.label(*xy(1.178,15.49),'狭口',26,INK,'Bold','mm')
    p.label(*xy(1.178,15.31),'宽 1.061 m',22,MUTED,'Regular','mm')
    p.label(*xy(.59,low),'入口',20,INK,'Regular','rm')
    p.label(*xy(.59,hi),'出口',20,INK,'Regular','rm')
    gx,gy,_=m['goal']
    p.dot(xy(gx,gy),10,GOAL)
    p.arrow(xy(gx,gy),xy(gx,gy+.24),GOAL,5,17)
    p.label(*xy(1.33,16.43),'最终目标  (1.16, 16.36)',25,GOAL,'Bold')
    p.label(*xy(1.33,16.22),'车头朝 +y，未到达',22,MUTED)
    for k,col,width in [('detour02',BLUE,13),('probe01',TEAL,6)]:
        trail=m['runs'][k]['recorded_xy_from_719']
        p.d.line([xy(*pt) for pt in trail],fill=col,width=width,joint='curve')
    pred=m['probe_actions']['prediction']
    for start,end in [(pred['start'],pred['path'][2]),(pred['path'][2],pred['end'])]:
        dash(p,xy(*start[:2]),xy(*end[:2]),PURPLE,4)
    at=xy(*pred['end'][:2])
    p.dot(at,10,BG,PURPLE,4)
    p.d.line(at+xy(1.93,15.04),fill=PURPLE,width=2)
    p.label(*xy(1.98,15.05),'预测点',22,PURPLE,'Bold')
    p.label(*xy(1.98,14.88),'未抵达',21,PURPLE)
    p.dot(xy(1.32,14.40),10,INK)
    p.label(*xy(1.47,14.49),'第 719 帧',23,INK,'Bold')
    p.label(*xy(1.47,14.31),'(1.32, 14.40)',21,MUTED)
    p.dot(xy(3.84,14.4),10,TEAL)
    p.label(*xy(3.93,14.2),'绕行点',22,INK,'Bold','mm')
    p.label(*xy(3.95,14.01),'825 / 829 帧',20,MUTED,'Regular','mm')
    p.dot(xy(3.84,15.36),12,ORANGE)
    p.d.line(xy(3.84,15.36)+xy(3.84,15.99),fill=ORANGE,width=2)
    p.label(*xy(4.27,16.08),'同一停车点  (3.84, 15.36)',23,ORANGE,'Bold','rm')
    p.label(*xy(1.15,13.65),'撤回',22,TEAL,'Bold','mm')
    p.d.line(xy(1.17,13.78)+xy(1.46,14.12),fill=TEAL,width=2)
    p.arrow(xy(1.42,14.20),xy(1.51,14.02),TEAL,4,16)
    p.label(*xy(2.42,13.65),'轨迹重合段',22,INK,'Regular','mm')
    p.rule(135,1231,191,BLUE,10)
    p.label(205,1230,'绕行 02',23,BLUE,'Bold')
    p.rule(390,1231,446,TEAL,6)
    p.label(462,1230,'探测 01',23,TEAL,'Bold')
    dash(p,(650,1231),(720,1231),PURPLE,5)
    p.label(733,1230,'第 719 帧探测预测',23,PURPLE,'Bold')


def details(p,m):
    p.label(1167,237,'02   第 725 帧，车角伸入，车心在入口外',32,INK,'Bold')
    p.label(1168,293,'等比例截面   ·   箭头指车头，橙色为车身伸入部分，虚线为入口。',24,MUTED)
    g=m['opening']
    l,r=g['x_m']
    bottom=g['y_m'][0]
    for i,(k,col) in enumerate(zip(NAMES,(BLUE,TEAL))):
        x0=1165+i*595
        def xy(x,y):return x0+(x-.45)*347,434+(15.24-y)*347
        p.label(x0+266,374,['绕行 02','探测 01'][i],28,col,'Bold','mm')
        p.d.rectangle(xy(l,15.24)+xy(r,bottom),fill=TINT)
        for x in (l,r):p.d.line(xy(x,15.24)+xy(x,bottom),fill=INK,width=4)
        dash(p,xy(l,bottom),xy(r,bottom),INK,3,17)
        q=m['runs'][k]['geometry']
        a=q['envelopes']['body']
        u=a['sampled_shapes'][725-709]
        pts=[xy(*z) for z in u['corners']]
        p.d.polygon([xy(*z) for z in u['inside_polygon']],fill='#EDA354')
        p.d.line(pts+pts[:1],fill=col,width=5)
        x,y,h=u['pose']
        if i:
            end=m['probe_actions']['prediction']['end']
            dash(p,xy(x,y),xy(*end[:2]),PURPLE,4)
            p.dot(xy(*end[:2]),9,BG,PURPLE,3)
            p.label(*xy(1.20,15.095),'预测车心',20,PURPLE,'Bold','rm')
        p.dot(xy(x,y),10,col)
        p.arrow(xy(x,y),xy(x+.34*cos(h),y+.34*sin(h)),col,5,17)
        p.label(*xy(.82,15.18),'狭口内',20,MUTED,'Regular','mm')
        xline=.74
        for v in (y,bottom):p.d.line(xy(xline-.04,v)+xy(xline+.04,v),fill=INK,width=2)
        p.d.line(xy(xline,bottom)+xy(xline,y),fill=INK,width=2)
        dash(p,xy(xline,y),xy(x,y),NEUTRAL,2,11)
        p.label(*xy(xline-.045,(y+bottom)/2),f"{100*q['centre_to_entry_m']:.2f}",21,INK,'Medium','rm')
        p.label(*xy(xline-.045,(y+bottom)/2-.08),'cm',18,MUTED,'Regular','rm')
        p.label(x0+271,955,f'车心 ({x:.2f}, {y:.2f}) m   ·   {degrees(h):.2f}°'.replace('-','−'),23,col,'Bold','mm')
        p.label(x0+271,1004,f"本帧伸入 {100*u['penetration_m']:.2f} cm",24,ORANGE,'Bold','mm')
        p.label(x0+271,1049,f"连续最深 {100*a['continuous_peak']['depth_m']:.2f} cm",24,INK,'Bold','mm')
    p.rule(1170,1096,2310)
    p.label(1168,1141,'实际车身 0.93 × 0.70 m。绕行轮在第 724–725 帧间转向时最深。',24,INK)
    p.label(1168,1188,'探测轮最深多 7.04 cm，车心仍距入口 31.74 cm，随后向前撤回。',24,INK)
    p.label(1168,1234,'狭口边界仅用于事后测量。局部伸入不等于碰撞或整车通过。',23,MUTED)


def evolution(p,m):
    p.label(75,1353,'03   车身伸入深度随实体回读变化',30,INK,'Bold')
    p.label(77,1405,'纵轴为沿 +y 超出入口的距离 / cm     ·     横轴为仿真帧，每帧 0.1 s',22,MUTED)
    def xy(f,cm):return 144+(f-709)*39,1785-cm*10.4
    for f in (709,711,715,719,721,725,728,731,733):
        x,y=xy(f,0)
        p.d.line(xy(f,29)+xy(f,0),fill=GRID,width=2)
        p.label(x,y+30,str(f),20,MUTED,anchor='mm')
    for z in (0,5,10,15,20,25):
        p.d.line(xy(709,z)+xy(733,z),fill=GRID if z else MUTED,width=2)
        p.label(*xy(708.52,z),str(z),21,MUTED,anchor='rm')
    for k,col,radius in [('detour02',BLUE,7),('probe01',TEAL,4)]:
        q=m['runs'][k]['geometry']['envelopes']['body']
        pts=[xy(z['frame'],100*z['penetration_m']) for z in q['sampled_shapes']]
        p.d.line(pts,fill=col,width=radius,joint='curve')
        for x,y in pts:p.dot((x,y),radius,col,col,1)
    for s,v,c in [('25.50',25.50,TEAL),('18.36',18.36,BLUE)]:
        p.label(*xy(725.55 if c==TEAL else 728.45,v+.65),s+' cm',22,c,'Bold')
    p.label(*xy(710,24.8),'第 719 帧改选探测',22,PURPLE,'Bold')
    p.label(*xy(710,20.8),'第 721 帧切回绕行',22,INK,'Bold')
    p.label(80,1874,'车身有正面积重叠的采样帧',23,INK,'Bold')
    p.label(80,1921,'绕行 02    第 711–730 帧，第 731 帧已撤清。',23,BLUE,'Bold')
    p.label(80,1967,'探测 01    第 711–731 帧，第 732 帧已撤清。',23,TEAL,'Bold')
    p.label(80,2022,'两轮第 709–732 帧的执行扫体均由实测支撑，未用先验。',22,MUTED)
    p.label(80,2064,'折线连接 100 ms 采样值，连续极值另按直移或原地转向计算。',22,MUTED)


def commands(p,m):
    p.label(1168,1353,'04   第 k 帧决策对应下一帧的实际运动',30,INK,'Bold')
    p.label(1168,1406,'每行按回读计算。转角单位 rad，平移单位 cm，正向前进，负向倒车。',22,MUTED)
    xs=[1235,1418,1618,1830,2045,2235]
    for x,title in zip(xs,['决策 → 回读','绕行 02','探测 01','探测轮计划','探测 y / m','探测航向 / °']):
        p.label(x,1464,title,21,MUTED,'Medium','mm')
    def actual(t):
        d,w=t['signed_m'],t['turn_rad']
        return (f'转 {w:+.4f}' if w else f'移 {100*d:+.3f}').replace('-','−')
    for j,(u,v) in enumerate(zip(*[m['runs'][k]['window'] for k in NAMES])):
        y=1512+j*42
        if j in (0,1,4,5):p.d.rectangle((1163,y-20,2313,y+20),fill='#F0E9F2' if j<2 else '#E0F1EC')
        values=[f"{v['version']} → {v['result_version']}",actual(u),actual(v),'探测' if j<2 else '绕行',
                f"{v['result_pose'][1]:.5f}",f"{degrees(v['result_pose'][2]):.2f}".replace('-','−')]
        for i,(x,t) in enumerate(zip(xs,values)):
            c=BLUE if i==1 else TEAL if i==2 else PURPLE if i==3 and j<2 else INK
            p.label(x,y,t,21,c,'Medium' if i in (1,2,3) else 'Regular','mm')
    p.rule(1167,1921,2311)
    p.label(1168,1961,'第 723 帧仅有约 1.51e−14 rad 转角尾差，里程计与点云散列已不同。',22,MUTED)
    p.label(1168,2010,'第 724 帧车心相差 6 cm，HT 首次不同。第 727 帧探测轮回到原 XY，',22,INK)
    p.label(1168,2053,'航向仍差 26.57°。第 725、726 帧计划首个转角小于 1e−6 rad，实际前进。',22,INK)


def render(m):
    p=Page(2400,2570)
    header(p,'狭口探测  |  预测倒行 0.64944 m，改选前仅转向',
           '两轮都未穿过狭口。探测轮换成绕行方案后倒退 8.94 cm，再向前撤回。两轮均停在 (3.84, 15.36) m，距目标 2.860 m。','Indoor   /   运动学闭环')
    scene(p,m)
    details(p,m)
    p.rule(76,1292,2318)
    evolution(p,m)
    commands(p,m)
    p.rule(75,2115,2315)
    p.label(75,2166,'为何改选',28,INK,'Bold')
    p.label(375,2166,'第 719 帧计划倒行至 (1.28, 15.04) m，预计距终点缩短 0.64108 m。原方案实际只转 0.24 rad，未执行预测返程。',24,INK)
    p.label(375,2211,'第 721 帧同档复核发现原第 7 个动作读到 s6 = 0.499612，低于 0.50。此格为 (32, 354)，与预测点后缺分格 (32, 365) 不同。',23,INK)
    p.label(375,2256,'原始回执未写明改选原因。此后倒退与原预测的第一段平移重合，动作许可来自已改选的绕行方案。',23,MUTED)
    p.rule(75,2303,2315)
    p.label(75,2351,'为何停车',28,INK,'Bold')
    p.label(375,2351,'探测轮第 939 帧，旧余段 100 项方向检查中有 60 项缺分。第 939–946 帧每帧 9 项新尝试均耗尽搜索预算。',24,INK)
    p.label(375,2397,'绕行轮第 935–942 帧同样连续 8 次未找到核准路径。两轮末帧仅有静止回读。搜索结果不能证明物理上无路。',23,INK)
    p.rule(75,2443,2315)
    p.label(76,2488,'来源   indoor_door_detour02 与 indoor_door_probe01   ·   共同比对 942 条回执，前 722 对 HT 和里程计原始数据散列相同。源码清单有 6 项差异。',22,MUTED)
    p.label(76,2533,'两轮分别有 943 / 947 帧实体记录，934 / 938 次运动均匹配前帧许可。绕行轮第 372 帧缺旁路点云摘要。图为离线数据核验，未验证接触动力学。',22,MUTED)
    p.save('door_probe')


if __name__=='__main__':
    m=gather('--recheck' in sys.argv)
    render(m)
    m['png_sha256']=sha(OUT/'door_probe.png')
    (OUT/'door_probe.json').write_text(json.dumps(m,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
