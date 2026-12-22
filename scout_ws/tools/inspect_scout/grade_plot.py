"""Historical Garage bidirectional 10 m trace. Separate the trial from offline checks."""
import json
from math import dist, degrees, pi, isclose
from draw import WS, OUT, Page, INK, MUTED, BG, ACCENT, TRACK, GOAL, sha, require

ROOT=WS/'evidence/garage'
DIRECTIONS=('down','up')
C=[TRACK,ACCENT]
WARN,PURPLE,GRID,PALE,MARK='#BC5013','#754490','#D3E0E4','#D9EBEF','#F1C463'


def original(k,official,hashes):
    folder=ROOT/f'grade10_{k}_01'
    sign=1 if k=='down' else -1
    origin=39 if sign==1 else 49
    def bind(path):
        hashes[str(path.relative_to(WS))]=sha(path)
        return path
    for name,old in official['hashes'].items():
        require(sha(bind(folder/name))==old,'bound source '+name)
    def read(p):return json.loads(bind(p).read_text())
    assessment=read(folder/'result.json')
    timing=read(folder/'timing.json')
    lane=read(folder/'lane.json')['runs'][0]
    strip=read(folder/'refusal.json')
    reference=read(WS/f'evidence/navigation/grade_{k}145.json')
    tr=list(map(json.loads,(folder/'trajectory.jsonl').open()))
    logs=list(map(json.loads,(folder/'navigation.jsonl').open()))
    nav={r['result']['stamp_ns']:r['result'] for r in logs if r['topic']=='navigation_status'}
    ht={r['stamp_ns']:r for r in logs if r['topic']=='ht'}
    require(assessment['audit_complete'] and not assessment['mission_passed'] and not assessment['arrived']
            and len(nav)==len(tr)==len(ht)==assessment['matched_sensor_map_path_status_frames']==320 and
            assessment['first_rejection']['version']==145 and assessment['states']['edge_budget']==176
            and assessment['actions']['moves']==144 and assessment['sweep_ok'] and assessment['beams_ok']
            and not assessment['executed_conflict_or_unsupported_ns'] and timing['profile']['terrain_profile']=='local_plane'
            and assessment['target']==[0.,sign*10,sign*pi/2] and official['name']==folder.name,'motion result')
    frames=[]
    for i,t in enumerate(tr,1):
        s=t['stamp_ns']
        a=nav[s]
        progress=sign*t['map_y']
        require(s==i*10**8==a['plan_ns']==a['map_ns'] and a['version']==i and
                abs(progress-min(i-1,144)*.04)<1e-8 and abs(t['y']-origin-t['map_y'])<1e-8
                and abs(t['x']-40)<1e-8 and abs(t['yaw']-sign*pi/2)<1e-8 and
                abs(a['remaining_goal_m']-(10-progress))<1.e-6,'direction/time registration')
        if i>1:
            prev=nav[s-10**8]
            require(t['source_version']==i-1 and t['nav_ack_ns']==s-10**8 and not t['turn_rad'] and
                    (abs(t['signed_m']-dist(t['odom_xyz'],tr[i-2]['odom_xyz']))<1e-7 if i<=145 else not t['signed_m']) and
                    prev['ok']==(i<=145),'action response')
        require(a['ok']==(i<145) and (i<145 or (a['status']=='edge_budget' and a['why'] is None and
                not a['word'] and not a['path_poses'])) and not a['at_final_goal'],'rejection range')
        q=dict(frame=i,ns=s,world_y=t['y'],map_y=t['map_y'],z=t['z'],progress_m=progress,
               pitch_rad=t['pitch'],state=t['state'],signed_m=t['signed_m'],source_version=t['source_version'],
               ht_sha256=ht[s]['ht_sha256'])
        q.update({z:a[z] for z in ('status','why','ok','planned_end','remaining_goal_m','measured_m2',
                 'executed_measured_cells','executed_prior_cells','executed_unsupported_cells','executed_hard_cells')})
        frames.append(q)
    body=strip['straight_centreline']
    gates=sorted(body['missing'],key=lambda v:abs(v['local_j']))
    require(body['direct']==body['required_body_cells']==2489 and not body['veto'] and not body['hard']
            and body['required_gates']==107 and body['scored']==100 and
            [sign*r['local_j'] for r in gates]==list(range(256,263)) and
            all(r['me'] and r['ph'] and not (r['ob'] or r['v'] or r['hard']) for r in gates) and
            strip['ht_cdr_sha256']==frames[144]['ht_sha256'] and not strip['retained_complete_ht'] and
            reference['source']==folder.name and reference['lane_sha256']==official['hashes']['lane.bin'] and
            reference['through_version']==145 and official['first_rejection']['later_observations_including_first']=={'all_unavailable':176}
            and body['travel_channel']==('s2' if k=='down' else 's6'),'score window')
    checks=reference['checks']
    require([x['steps'] for x in checks]==[24,40,99,100,106] and
            [x['feasible'] for x in checks]==[True,True,True,False,False] and
            not any(x['low'] or x['veto'] or x['unsupported'] for x in checks) and
            len(checks[-1]['missing'])==7 and
            abs(body['min_current_valid_score']-.5-checks[-1]['margin'])<1e-9,'independent centreline audit')
    latest=max(z['frame'] for z in frames if z['executed_prior_cells'])
    require(latest==33 and assessment['whole_prism_first_outside_ns']==(89 if sign>0 else 91)*10**8 and
            all(r['executed_measured_cells']==475 for r in frames[145:]) and
            frames[144]['executed_measured_cells']==494,'reported prior/support')
    return dict(name=folder.name,frames=frames,last_prior_frame=latest,body=body,straight_checks=checks,summary=assessment,
                segments=lane['steps'],seen=lane['observed_segments'],first_rejection=official['first_rejection'])


def audit():
    f=ROOT/'pair10_report.json'
    hashes={str(f.relative_to(WS)):sha(f)}
    review=json.loads(f.read_text())
    require(review['same_recorded_code_and_assets'] and not review['both_completed'],'historical run provenance')
    arms={k:original(k,next(r for r in review['runs'] if r['direction']==k),hashes) for k in DIRECTIONS}
    A,B=[arms[k] for k in DIRECTIONS]
    matched={}
    for k,r in arms.items():
        actual={}
        for t,z in zip(r['frames'],r['frames'][1:]):
            if z['signed_m']<=0:continue
            j=round((min(t['world_y'],z['world_y'])-39)/.04)
            require(abs(abs(z['world_y']-t['world_y'])-.04)<1e-8 and j not in actual,'centre edge')
            actual[j]=(t,z)
        require(len(actual)==144,'actual forward count')
        matched[k]=actual
    common=sorted(matched['down'].keys() & matched['up'].keys())
    require(common==review['common_verified_edges']==list(range(106,144)) and
            abs(len(common)*.04-review['common_length_xy_m'])<1e-9,'common measured overlap')
    secs=[]
    for i,row in zip(common,review['gate_minima'],strict=True):
        record=dict(j=i,world_y_m=[39+i*.04,39+(i+1)*.04])
        for k in DIRECTIONS:
            t,z=matched[k][i]
            q=next(q for q in arms[k]['segments'] if q['j']==i)
            mode=arms[k]['body']['travel_channel']
            require(q['authorized_ns']==t['ns']==row[k+'_ns'] and q['observed_ns']==z['ns'] and
                    q['travel_channel']==mode and q['body_direct']==z['executed_measured_cells']==494 and
                    not z['executed_prior_cells'] and q['actual_supported'] and q['both_fronts_current'] and
                    q['both_fronts_above_threshold'] and all(
                        min(a['score'] for a in q['gates'][s])==row[k+'_map_'+s] for s in ('s2','s6')),
                    'shared step evidence')
            record[k]=dict(authorized_ns=t['ns'],observed_ns=z['ns'],channel=mode,
                           lowest_travel_score=row[k+'_map_'+mode],gates=q['gates'])
        secs.append(record)
    seen=sorted(set(A['seen']['four_allowed']) & set(B['seen']['four_allowed']))
    require(seen==list(range(93,157)) and review['observed_both']['four_allowed']==64,'observed window')
    return dict(inputs=hashes,runs=arms,common_edges=secs,observed_edge_indices=seen,
                common_length_m=len(common)*.04,common_world_y_m=[secs[0]['world_y_m'][0],secs[-1]['world_y_m'][1]],
                scope='Historical 10 m trials only. Elevation and trajectory are measured entity readbacks. '
                      'The 145th HT is available as a strip and digest only. Checks beyond 5.76 m are offline '
                      'straight-line eligibility tests, with no new measurements, graph search, orders or execution.')


def dashed(p,a,b,col,step=15):
    length=dist(a,b)
    def at(z):return tuple(u+(v-u)*min(z/length,1.) for u,v in zip(a,b))
    for k in range(0,int(length),step):p.d.line(at(k)+at(k+step*.55),fill=col,width=3)


def section(p,m):
    p.label(77,224,'01   同一段坡面，两轮从相反端出发',32,INK,'Bold')
    p.label(77,281,'原生坐标 x = 40 m。下坡沿 +y 行驶，上坡沿 −y 行驶。横轴为原生 y，纵轴为车体基准点 z，高度方向放大。',24,MUTED)
    left,right,top,bottom=171,2251,368,850
    def xy(y,z):return left+(y-39)*(right-left)/10,bottom-(z-2.3)*(bottom-top)
    lo,hi=m['common_world_y_m']
    p.d.rectangle(xy(lo,3.30)+xy(hi,2.30),fill=PALE)
    for i in range(39,50):
        x,y=xy(i,2.30)
        p.d.line(xy(i,3.30)+(x,y),fill=GRID,width=2)
        p.label(x,bottom+35,i,23,MUTED,anchor='mm')
    for z in (2.4,2.6,2.8,3.,3.2):
        p.rule(left,xy(39,z)[1],right,GRID)
        p.label(*xy(38.90,z),f'{z:.1f}',23,MUTED,anchor='rm')
    p.label(126,345,'z / m',23,MUTED,'Medium','mm')
    p.label(2249,932,'原生 y / m',23,MUTED,'Medium','rm')
    for k,col,w in [('down',C[0],13),('up',C[1],6)]:
        pts=[xy(a['world_y'],a['z']) for a in m['runs'][k]['frames'][:145]]
        p.d.line(pts,fill=col,width=w,joint='curve')
        p.dot(pts[0],11,col)
        p.arrow(pts[54],pts[63],col,7,23)
        p.dot(pts[-1],13,col)
    p.label(*xy(39.05,3.265),'下坡起点   z = 3.1692 m',23,C[0],'Bold')
    p.label(*xy(48.96,2.53),'上坡起点   z = 2.3836 m',23,C[1],'Bold','rm')
    p.label(*xy(40.05,2.84),'向 +y 下坡  ·  车头 +90°',25,C[0],'Bold')
    p.label(*xy(40.05,2.74),'俯仰 +4.492°，下降 0.453 m',22,MUTED)
    p.label(*xy(46.1,3.01),'向 −y 上坡  ·  车头 −90°',25,C[1],'Bold')
    p.label(*xy(46.1,2.91),'俯仰 −4.492°，上升 0.453 m',22,MUTED)
    for k,u,z,dy,c,txt,align in [('down',hi,m['runs']['down']['frames'][-1]['z'],.23,C[0],'下坡停在 y = 44.76 m','lm'),
                                  ('up',lo,m['runs']['up']['frames'][-1]['z'],-.24,C[1],'上坡停在 y = 43.24 m','rm')]:
        p.d.line(xy(u,z)+xy(u,z+dy),fill=c,width=2)
        p.label(*xy(u+(.07 if align=='lm' else -.07),z+dy),txt,23,c,'Bold',align)
    p.label(*xy(44,3.218),'共同实驶 1.52 m',24,INK,'Bold','mm')
    p.label(*xy(44,3.132),'38 段 × 4 cm',22,INK,'Regular','mm')
    p.label(*xy(44,2.405),'43.24 至 44.76 m',21,INK,'Regular','mm')
    p.label(83,947,'中间核验区有 64 段在两轮都曾观测并通过方向检查，其中 38 段有双向实驶证据。两轮均未到达对侧起点。',23,MUTED)


def timeline(p,m):
    p.label(77,1056,'02   两向同步停在各自行程的 5.76 m 处',31,INK,'Bold')
    p.label(77,1115,'车心水平进度 / m   ·   两条实驶曲线在图示精度下重合',23,MUTED)
    def xy(i,d):return 149+997*(i-1)/319,1559-d*36
    p.d.rectangle(xy(145,10)+xy(320,0),fill='#F9EFE6')
    for value in (0,2,4,6,8,10):
        a,b=xy(1,value)
        p.rule(a,b,1146,GRAY if value else MUTED,2)
        p.label(a-17,b,str(value),21,MUTED,anchor='rm')
    for i in (1,50,100,145,200,250,320):
        x,y=xy(i,0)
        p.d.line((x,y)+xy(i,10),fill=GRID,width=1)
        p.label(x,y+33,f'{i/10:g}',21,MUTED,anchor='mm')
    for i,z,col in [(10,10,GOAL),(1,3,NEUTRAL)]:
        dashed(p,xy(1,z),xy(320,z),col)
    p.label(*xy(5,10.5),'对侧目标 10.00 m',22,GOAL,'Bold')
    p.label(*xy(297,10.5),'时间上限 32.0 s',21,MUTED,'Medium','rm')
    p.label(*xy(5,3.55),'先验半径 3 m',21,NEUTRAL,'Medium')
    pts=[xy(q['frame'],q['progress_m']) for q in m['runs']['down']['frames']]
    p.d.line(pts,fill=INK,width=6,joint='curve')
    p.dot(pts[144],10,WARN)
    p.d.line(xy(145,5.76)+xy(145,8.1),fill=WARN,width=3)
    p.label(*xy(147,8.68),'14.5 s   首次拒绝',24,WARN,'Bold')
    p.label(*xy(147,7.60),'14.6 s   首次静止回读',22,INK)
    p.label(*xy(245,6.29),'5.76 m',23,WARN,'Bold','mm')
    p.label(*xy(228,4.38),'175 个反馈间隔未再移动',23,INK,'Bold','mm')
    p.label(*xy(228,1.65),'距目标仍有 4.24 m',23,WARN,'Bold','mm')
    p.label(642,1646,'仿真时间 / s',23,MUTED,'Regular','mm')
    p.label(76,1708,'每轮 320 帧，144 次前进，三维路程约 5.778 m。第 145–320 帧',23,INK)
    p.label(76,1755,'均报告 edge_budget，路径为空。第 145 帧仍执行上帧获准的最后一步。',22,INK)
    p.label(76,1806,'横向加 2 cm 余量的车体包络，下坡 8.9 s、上坡 9.1 s 首次完全出圈。',22,MUTED)


def diagnostics(p,m):
    x=1240
    p.label(x,1056,'03   直线余段有支撑，车头前缘有 7 格缺分',31,INK,'Bold')
    p.label(x,1115,'第 145 帧   ·   横轴为前缘读点距各自起点的水平距离 / m',23,MUTED)
    p.key(x,1185,ACCENT,'有效且达到 0.50',22)
    p.key(x+313,1185,MARK,'缺分',22)
    p.label(2314,1185,'每格 4 cm，共 107 个读点',21,MUTED,'Regular','rm')
    left=1354
    step=8.8
    for j,(key,label) in enumerate(zip(DIRECTIONS,('下坡 s2','上坡 s6'))):
        q=m['runs'][key]['lane_gate']
        y=1271+85*j
        p.label(x,y,label,23,C[j],'Bold')
        for i,(valid,score) in enumerate(zip(q['valid'],q[q['channel']])):
            xx=left+i*step
            require((valid and score>=.5) or (not valid and score is None),'gate category')
            p.d.rectangle((xx,y-20,xx+step-1.4,y+20),fill=ACCENT if valid else MARK)
    for f in (156,175,200,225,250,262):
        xx=left+(f-156+.5)*step
        p.d.line((xx,1383,xx,1393),fill=MUTED,width=2)
        p.label(xx,1417,f'{.04*f:.2f}',21,MUTED,anchor='mm')
    for f,color in [(250,GOAL),(256,WARN)]:
        xx=left+(f-156)*step
        if f==250:xx+=step*.5
        p.d.line((xx,1235,xx,1379),fill=color,width=3)
    p.label(1240,1486,'沿车头方向，前缘在车心前方 0.48 m。目标车心位于 10.00 m，',23,INK)
    p.label(1240,1535,'最后 7 个读点位于 10.24–10.48 m。两向这 7 格均有直测，',23,INK)
    p.label(1240,1584,'方向评分无效，未标成低分。其余 100 个读点均通过平移门槛。',23,INK)
    p.label(1240,1653,'最低有效评分',23,MUTED,'Medium')
    p.label(1493,1653,'下坡 0.989752',23,C[0],'Bold')
    p.label(1828,1653,'上坡 0.992413',23,C[1],'Bold')
    p.label(1240,1710,'直行扫体的 2,489 格均有直测支撑，本帧否决和硬障均为 0 格。',23,INK)
    p.label(1240,1760,'下坡与上坡使用不同车头方向，评分基于各自的观测历史。',22,MUTED)
    p.label(1240,1808,'色条取自归档中心条带。该帧没有保留完整 HT。',22,MUTED)


def review():
    from grade_lane import audit as lane_audit
    from grade_run import load as grade_load
    m=audit()
    lane=lane_audit()
    require(lane['common']['world_y_m']==m['common_world_y_m'] and
            lane['common']['count']==len(m['common_edges']) and lane['common']['observed_count']==64,
            'shared evidence')
    for i,k in enumerate(DIRECTIONS):
        r=m['runs'][k]
        orig=grade_load(r['name'])
        for row,q in zip(r['frames'],orig['frames'],strict=True):
            require(all(row[z]==q[z] for z in ('frame','map_y','z','ht_sha256','signed_m','status','measured_m2')),
                    'frame report consistency')
        check=lane['runs'][k]
        gate=check['gates']
        require(gate['valid']==[True]*100+[False]*7 and gate['scored']==100 and
                gate['minimum']==r['body']['min_current_valid_score'] and
                check['longest']['one_way_xy_m']==3.96 and not check['longest']['executed'] and
                check['actual']['rejected_frames']==176 and abs(abs(degrees(r['frames'][0]['pitch_rad']))-4.492009)<1e-5 and
                abs(r['summary']['distance_3d_m']-5.777748)<1e-6,'label consistency')
        r['lane_gate']=gate
        r['offline_longest']=check['longest']
        r['recheck']=orig['checks']
    return m


def render(m):
    p=Page(2400,2330)
    p.label(72,61,'Garage 旧版  |  10 m 对向行驶，两轮均在 5.76 m 处停止',44,INK,'Bold')
    p.label(2318,65,'原生坡面   /   历史闭环',24,ACCENT,'Bold','rm')
    p.label(76,133,'两轮均未抵达。第 145 帧导航首次耗尽边搜索预算。直线余段的方向缺分由归档条带另行复核，无法单凭缺分判明停车原因。',25,MUTED)
    p.rule(75,178,2318)
    section(p,m)
    p.rule(75,1002,2318)
    timeline(p,m)
    diagnostics(p,m)
    p.rule(75,1867,2318)
    p.label(74,1920,'04   第 145 帧还能核验多远',29,INK,'Bold')
    p.label(74,1976,'沿同一车头方向前进，再保持朝向倒回。',23,MUTED)
    p.label(74,2025,'仅复查当时的直线条带，未下发或执行。',23,MUTED)
    p.label(74,2074,'未纳入侧向搜索或后续新观测。',23,MUTED)
    x0,x1=811,2298
    def at(y):return x0+(x1-x0)*(y-5.76)/4.24
    for v,desc,anchor in [(5.76,'停车 5.76 m','lm'),(9.72,'最远可核验 9.72 m','rm')]:
        p.label(at(v),1932,desc,23,PURPLE,'Bold',anchor)
    p.rule(x0,1989,x1,GRID,8)
    dashed(p,(x0,1989),(at(9.72),1989),PURPLE,24)
    p.dot((x0,1989),11,INK)
    p.dot((at(9.72),1989),11,BG,PURPLE,4)
    p.dot((x1,1989),11,BG,GOAL,4)
    p.label((x0+at(9.72))/2,2038,'99 步 × 4 cm ＝ 单程 3.96 m',24,PURPLE,'Bold','mm')
    p.label(x1,2042,'目标 10.00 m',23,GOAL,'Bold','rm')
    p.label(x0,2101,'第 100 步若把车心移至 9.76 m，前缘就要读取 10.24 m 的首个缺分格。',23,INK)
    p.rule(75,2155,2318)
    p.label(75,2204,'两轮末帧静态支撑均为 475 / 475 格实测。累计实测面积下坡 119.4176 m²，上坡 123.4752 m²，均不计起点先验。车体俯仰按仿真记录取符号。',22,MUTED)
    p.label(75,2262,'来源   evidence/garage/grade10_down_01 与 grade10_up_01   ·   离线数据图   ·   单一坡段的运动学仿真，未验证接触动力学。新版试验另行核对。',22,MUTED)
    p.save('grade10_history')


GRAY,NEUTRAL=GRID,'#51697D'
if __name__=='__main__':
    report=review()
    render(report)
    report['png_sha256']=sha(OUT/'grade10_history.png')
    (OUT/'grade10_history.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
