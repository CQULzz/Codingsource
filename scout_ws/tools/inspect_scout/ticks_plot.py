"""Offline reproduction of the frozen three-arm Indoor trial. No planning or sensors."""
import json
from math import cos, sin, dist, tau, remainder, degrees
from fractions import Fraction
from itertools import combinations
from draw import WS, OUT, Page, INK, MUTED, BG, TRACK, ACCENT, GOAL, require, sha
from long_cross import rectangle, PHYSICAL, point
import ticks_fork as fork
import ticks_run as run

ARMS=('rate','approx','pair')
GREEN,BLUE,AMBER,PURPLE,GRAY=ACCENT,TRACK,'#B64C16','#744899','#D8E2E8'
ARM_NAMES={'rate':'单步','approx':'几何近似','pair':'核验后继'}


def plan_trace(c):
    leg=c['first_leg']
    require(not leg['ingress_ticks'] and not c['execution']['ingress'],'continuous ingress present')
    end,ctrl=fork.leg(c['root'],leg['word'])
    require(end==leg['end_grid'],'lattice expansion end')
    x,y,h,_=fork.world(c['root'])
    p=[[x,y,h]]
    for ds,da in ctrl:
        x,y,h=x+ds*cos(h),y+ds*sin(h),remainder(h+da,tau)
        p.append([x,y,h])
    require(fork.same_pose(p[-1],leg['end_xyyaw_gear']),'expanded end pose')
    return p


def ranked(c):
    rows=[]
    for i,next_goal,ticks,count,word in c['ordered']:
        end,first,margin,cost,gain=c['menu']['first'][i]
        ratio=Fraction(count*10,ticks)
        rows.append(dict(index=i,first_end_grid=end,first_word=first,next_goal=next_goal,
                         next_word=word,ticks=ticks,proxy_cells=count,proxy_cells_s=float(ratio),
                         exact_proxy_cells_s=str(ratio)))
    require(all(Fraction(a['exact_proxy_cells_s'])>=Fraction(b['exact_proxy_cells_s'])
                for a,b in zip(rows,rows[1:])), 'order')
    single=next((q for q in rows if q['next_goal'] is None),None)
    pair=next((q for q in rows if q['next_goal'] is not None),None)
    delta=None if not pair or not single else float(Fraction(single['exact_proxy_cells_s'])-
                                                   Fraction(pair['exact_proxy_cells_s']))
    return dict(frame=c['version'],total_ranked=len(rows),offered=len(c['menu']['proposed']),
                attempted=c['attempted_pairs'],verified=c['verified_continuations'],
                verified_in_budget=c['verified_in_budget'],ranked_pairs=sum(q['next_goal'] is not None for q in rows),
                winner=rows[0],best_single=single,best_pair=pair,single_minus_pair_cells_s=delta)


def arm(k,data,choices):
    rows=data['frames']
    n=k+'_path_ticks'
    folder=run.TRIAL/n
    review=run.read(folder/'review.json')
    require(choices['entity_frames']==len(rows)==390 and choices['source_receipts']==389 and
            rows[-1]['measured_m2'] is None and rows[-1]['status'] is None and
            all(h==data['input_sha256'][file] for file,h in choices['sha256'].items()
                if file in data['input_sha256']) and not data['rejected_frames'] and
            not data['support_conflict_frames'] and not review['missed_decisions'],'incomplete or failed arm')
    out=dict(totals=data['totals'],observer_gaps={z:v for z,v in data['observer_missing_frames'].items() if v},
             missing_perception_log=data['missing_perception_log_frames'],selected=[],executed_support={},
             decision_ms_median=review['decision_ms_median'],decision_ms_max=review['decision_ms_max'],
             input_sha256=data['input_sha256'])
    outside=[]
    for q in rows[:-1]:
        r=rectangle(point(q),PHYSICAL)['nearest_m']
        if r>3+1e-9:outside.append(q['frame'])
    require(outside and all(rows[i-1]['executed_measured_cells']==rows[i-1]['executed_support_cells']>0
                            for i in outside),'prior exit support')
    out['executed_support']=dict(first_full_body_outside=outside[0],fully_measured_outside_count=len(outside),
                                 last_prior_frame=max(q['frame'] for q in rows[:-1] if q['executed_prior_cells']))
    integral=sum((a['measured_m2']+b['measured_m2'])*(b['stamp_ns']-a['stamp_ns'])*.5e-9
                 for a,b in zip(rows[:-2],rows[1:-1],strict=True))
    require(abs(integral-data['totals']['measured_auc_m2s'])<1e-9,'integral')
    decisions=choices['selections']
    for c in decisions:
        i=c['version']
        detail=ranked(c)
        planned=plan_trace(c)
        last=c['execution']['last_entity_version']
        segment=rows[i-1:last]
        diff=next((a['frame'] for a,b in zip(segment,planned) if not fork.same_pose(point(a),b)),None)
        matched=diff is None and len(segment)<=len(planned)
        detail.update(measured_m2=rows[i-1]['measured_m2'],xyyaw=point(rows[i-1]),last_entity=last,
                      goal=c['first_leg']['end_xyyaw_gear'],outcome=c['execution']['outcome'],
                      matched_prefix=matched,matched_steps=len(segment)-1 if matched else None,
                      predicted_steps=len(planned)-1,first_mismatched_entity=diff)
        if last==390 and matched:
            detail['remaining_predicted_xyyaw']=planned[len(segment)-1:]
        out['selected'].append(detail)
    out['sequences']={}
    for key,fields in [('motion',['signed_m','turn_rad','state']),('pose',['x','y','yaw']),
                       ('cloud',['points','cloud_sha256']),('measured',['measured_cells','measured_m2']),
                       ('dispatch',['target','word'])]:
        samples=rows[:-1] if key in ('measured','dispatch') else rows
        out['sequences'][key]=run.canonical([[q['stamp_ns']]+[q[f] for f in fields] for q in samples])
    out['counts']={f:sum(item[f] for item in out['selected']) for f in
                   ('offered','attempted','verified','verified_in_budget','ranked_pairs')}
    return out


def audit():
    series=run.audit()
    changes=fork.audit()
    require(series['complete'] and changes['complete'] and not changes['errors'] and
            changes['build']==series['frozen']['build'],'awaiting three sealed runs')
    report=dict(arms={},differences={},trial=str(run.TRIAL.relative_to(WS)),study_sha256=run.STUDY_SHA,
                scope='单场景单次配对，按决策时间和回读时间分别对齐。面积来自控制器回执的唯一实测格数。'
                      '平均外推、覆盖率分母、模拟末帧感知均未使用。按动作词展开未执行余段仅供核对，未计入实测。')
    for k in ARMS:report['arms'][k]=arm(k,series['arms'][k+'_path_ticks'],changes['arms'][k])
    for a,b in combinations(reversed(ARMS),2):
        paired=changes['pairs'][a+'-'+b]
        r=series['comparisons'][a+'_path_ticks minus '+b+'_path_ticks']
        first={k:v['version'] if v else None for k,v in paired['first'].items()}
        same={k:v==report['arms'][b]['sequences'][k] for k,v in report['arms'][a]['sequences'].items()}
        require(first['target']==r['first_difference_frame']['target'] and
                first['plan_word']==r['first_difference_frame']['word'] and
                first['measured_m2']==r['first_difference_frame']['measured_cells'] and
                first['cloud_sha256']==r['first_difference_frame']['cloud_sha256'],'two audits disagree')
        report['differences'][a+'-'+b]=dict(first=first,exact_sequence_matches=same,
                                          delta=r['delta'],shared_decisions=paired['co_selections'])
    # Compare against the simulation team's sealed counters only after computing the two independent reports.
    compare,mechanism=run.TRIAL/'comparison.json',run.TRIAL/'mechanism.json'
    official,mech=map(run.read,(compare,mechanism))
    require(official['complete'] and official['all_sweeps_passed'] and
            official['study_sha256']==run.STUDY_SHA and official['measured_stop']==389 and
            official['entity_stop']==390 and len(official['comparisons'])==3,'sealed comparison')
    for k,r in report['arms'].items():
        n=k+'_path_ticks'
        o=official['runs'][n]
        summary=mech['arms'][n]['total']
        require(all(summary[t]==v for t,v in r['counts'].items()) and
                o['reached']==4 and o['censored']==1 and o['successors']['predicted']==0 and
                not o['withdrawals'] and o['prior_exit']['whole_body']['tick']==r['executed_support']['first_full_body_outside'] and
                all(r['input_sha256'][file]==h for file,h in o['hashes'].items()),'sealed metrics '+n)
    for k,rec in series['comparisons'].items():
        ref=official['comparisons'][k]
        require(ref['verified_common_input_through_fork'] and ref['first_dispatch_fork']==rec['first_dispatch_fork']
                and all(ref['delta'][t]==v for t,v in rec['delta'].items()),'pair result '+k)
    report['simulation_comparison_sha256']={str(p.relative_to(WS)):sha(p) for p in (compare,mechanism)}
    for path,data in [(run.OUT,series),(fork.OUT,changes)]:
        path.write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    report['audits']={str(f.relative_to(WS)):sha(f) for f in (run.OUT,fork.OUT)}
    return report,series,changes


def chart(p,m,rows):
    p.label(72,232,'01   三条累计实测面积曲线完全重合',33,INK,'Bold')
    p.label(73,290,'每个点为一帧的累计唯一实测格数 × 0.0016 m²。圆点标出重新选择路线的时刻。',23,MUTED)
    left,right,top,bottom=153,1400,378,906
    def xy(v,value):return left+(v-1)*(right-left)/388,bottom-value*(bottom-top)/120
    pts=[xy(r['frame'],r['measured_m2']) for r in rows[:-1]]
    p.d.polygon([(left,bottom)]+pts+[(right,bottom)],fill='#DFF0EC')
    for v in (1,50,100,150,200,250,300,350,389):
        x,_=xy(v,0)
        p.d.line((x,bottom,x,top),fill=GRAY,width=2)
        p.label(x,bottom+34,f'{v/10:g}',22,MUTED,anchor='mm')
    for k in range(0,121,20):
        x,y=xy(1,k)
        p.rule(x,y,right,GRAY,2)
        p.label(left-17,y,k,22,MUTED,anchor='rm')
    p.label(left-15,340,'m²',23,MUTED,'Medium','rm')
    p.rule(left,bottom,right,MUTED,2)
    p.d.line(pts,fill=GREEN,width=6,joint='curve')
    for v in (1,22,85,196,314,389):
        x,y=pts[v-1]
        p.dot((x,y),9,BLUE if v!=389 else GREEN)
        if v==1:
            p.label(x+23,y-10,'第 1 帧  ·  3.81 m²',21,BLUE,'Bold')
        elif v==389:
            p.label(x-7,y-39,'113.7536 m²',25,GREEN,'Bold','rm')
        else:
            p.label(x-1,y-41,f'第 {v} 帧',22,BLUE,'Bold','mm')
    p.label(776,990,'仿真时间 / s',23,MUTED,'Regular','mm')
    p.label(945,795,'面积曲线积分',25,GREEN,'Medium','mm')
    p.label(945,848,'2641.30464 m²·s',36,GREEN,'Bold','mm')
    p.label(75,1041,'积分范围为第 1–389 帧，共 38.8 秒。第 390 帧只计实体运动，未外推实测面积。',23,MUTED)


def dashed(p,a,b,col,w=4,step=18):
    length=dist(a,b)
    if length<1e-6:return
    def at(f):return tuple(x+(y-x)*min(f/length,1.) for x,y in zip(a,b))
    for k in range(0,int(length),step):
        p.d.line(at(k)+at(k+step*.55),fill=col,width=w)


def trace(p,m,rows):
    p.label(75,1152,'03   四次抵达，第五段在倒行途中结束',32,INK,'Bold')
    for x,c,desc in [(1030,BLUE,'前进'),(1230,AMBER,'倒车'),(1440,PURPLE,'剩余计划，未执行'),(1840,GREEN,'起点 3 m 先验边界')]:
        if c==PURPLE:dashed(p,(x,1153),(x+71,1153),c,5)
        else:p.rule(x,1153,x+71,c,6)
        p.label(x+87,1152,desc,23,c,'Medium')
    def xy(x,y,*_):return 199+139*x,1580-139*y
    xmin,xmax,ymin,ymax=-.36,15.0,-2.47,2.43
    p.d.rectangle(xy(xmin,ymax)+xy(xmax,ymin),outline='#B6C8D1',width=2)
    for i in range(0,16):
        p.d.line(xy(i,ymin)+xy(i,ymax),fill=GRAY,width=2)
        p.label(*xy(i,ymin-.21),f'{i}',21,MUTED,anchor='mm')
    for j in range(-2,3):
        p.d.line(xy(xmin,j)+xy(xmax,j),fill=GRAY,width=2)
        p.label(*xy(xmin-.12,j),str(j).replace('-','−'),21,MUTED,anchor='rm')
    p.label(*xy(xmin-.12,ymax+.02),'+y / m',22,MUTED,'Medium','rm')
    p.label(*xy(xmax,ymin-.47),'+x / m',22,MUTED,'Medium','rm')
    arc=[xy((9-z*z)**.5,z) for z in (ymin+(ymax-ymin)*i/300 for i in range(301))]
    p.d.line(arc,fill=GREEN,width=4)
    for u,v in zip(rows,rows[1:]):
        if v['signed_m']:
            p.d.line(xy(*point(u))+xy(*point(v)),fill=AMBER if v['signed_m']<0 else BLUE,width=8)
    seq=m['arms']['rate']['selected']
    residual=seq[-1]['remaining_predicted_xyyaw']
    # The first part is collinear at Q5. Dashes follow arc length without
    # resetting their phase at each short lattice motion.
    offset=0.
    for a,b in zip(residual,residual[1:]):
        u,v=xy(*a),xy(*b)
        length=dist(u,v)
        if length<1e-5:continue
        for n in range(int(offset//21),int((offset+length)//21)+1):
            lo,hi=max(offset,n*21),min(offset+length,n*21+12)
            if hi<=lo:continue
            def at(d):return tuple(x+(y-x)*(d-offset)/length for x,y in zip(u,v))
            p.d.line(at(lo)+at(hi),fill=PURPLE,width=5)
        offset+=length
    for v in (1,22,85,196,314,390):
        q=rows[v-1]
        p.dot(xy(*point(q)),11,AMBER if v==390 else BLUE)
    p.label(*xy(.08,.26),'起点',22,INK,'Medium','mm')
    p.label(*xy(.80,-.32),'第 22 帧',23,BLUE,'Bold','mm')
    p.label(*xy(2.50,1.32),'第 85 帧',23,BLUE,'Bold','rm')
    p.d.line(xy(2.55,1.28)+xy(2.87,.99),fill=BLUE,width=2)
    p.label(*xy(1.06,-1.48),'3 m 先验',23,GREEN,'Bold','mm')
    p.label(*xy(1.06,-1.86),'仅显示右侧圆弧',20,MUTED,'Regular','mm')
    p.dot(xy(*point(rows[102])),9,GREEN)
    p.d.line(xy(*point(rows[102]))+xy(3.70,1.65),fill=GREEN,width=2)
    p.label(*xy(3.79,1.68),'第 103 帧，整车首次出圈',24,GREEN,'Bold')
    p.label(*xy(6.72,-.32),'第 196 帧',23,BLUE,'Bold','mm')
    p.label(*xy(10.32,-2.23),'第 314 帧',23,BLUE,'Bold','mm')
    p.label(*xy(11.68,-1.90),'第 333 帧起倒车',22,AMBER,'Medium')
    p.d.line(xy(11.58,-1.87)+xy(10.56,-1.92),fill=AMBER,width=2)
    q=rows[-1]
    p.arrow(xy(q['x'],q['y']),xy(q['x']+.39*cos(q['yaw']),q['y']+.39*sin(q['yaw'])),INK,4,15)
    p.label(*xy(12.60,.69),'第 390 帧，车头朝 −135°',24,AMBER,'Bold','rm')
    p.label(*xy(12.60,.35),'(12.84, 0.36) m   ·   仍在倒车',23,MUTED,'Regular','rm')
    p.d.line(xy(12.66,.49)+xy(12.82,.38),fill=AMBER,width=2)
    g=seq[-1]['goal']
    p.dot(xy(*g),12,BG,PURPLE,4)
    p.label(*xy(14.16,2.00),'计划终点 (14.40, 1.88) m',24,PURPLE,'Bold','rm')
    p.label(*xy(13.75,1.68),'尚未到达',22,PURPLE,'Regular','rm')
    p.label(*xy(5.1,-1.43),'三组实驶均为 15.432 m，其中倒行 3.281 m。',23,INK,'Bold','mm')
    p.label(*xy(5.1,-1.86),'末段记录到 76 / 119 个预计控制周期。',22,MUTED,'Regular','mm')
    p.label(76,2023,'第 34 帧最后一次使用先验支撑。第 103–389 帧整车位于圈外，287 帧执行扫体均由实测支撑。第 390 帧没有同戳导航回执。',23,MUTED)


def comparison(p,m):
    p.label(1480,232,'02   第 22 帧，排序首次不同',32,INK,'Bold')
    p.label(1480,290,'三组输入相同，均有 4 条首段和 6 项后继提案。',23,MUTED)
    p.label(1480,353,'进入排序的路线数',25,INK,'Bold')
    for x,col,txt in [(1830,BLUE,'单段'),(2025,PURPLE,'含后继')]:p.key(x,353,col,txt,21)
    for j,k in enumerate(ARMS):
        d=m['arms'][k]['selected'][1]
        total=d['total_ranked']
        base=total-d['ranked_pairs']
        y=418+65*j
        p.label(1480,y,ARM_NAMES[k],24,INK,'Medium')
        p.d.rectangle((1625,y-15,1625+57*base,y+15),fill=BLUE)
        if d['ranked_pairs']:p.d.rectangle((1625+57*base,y-15,1625+57*total,y+15),fill=PURPLE)
        p.label(1645+57*total,y,str(total),24,INK,'Bold')
    p.rule(1480,604,2315)
    p.label(1480,655,'最高预测收益率  /  去重代理格每秒',25,INK,'Bold')
    for j,(label,c,count,ticks) in enumerate([
            ('三组选中的单段',BLUE,267,63),('核验组最佳两段',PURPLE,267,72),
            ('近似组最佳两段',PURPLE,259,72)]):
        y=716+j*52
        p.label(1480,y,label,23,c,'Medium')
        p.label(1960,y,f'{count} 格 ÷ {ticks/10:.1f} s',23,MUTED,'Regular','mm')
        p.label(2294,y,f'{count*10/ticks:.2f}',26,c,'Bold','rm')
    p.rule(1480,874,2315)
    p.label(1480,925,'核验组的最佳两段和单段预测同为 267 格，',23,INK)
    p.label(1480,973,'多花 0.9 秒，未获选。三组都驶向 (2.88, 0.96) m。',23,INK)
    p.label(1480,1038,'代理格数用于选路，不计入左图的实测面积。',22,MUTED)


def validate(m,series):
    require([m['arms'][a]['observer_gaps'] for a in ARMS]==[dict(points=[48],ht=[64]),{},dict(points=[10])],'observer gaps')
    for key,z in m['differences'].items():
        require(all(z['exact_sequence_matches'].values()) and z['first']['ordered']==22 and
                z['first']['scored_routes']==22 and all(z['first'][k] is None for k in
                ('plan_word','selected_first_leg','winner_route','entity_motion','cloud_sha256','score')) and
                all(t['comparable'] and t['first_leg_same'] for t in z['shared_decisions']),'joint sequence '+key)
    for k,r in m['arms'].items():
        t=r['totals']
        rows=series['arms'][k+'_path_ticks']['frames']
        require(abs(t['measured_auc_m2s']-2641.30464)<1e-8 and abs(t['final_m2']-113.7536)<1e-8 and
                abs(t['path_m']-15.431556)<1e-6 and abs(t['reverse_m']-3.280975)<1e-6 and
                [z['frame'] for z in rows if z['signed_m']<0]==list(range(333,391)) and
                abs(degrees(rows[-1]['yaw'])+135)<1e-7 and
                dist(point(rows[-1])[:2],(12.84,.36))<1e-7 and
                r['executed_support']==dict(first_full_body_outside=103,fully_measured_outside_count=287,last_prior_frame=34),
                'curve annotation')
        entries=r['selected']
        require([c['frame'] for c in entries]==[1,22,85,196,314] and
                all(z['matched_prefix'] and not z['winner']['next_goal'] for z in entries) and
                [z['outcome'] for z in entries]==['reached']*4+['budget_ended'] and
                [entries[-1][s] for s in ('matched_steps','predicted_steps')]==[76,119] and
                dist(entries[-1]['goal'][:2],[14.4,1.88])<1e-7 and entries[1]['winner']['proxy_cells']==267
                and entries[1]['winner']['ticks']==63 and entries[1]['offered']==6 and
                entries[1]['total_ranked']==dict(rate=4,approx=10,pair=8)[k] and
                r['counts']['offered']==24,'choice annotation')
        if k!='rate':
            require(entries[1]['best_pair']['proxy_cells']==(267 if k=='pair' else 259) and
                    entries[1]['best_pair']['ticks']==72,'second-leg illustration')
    require(m['arms']['pair']['counts']==dict(offered=24,attempted=24,verified=9,verified_in_budget=7,ranked_pairs=7)
            and m['arms']['approx']['counts']['ranked_pairs']==12,'dispatch counts')


def render(m,series):
    validate(m,series)
    p=Page(2400,2470)
    p.label(73,60,'三种探索策略  |  候选排序不同，实际路线与实测面积相同',45,INK,'Bold')
    p.label(2316,67,'Indoor   /   冻结试验',25,GREEN,'Bold','rm')
    p.label(74,129,'单步、几何近似和核验后继各独立运行一次。5 次选点均选中同一首段，389 条计划动作串、390 帧位姿与点云散列逐帧相同。',26,MUTED)
    p.rule(75,178,2318)
    rows=series['arms']['rate_path_ticks']['frames']
    chart(p,m,rows)
    comparison(p,m)
    p.rule(75,1098,2318)
    trace(p,m,rows)
    p.rule(75,2077,2318)
    p.label(75,2131,'全部 5 次选点',27,INK,'Bold')
    p.label(424,2131,'各组均获 24 项后继提案。单步组只评首段。几何近似组有 12 条两段路线入选排序。核验组 9 条通过运动检查，7 条在 15 秒预算内。',23,INK)
    p.label(424,2182,'没有两段路线胜出。第 1、22、85、196、314 帧的输入摘要、首段及提案均相同。两种前瞻策略在本次运行中均未改变实测面积。',23,INK)
    p.rule(75,2237,2318)
    times=[m['arms'][k]['totals']['elapsed_wall_s'] for k in ARMS]
    ms=[m['arms'][k]['decision_ms_median'] for k in ARMS]
    p.label(75,2289,'计时与证据范围',27,INK,'Bold')
    p.label(424,2289,'按单步、几何近似、核验后继顺序，运行墙钟为 '+ ' / '.join(f'{s:.1f}' for s in times)+' 秒。5 次新决策的规划耗时中位数分别为 '+ ' / '.join(f'{x/1000:.3f}' for x in ms)+' 秒。',23,INK)
    p.label(424,2340,'单步组旁路缺第 48 帧点云和第 64 帧 HT 摘要，核验组缺第 10 帧点云摘要。控制回执完整。各组仅运行一次，不能推及其他场景。',22,MUTED)
    p.rule(75,2390,2318)
    p.label(76,2431,'来源   evidence/sim/path_ticks.AQnGQM55   ·   冻结安装与同一场景网格   ·   运动学仿真闭环的离线数据图   ·   面积不含起点先验，无覆盖率分母',22,MUTED)
    p.save('path_ticks')


if __name__=='__main__':
    m,series,changes=audit()
    render(m,series)
    m['png_sha256']=sha(OUT/'path_ticks.png')
    (OUT/'path_ticks.json').write_text(json.dumps(m,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
