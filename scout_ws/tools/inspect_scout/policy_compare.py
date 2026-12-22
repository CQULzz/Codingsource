"""Two independently executed 39 s simulations from the frozen Indoor study only.
Regenerate with python3 -B tools/inspect_scout/policy_compare.py. No simulator or ROS.
"""
from math import degrees, dist, isclose, remainder, tau
from itertools import groupby
import json
from draw import Page, INK, MUTED, OUT, WS, ACCENT, require, sha
from exploration import load

STUDY=WS/'evidence/sim/pair_rate_39s'
RATE, PAIR, REV, OPEN, GRID, PURPLE = '#2455A0', '#00796B', '#B64C10', '#AD2450', '#CDDCE3', '#7860A0'
TICK=100_000_000


def read(p):
    return json.loads(p.read_text())


def arm(k,comparison):
    trial='indoor_explorelongrviz'+k+'39'
    root=STUDY.parent/trial
    ref=comparison['arms'][k]
    checked=ref['input_sha256']
    require(ref['folder']==trial and all(sha(root/f)==v for f,v in checked.items()),'input mismatch')
    require(all(ref['checks'].values()) and ref['build']['policy']==k and
            ref['build']['sources_manifest_sha256']==sha(STUDY/'sources.sha256'),'unverified build')
    summary=load(trial)
    tr=list(map(json.loads,(root/'trajectory.jsonl').open()))
    nav=[a['result'] for a in map(json.loads,(root/'audit.jsonl').open()) if a['topic']=='navigation_status']
    rows=summary.pop('samples')
    require(len(rows)==390 and len(nav)==389 and summary['missing_nav_ns']==summary['missing_ht_ns']==[390*TICK],
            'recording horizon')
    require(summary['statuses']=={'verified':7,'revalidated':382} and
            summary['termination']['reason']=='39 s entity budget reached','outcome changed')
    require([(a['confirmed_ns'],a['decision_id']) for a in ref['entity_39s']['confirmed_arrivals']]==
            summary['arrivals'] and len(summary['arrivals'])==6,'arrival disagreement')
    for i,(t,s) in enumerate(zip(tr,rows),1):
        require(t['stamp_ns']==i*TICK and s['pose']==[t['x'],t['y'],t['yaw']],'pose')
        if i>1:
            require(t['source_version']==i-1 and t['nav_ack_ns']==t['source_plan_ns']==(i-1)*TICK and
                    abs(remainder(t['yaw']-tr[i-2]['yaw']-t['turn_rad'],tau))<1e-6,'step mismatch')
        s['cloud_sha256']=t['cloud_sha256']
        if i<=len(nav):
            n=nav[i-1]
            require(n['stamp_ns']==i*TICK and n['version']==i and n['exploration_choice']['policy']==k
                    and n['ok'] and n['prior_cells']==17393 and not n['auto_failures'],'navigation')
            s['executed_prior_cells']=n['executed_prior_cells']
            s['executed_measured_cells']=n['executed_measured_cells']
            require(n['executed_support_cells']==n['executed_prior_cells']+n['executed_measured_cells']
                    and not n['executed_hard_cells'] and not n['executed_unsupported_cells'],'support')
    decisions=summary['target_episodes']
    require(len(decisions)==len(ref['selections'])==7 and rows[-1]['state']=='tracking','final segment')
    for j,(a,b) in enumerate(zip(decisions,ref['selections']),1):
        require(a['id']==a['decision_id']==b['id']==j and a['stamp_ns']==b['version']*TICK
                and a['target']==b['target'] and a['successor']==b['successor']
                and a['exploration_choice']['same_menu']==b['same_menu'],'decision')
        if a['successor']:
            require(a['successor']['verified'] and not b['next_choice_after_reach']['matches_prediction']
                    and a['successor']['target']!=decisions[j]['target'],'successor execution changed')
    end=ref['entity_39s']
    require(isclose(summary['distance_m'],end['path_m'],abs_tol=1e-7) and
            isclose(summary['reverse_m'],end['reverse_m'],abs_tol=1e-7),'movement totals')
    return dict(trial=trial,hashes=checked,build=ref['build'],diagnostics=ref['diagnostics'],
                synchronized=ref['through_common_cutoff'],entity=end,decisions=decisions,
                trajectory_columns=['frame','x_m','y_m','yaw_rad','signed_m','state','measured_m2',
                                    'decision_id','executed_prior_cells','executed_measured_cells'],
                trajectory=[[i,*s['pose'],s['signed_m'],s['state'],s['measured_m2'],s.get('decision_id'),
                    s.get('executed_prior_cells'),s.get('executed_measured_cells')] for i,s in enumerate(rows,1)]),rows


def audit():
    c=read(STUDY/'comparison.json')
    require(c['status']=='complete' and all(c['checks'].values()) and c['common_confirmed_samples']==389 and
            sha(STUDY/'src.tar.gz')==c['frozen']['archive_sha256'],'incomplete frozen pair')
    a,A=arm('rate',c)
    b,B=arm('pair',c)
    require(a['build']['install_sha256']==b['build']['install_sha256'],'build mismatch')
    def first(predicate):
        return next(i for i,(x,y) in enumerate(zip(A,B),1) if predicate(x,y))
    split=dict(goal=first(lambda x,y:x['target']!=y['target']),
               yaw=first(lambda x,y:abs(remainder(x['pose'][2]-y['pose'][2],tau))>1e-6),
               cloud=first(lambda x,y:x['cloud_sha256']!=y['cloud_sha256']),
               centre=first(lambda x,y:dist(x['pose'][:2],y['pose'][:2])>1e-6))
    require(list(split.values())==[62,63,63,73] and c['first_difference_ns']['ht_summary']==63*TICK and
            c['first_difference_ns']['issued_word_or_target']==62*TICK and c['identical_scan_hashes_total']==62,
            'new split')
    require(A[62]['turn_rad']==-.12 and B[62]['turn_rad']==.12,'turn direction')
    delta=[round(y['measured_m2']-x['measured_m2'],4) for x,y in zip(A[:-1],B[:-1])]
    runs=[]
    for sign,group in groupby(enumerate(delta,1),lambda v:(v[1]>0)-(v[1]<0)):
        block=list(group)
        runs.append([block[0][0],block[-1][0],sign])
    require(runs==[[1,62,0],[63,83,-1],[84,115,1],[116,389,-1]],'relative areas')
    require((min(delta),delta.index(min(delta))+1,max(delta),delta.index(max(delta))+1,delta[-1])
            ==(-9.6624,341,.44,87,-5.3792),'area values')
    require((a['synchronized']['measured_m2'],b['synchronized']['measured_m2'])==(99.7792,94.4) and
            round(b['entity']['reverse_m']-a['entity']['reverse_m'],4)==-10.1205,'main outcomes')
    require([(i+1) for i,d in enumerate(b['decisions']) if d['successor']]==[4,5,6]
            and sum(v['continuation_trials'] for v in b['decisions'])==13
            and sum(v['verified_continuations'] for v in b['decisions'])==8
            and not any(v['continuation_trials'] or v['successor'] for v in a['decisions']),'successors')
    require([v['id'] for v in b['decisions'] if v['exploration_choice']['same_menu']['first_diff_rate']]==[4]
            and [v['id'] for v in b['decisions'] if v['exploration_choice']['same_menu']['first_diff_approx']]==[5],
            'same-menu rankings')
    return dict(comparison_sha256=sha(STUDY/'comparison.json'),frozen=c['frozen'],checks=c['checks'],
                split_frames=split,reported_first_difference_ns=c['first_difference_ns'],
                delta_pair_minus_rate_m2=delta,area_sign_runs_first_last_sign=runs,
                limits='Independent simulations, one trial per policy. 39.0 s entity only. '
                'Area ends at 38.9 s, counted from measured cells. Same-menu scores are counterfactual. '
                'No grid bag or complete candidate menu was archived. See diagnostics for redundant status omissions.',
                rate=a,pair=b)


def marker(p,at,n,c,r=16,empty=False):
    p.dot(at,r+3,'white','white',1)
    p.dot(at,r,'white' if empty else c,c,3)
    p.label(*at,n,r+3,c if empty else 'white','Bold','mm')


def track(p,r,left,k,c):
    row=r['trajectory']
    top,mid,scale=307,523,60
    right,bottom=left+1080,739
    def pt(x,y):
        return round(left+210+scale*x),round(mid-scale*y)
    p.label(left-26,247,'rate   单站选择' if k=='rate' else 'pair   考虑后继的首站选择',32,c,'Bold')
    e=r['entity']
    p.label(right,247,f"行程 {e['path_m']:.3f} m，倒车 {e['reverse_m']:.3f} m",25,INK,'Medium','rm')
    p.d.rectangle((left,top,right,bottom),fill='#F5F9FA',outline=GRID,width=2)
    for i in range(-2,15,2):
        x=pt(i,0)[0]
        p.d.line((x,top,x,bottom),fill=GRID,width=1 if i else 2)
        p.label(x,bottom+28,i,22,MUTED,'Regular','mm')
    for j in range(-3,4):
        y=pt(0,j)[1]
        p.rule(left,y,right,GRID,1 if j else 2)
        p.label(left-14,y,j,22,MUTED,'Regular','rm')
    p.label(left-10,top-16,'y / m',21,MUTED,'Medium','rm')
    p.label(right+7,bottom+28,'x / m',21,MUTED,'Medium')
    for a in range(0,360,7):
        p.d.arc((*pt(-3,3),*pt(3,-3)),a,a+4.2,fill=PURPLE,width=3)
    for w in (12,7):
        for x,y in zip(row,row[1:]):
            if not y[4]:
                continue
            p.d.line([pt(*x[1:3]),pt(*y[1:3])],fill='white' if w==12 else REV if y[4]<0 else c,width=w)
    for u,v in ([(120,128),(181,188),(245,253),(345,353)] if k=='rate' else
                [(119,127),(207,214),(303,310),(353,361)]):
        p.arrow(pt(*row[u-1][1:3]),pt(*row[v-1][1:3]),REV if row[v-1][4]<0 else c,5,17)
    p.dot(pt(0,0),7,'white',INK,3)
    x,y=pt(0,0)
    p.label(x-16,y,'起点',22,MUTED,'Medium','rm')
    for g in r['decisions'][:3]:
        p.dot(pt(*g['target'][:2]),5,INK,'white',2)
    x,y=pt(*r['decisions'][2]['target'][:2])
    p.d.line([x,y,x-25,y+42],fill=INK,width=2)
    p.label(x-26,y+63,'1–3 号相同',21,INK,'Medium','mm')
    offsets=([(39,-38),(0,-49),(55,0),(-36,-32)] if k=='rate' else
             [(-45,-38),(-48,-23),(0,-49),(42,12)])
    for i,(v,offset) in enumerate(zip(r['decisions'][3:],offsets),4):
        x,y=pt(*v['target'][:2])
        dest=x+offset[0],y+offset[1]
        col=c if i<7 else OPEN
        p.d.line([(x,y),dest],fill=col,width=2)
        p.dot((x,y),7,'white' if i==7 else col,col if i==7 else 'white',2)
        marker(p,dest,i,col,16,i==7)
    x,y=pt(*row[-1][1:3])
    p.d.polygon([(x-7,y),(x,y-7),(x+7,y),(x,y+7)],fill=OPEN,outline='white')
    p.d.line([(x,y),(x-40,y+7),(x-90,y+7)],fill=OPEN,width=2)
    p.label(x-96,y+7,'39.0 s 实体末位',21,OPEN,'Medium','rm')
    if k=='rate':
        p.label(right-88,top+123,'距 7 号目标仍有 5.536 m',23,OPEN,'Medium','rm')
    else:
        p.label(right-56,top+104,'7 号位置已到，朝向差 4.68°',23,OPEN,'Medium','rm')
    return right


def chart(p,r):
    left,right=145,1335
    p.label(76,932,'累计实测面积  /  m²',32,INK,'Bold')
    for x,c,s in [(625,RATE,'rate'),(830,PAIR,'pair'),(1035,INK,'前 62 帧相同')]:
        p.rule(x,932,x+53,c,6)
        p.label(x+65,932,s,23,c,'Medium')
    X=lambda t:round(left+t/40*(right-left))
    Y=lambda a:round(1304-a*2.93)
    D=lambda a:round(1435-a*15.0)
    for k in range(0,41,5):
        x=X(k)
        p.d.line((x,992,x,1304),fill=GRID,width=1)
        p.d.line((x,1410,x,1585),fill=GRID,width=1)
        p.label(x,1615,k,22,MUTED,'Regular','mm')
    for a in range(0,101,20):
        p.rule(left,Y(a),right,GRID)
        p.label(left-15,Y(a),a,22,MUTED,'Regular','rm')
    for a in [0,-5,-10]:
        p.rule(left,D(a),right,MUTED if not a else GRID,2)
        p.label(left-15,D(a),a,22,MUTED,'Regular','rm')
    for y in range(991,1305,18):
        p.d.line((X(6.2),y,X(6.2),y+10),fill=PURPLE,width=3)
    p.label(X(6.2)+14,1035,'6.2 s  首次选点不同',22,PURPLE,'Medium')
    def trace(values,start,stop,py,c,w=5):
        points=[]
        for i in range(start,stop+1):
            x=X(i/10)
            if points:
                points.append((x,points[-1][1]))
            points.append((x,py(values[i-1])))
        p.d.line(points,fill=c,width=w)
    a,b=([t[6] for t in r[k]['trajectory'][:-1]] for k in ('rate','pair'))
    trace(a,1,62,Y,INK)
    for vals,c,dy in [(a,RATE,-33),(b,PAIR,32)]:
        trace(vals,62,389,Y,c)
        end=(X(38.9),Y(vals[-1]))
        p.dot(end,7,c,'white',2)
        p.label(end[0],end[1]+dy,f'{vals[-1]:.4f}',23,c,'Bold','rm')
    p.label(77,1361,'面积差  /  m²',27,INK,'Bold')
    p.label(314,1361,'pair 减 rate，正值表示 pair 实测更多',23,MUTED)
    p.label(right,1361,'仅 8.4–11.5 s 为正',23,PAIR,'Medium','rm')
    d=r['delta_pair_minus_rate_m2']
    trace(d,1,389,D,INK,4)
    for i,color,dx,dy,label in [(87,PAIR,14,-27,'+0.4400'),(341,RATE,-30,-12,'−9.6624'),(389,INK,-8,-36,'−5.3792')]:
        x,y=X(i/10),D(d[i-1])
        p.dot((x,y),7,color,'white',2)
        p.label(x+dx,y+dy,label,22,color,'Bold','lm' if dx>0 else 'rm')
    p.label((left+right)/2,1659,'仿真时间 / s',22,MUTED,'Regular','mm')


def results(p,r):
    x0,x1=1436,2320
    p.label(x0,932,'从同一观测到不同动作',32,INK,'Bold')
    for i,(sec,note) in enumerate([('6.2 s','第 4 次选点分叉。此前及当帧点云哈希相同。'),
            ('6.3 s','rate 右转，pair 左转。车头、点云哈希及 HT 摘要分开。'),
            ('7.3 s','车心位置首次不同，pair 先沿 +y 前进 0.04 m。'),
            ('8.7 s','pair 到达 4 号，改选 5 号，未执行此前预测的后继。')]):
        y=1001+i*54
        p.label(x0,y,sec,25,PURPLE,'Bold')
        p.label(x0+117,y,note,23,INK)
    p.rule(x0,1209,x1)
    p.label(x0,1261,'同一时间窗内的结果',29,INK,'Bold')
    for x,txt,c in [(1970,'rate',RATE),(2154,'pair',PAIR),(2320,'pair − rate',INK)]:
        p.label(x,1261,txt,23,c,'Bold','rm')
    fields=[('实测面积 / m²','synchronized','measured_m2',4),('总行程 / m','entity','path_m',4),
            ('倒车里程 / m','entity','reverse_m',4),('绝对转角 / rad','entity','turn_rad',4)]
    for j,(label,source,key,digits) in enumerate(fields):
        y=1326+56*j
        va,vb=[r[k][source][key] for k in ('rate','pair')]
        p.label(x0,y,label,24,INK)
        for x,val,c in [(1970,va,RATE),(2154,vb,PAIR),(2320,vb-va,INK)]:
            p.label(x,y,format(val,('+' if x==2320 else '')+f'.{digits}f'),24,c,'Medium','rm')
    p.rule(x0,1534,x1)
    p.label(x0,1577,'面积截至 38.9 s。行程和转角采用 39.0 s 实体末帧。',23,MUTED)
    p.label(x0,1627,'两轮均选点 7 次、到达 6 次，末段仍为 tracking。',23,MUTED)


def render(r):
    p=Page(2400,2270)
    p.label(76,65,'Indoor  |  前瞻策略少测得 5.3792 m²，倒车里程减少 10.1205 m',47,INK,'Bold')
    p.label(2322,65,'同版本仿真  /  39 s',28,PAIR,'Bold','rm')
    p.label(78,141,'同一冻结构建与场景，分别运行 rate 和 pair。每轮 390 个实体姿态、389 个同步导航记录。两个地图窗口等比例，向右 +x，向上 +y。',26,MUTED)
    p.rule(76,184,2322)
    track(p,r['rate'],110,'rate',RATE)
    track(p,r['pair'],1242,'pair',PAIR)
    for x,c,label in [(95,RATE,'rate 前进'),(349,PAIR,'pair 前进'),(618,REV,'两图中的倒车段')]:
        p.rule(x,823,x+52,c,7)
        p.label(x+66,823,label,23,MUTED)
    for x in range(950,1010,21):
        p.rule(x,823,x+13,PURPLE,3)
    p.label(1023,823,'起点 3 m 先验边界',23,MUTED)
    marker(p,(1377,823),6,INK,14)
    p.label(1406,823,'已到达',23,MUTED)
    marker(p,(1611,823),7,OPEN,14,True)
    p.label(1640,823,'未完成',23,MUTED)
    p.label(2318,823,'箭头表示位移方向，菱形为末位。',22,MUTED,'Regular','rm')
    p.rule(76,870,2322)
    chart(p,r)
    results(p,r)
    p.rule(76,1702,2322)
    p.label(78,1756,'分叉后的实际选点和已核验后继',31,INK,'Bold')
    p.label(2322,1756,'前 3 次选点均在 0.1、2.2、4.2 s，分别于 2.2、4.2、6.2 s 到达。',23,MUTED,'Regular','rm')
    cols=[109,322,620,953,1279,1580,1980]
    for x,s in zip(cols,['编号','rate 选点 → 到达 / s','rate 目标 (x, y) / m','pair 选点 → 到达 / s','pair 目标 (x, y) / m','后继通过 / 尝试','pair 入选后继 (x, y) / m 与终向']):
        p.label(x,1822,s,22,MUTED,'Medium','mm')
    p.rule(78,1854,2320)
    for i,(a,b) in enumerate(zip(r['rate']['decisions'][3:],r['pair']['decisions'][3:]),4):
        def window(v):
            return f"{v['stamp_ns']/1e9:.1f} → "+(f"{v['arrived_ns']/1e9:.1f}" if 'arrived_ns' in v else '未完成')
        def xy(q):
            return f"({q[0]:.2f}, {q[1]:.2f})"
        nxt=b['successor']['target'] if b['successor'] else None
        vals=[i,window(a),xy(a['target']),window(b),xy(b['target']),
              f"{b['verified_continuations']} / {b['continuation_trials']}",
              f"{xy(nxt)}   {degrees(nxt[2]):+.1f}°" if nxt else '无']
        y=1884+(i-4)*53
        for x,val,col in zip(cols,vals,[INK,RATE,RATE,PAIR,PAIR,INK,INK]):
            p.label(x,y,val,23,OPEN if i==7 and '未完成' in str(val) else col,'Medium','mm')
        p.rule(78,y+27,2320,GRID,1)
    p.label(78,2119,'pair 的 13 次后继尝试有 8 次通过，5 次未通过，未记录逐次原因。第 4–6 次决策带后继，下次均另选目标。rate 未尝试后继规划。',23,INK)
    p.label(78,2170,'两轮 39.0 s 均无同戳地图或导航状态。面积取 measured_m2，按 4 cm 世界格去重，先验本身不计入。每种策略仅一次短程运行，无法判断稳定优劣。',23,MUTED)
    p.label(78,2222,'来源  indoor_explorelongrvizrate39  /  indoor_explorelongrvizpair39    ·    Gazebo 定高平面运动学，离线日志图    ·    无原始网格袋，未比较全部候选或完整网络张量。',22,MUTED)
    p.save('policy_compare')


if __name__=='__main__':
    report=audit()
    render(report)
    report['png_sha256']=sha(OUT/'policy_compare.png')
    (OUT/'policy_compare.json').write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
