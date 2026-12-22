"""Offline figure for the two independent frontier01 Indoor runs.

Read the two actual trajectories, matching permits, audit logs and checked summaries.
No simulated continuation, trajectory synthesis, planner import, ROS or GPU.
"""
from pathlib import Path
from math import cos, sin, pi, dist, hypot
import json
import sys
from draw import WS, OUT, Page, INK, MUTED, BG, TRACK, ACCENT, require
from ticks_run import digest, read

FRONT,PAIR='frontier_nearest_ticks','pair_path_ticks'
NAMES=(FRONT,PAIR)
ROOT=Path('/mnt/data/scout_research_20261219/sim77/frontier01')
LOCAL=WS/'evidence/sim/frontier01'
BLUE,TEAL,ORANGE,GRID,GRAY=TRACK,ACCENT,'#A4440C','#D7E2E7','#738A99'
COLORS=(BLUE,TEAL)
LABELS=('最近前沿','双段组')


def write(p,data):
    p.write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n')


def near(a,b,eps=1e-8):
    return abs(a-b)<=eps


def gather():
    hashes={}
    def src(p):
        hashes[str(p.relative_to(WS)) if p.is_relative_to(WS) else str(p)]=digest(p)
        return read(p)
    raw=src(OUT/'frontier_run.json')
    choices=src(OUT/'frontier_choices.json')
    ref=src(LOCAL/'comparison.json')
    motion=src(LOCAL/'motion.json')
    loc=src(LOCAL/'location.json')
    require(raw['complete'] and choices['complete'] and ref['complete'] and ref['all_sweeps_passed']
            and loc['trial']==str(ROOT) and loc['study_sha256']==ref['study_sha256']==raw['frozen']['study_sha256'],
            'frozen runs')
    c=raw['comparison']
    require(c['first_dispatch_fork']==ref['first_dispatch_fork']==22 and
            c['first_different_control_source_version']==motion['first_control_source']==27 and
            c['shared_observed_prefix_frames']==27 and not c['raw_ht_comparable'] and
            all(c['first_difference_frame'][k]==28 for k in ('entity','xy','yaw','area','ht','cloud','motion')) and
            choices['comparison']['common_decision_frames'][1]['common_first_indices']==[[0,2],[1,3]] and
            c['common_decisions'][1]==dict(frame=22,same_menu=False,same_evidence_digest=True,same_dispatch=False),
            'dispatch and input fork')
    arms={}
    for n,key in enumerate(NAMES):
        r=raw['arms'][key]
        selected=choices['runs'][key]
        official=ref['runs'][key]
        tr_path=ROOT/key/'feedback/trajectory.jsonl'
        for name,sha in r['input_sha256'].items():
            require(digest(ROOT/key/name)==sha,'mismatch '+key+' '+name)
        tr=[json.loads(i) for i in tr_path.read_text().splitlines()]
        a=r['frames']
        t=r['totals']
        b=src(LOCAL/key/'brief.json')
        require(t['entities']==len(tr)==len(a)==390 and t['receipts']==t['matched_controls']==389 and
                t['selected']==[9,5][n] and t['reached']==t['selected']-1 and t['last_xyyaw']==b['last_pose']
                and not r['rejected_frames'] and not r['support_conflict_frames'] and
                r['observer_missing_frames']['ht']==[[321],[]][n] and
                ('execution_status' in r['observer_topics_at_entity_stop'])==bool(n) and
                not a[-1]['has_nav'] and a[-1]['ht_summary'] is None and a[-1]['measured_m2'] is None and
                a[-1]['state']=='tracking','arm integrity')
        rows=[]
        for i,(e,q) in enumerate(zip(tr,a,strict=True),1):
            permit=tr[i]['source_status'] if i<390 else None
            require(e['stamp_ns']==q['stamp_ns']==i*100000000 and
                    all(e[k]==q[k] for k in ('x','y','yaw','signed_m','turn_rad','cloud_sha256')) and
                    (not permit or permit['map_ns']==permit['plan_ns']==q['stamp_ns'] and
                     permit['measured_cells']==q['measured_cells'] and
                     near(q['measured_m2'],q['measured_cells']*.0016) and permit['ok'] and
                     dist(q['odom_xyyaw'],permit['measured_pose'][:3])<1e-7),'pair '+str(i))
            rows.append({k:q[k] for k in ('frame','stamp_ns','x','y','yaw','signed_m','turn_rad','measured_m2',
                         'measured_cells','executed_prior_cells','executed_measured_cells','executed_support_cells')})
        auc=sum((x['measured_cells']+y['measured_cells']) for x,y in zip(a[:388],a[1:389],strict=True))/12500
        require(near(auc,t['measured_auc_m2s']) and near(auc,selected['counts']['measured_auc_m2s']) and
                all(near(t[q],official['whole'][q],5.1e-7) for q in ('measured_auc_m2s','path_m','reverse_m','rotation_rad',
                     'initial_m2','final_m2','new_m2')) and
                b['first_full_body_outside']==[189,103][n] and
                b['all_measured_outside']==b['outside_frames']==[201,287][n],'reported integral or movement')
        episodes=[]
        for e,report,decision in zip(selected['episodes'],r['decisions'],official['decisions'],strict=True):
            k=e['frame']
            require(k==report['frame']==decision['version'] and
                    dist(e['target'],report['target'])<1e-8 and
                    e['word']==report['word'] and e['planned_ticks']==report['control_ticks']==decision['predicted_ticks']
                    and e['actual_ticks']==report['observed_steps']==decision['observed_ticks'] and
                    e['completed']==(decision['outcome']=='reached') and
                    e['rank']['evidence_sha256']==report['evidence_sha256'] and
                    e['rank']['menu_sha256']==report['menu_sha256'] and not e['rank']['selected_next_goal'],
                    'choice or completed extent')
            item={k:e[k] for k in ('frame','start_pose','target','planned_ticks','actual_ticks','actual_length_m',
                    'first_position_frame','first_pose_frame','reached_frame','completed','last_entity_frame','last_pose',
                    'remaining_path_m','distance_to_target_m','timing_error_ticks')}
            item.update(menu=report['menu_sha256'],input_digest=report['evidence_sha256'],
                    same_as_rate=e['rank']['same_as_rate'],proposed=report['trials'],verified=report['verified'],
                    in_budget=report['verified_in_budget'],successor=report['next_goal'])
            episodes.append(item)
        require(all(u['completed'] and u['timing_error_ticks']==0 for u in episodes[:-1]) and
                not episodes[-1]['completed'] and episodes[-1]['last_entity_frame']==390 and
                [episodes[-1][q] for q in ('frame','actual_ticks','planned_ticks')]==[[331,59,73],[314,76,119]][n],
                'unclosed segment')
        arms[key]=dict(rows=rows,goals=episodes,totals=t,prior_exit=official['prior_exit'],
                       fully_supported_outside=b['all_measured_outside'],source_sha256=r['input_sha256'],
                       gaps={k:v for k,v in r['observer_missing_frames'].items() if v},
                       terminal_topics=r['observer_topics_at_entity_stop'],frame22=selected['episodes'][1]['rank'])
    front,pair=arms.values()
    require(all(q['same_as_rate'] and not q['successor'] for q in pair['goals']) and
            [sum(q[k] for q in pair['goals']) for k in ('proposed','verified','in_budget')]==[24,9,7] and
            len(front['frame22']['first_legs'])==2 and len(pair['frame22']['first_legs'])==4 and
            front['frame22']['selected']['word']==pair['frame22']['first_legs'][2]['word'] and
            [pair['frame22']['ordered_in_budget'][j][2:4] for j in range(3)]==[[63,267],[72,267],[20,73]] and
            [f['frame'] for f in front['goals'] if not f['same_as_rate']]==[42,86,121,146],
            'candidate evidence')
    d=[b['measured_m2']-a['measured_m2'] for a,b in zip(front['rows'][:-1],pair['rows'][:-1],strict=True)]
    delta={k:pair['totals'][k]-front['totals'][k] for k in ('final_m2','measured_auc_m2s','path_m','reverse_m','rotation_rad')}
    require(all(z==0 for z in d[:27]) and min(d[27:])>0 and near(d[-1],38.5728) and
            near(sum(u+v for u,v in zip(d,d[1:]))*.05,delta['measured_auc_m2s']) and
            near(delta['measured_auc_m2s'],716.36864) and near(delta['reverse_m'],2.01710555) and
            near(d[308],33.9088) and near(d[331],31.5824) and
            near(front['rows'][320]['measured_m2'],64.0656) and
            all(near(delta[k],ref['pair_minus_frontier'][k],1.1e-6) for k in delta),'areas and delta')
    return dict(arms=arms,delta_pair_minus_frontier=delta,difference_m2=d,source_sha256=hashes,
                first_difference=c['first_difference_frame'],first_control_decision=27,
                shared_prefix_digests=c['shared_prefix_digests'],comparison_inputs=c['common_decisions'],
                study_sha256=ref['study_sha256'],scope=raw['scope'])


def bind_area(m):
    path=OUT/'frontier_area.json'
    area=read(path)
    m['source_sha256'][str(path.relative_to(WS))]=digest(path)
    for name,arm in m['arms'].items():
        a=area['runs'][name]
        require(a['prior']['first_exit']['whole_body']['v']==arm['prior_exit']['whole_body']['tick'] and
                a['prior']['all_measured_outside']==arm['fully_supported_outside'] and
                all(near(a['area'][k],arm['totals'][k]) for k in ('measured_auc_m2s','initial_m2','final_m2')) and
                all(near(a['motion_full'][k],arm['totals'][k]) for k in ('path_m','reverse_m')),'area crosscheck')
        for row,u in zip(arm['rows'],a['frames'],strict=True):
            require(row['frame']==u['v'] and row['stamp_ns']==u['stamp_ns'] and row['measured_m2']==u['measured_m2']
                    and near(row['signed_m'],u['signed_m']) and near(row['turn_rad'],u['turn_rad']),'frame crosscheck')
        arm['motion_through_389']=a['motion_common']
        arm['prior']=a['prior']


def equal_xy_transform(x_bounds, y_bounds, left, top, width, height):
    """Return an equal-scale transform and its actual drawing box."""
    x0,x1=x_bounds; y0,y1=y_bounds
    scale=min(width/(x1-x0), height/(y1-y0))
    used_w=(x1-x0)*scale; used_h=(y1-y0)*scale
    lx=left+(width-used_w)/2; ty=top+(height-used_h)/2
    box=(lx,ty,lx+used_w,ty+used_h)
    def transform(x,y): return lx+(x-x0)*scale, ty+(y1-y)*scale
    return transform,box,scale


def check_xy_fit(points, x_bounds, y_bounds, box, transform, margin=0.):
    """Require equal, orthogonal world axes and keep data plus marker radii in bounds."""
    (x0,x1),(y0,y1)=x_bounds,y_bounds
    left,top,right,bottom=box
    o=transform(x0,y0)
    u=transform(x1,y0)
    v=transform(x0,y1)
    sx,sy=(u[0]-o[0])/(x1-x0),(o[1]-v[1])/(y1-y0)
    require(sx>0 and near(sx,sy) and near(u[1],o[1]) and near(v[0],o[0])
            and dist(o,(left,bottom))<1e-6 and dist(transform(x1,y1),(right,top))<1e-6,
            'map axes must be orthogonal, east right, north up and identically scaled')
    for x,y in points:
        u,v=transform(x,y)
        require(left+margin-1e-6<=u<=right-margin+1e-6 and top+margin-1e-6<=v<=bottom-margin+1e-6,
                'trajectory or reference geometry outside equal-scale map')
    return dict(x_px_per_m=sx,y_px_per_m=sy,clearance_checked_px=margin,points=len(points))


def map_layout(m):
    """Compute and validate a reusable equal-scale map layout."""
    all_points=[(q['x'],q['y']) for key in NAMES for q in m['arms'][key]['rows']]
    x0=-3.7; x1=max(3.7,max(x for x,y in all_points)+.72)
    y0=-3.7; y1=max(3.7,max(y for x,y in all_points)+.82)
    xy,box,scale=equal_xy_transform((x0,x1),(y0,y1),122,350,1060,845)
    arrows=[(r['x']+.30*cos(r['yaw']),r['y']+.30*sin(r['yaw'])) for r in [m['arms'][k]['rows'][-1] for k in NAMES]]
    check=check_xy_fit(all_points+arrows+[(x,y) for x in (-3,3) for y in (-3,3)],(x0,x1),(y0,y1),box,xy,12.)
    return dict(x_bounds=[x0,x1],y_bounds=[y0,y1],box_px=list(box),scale_px_per_m=scale,trajectory_points=len(all_points),verified=check)


def plot_xy(p,m):
    p.label(75,235,'01   两臂实驶轨迹与 3 m 先验边界',32,INK,'Bold')
    p.label(76,288,'同一冻结场景的实际车心回读   ·   世界坐标 / m   ·   等比例坐标',23,MUTED)
    # Bounds include both actual trajectories and the complete 3 m reference circle.
    layout=map_layout(m)
    x0,x1=layout['x_bounds']; y0,y1=layout['y_bounds']
    xy,box,scale=equal_xy_transform((x0,x1),(y0,y1),122,350,1060,845)
    left,top,right,bottom=box
    for x in range(-2,14,2):
        u=xy(x,y0)[0]
        p.d.line((u,top,u,bottom),fill=GRID,width=1)
        p.label(u,bottom+25,str(x),20,MUTED,anchor='mm')
    for y in range(-2,11,2):
        v=xy(x0,y)[1]
        p.d.line((left,v,right,v),fill=GRID,width=1)
        p.label(left-12,v,str(y),20,MUTED,anchor='rm')
    p.d.rectangle((left,top,right,bottom),outline='#A3B5BF',width=2)
    p.label(right+10,bottom+25,'x / m',20,MUTED,'Medium','lm')
    p.label(left-12,top-14,'y / m',20,MUTED,'Medium','rm')
    # Full circle, rather than an elliptical arc, because the transform is equal-scale.
    circle=[xy(-3,3),xy(3,-3)]
    p.d.ellipse(circle,outline=GRAY,width=3)
    p.label(*xy(3.25,-2.93),'3 m 先验边界',21,MUTED,'Medium','mm')
    for key,col in [(FRONT,BLUE),(PAIR,TEAL)]:
        rows=m['arms'][key]['rows']; pts=[xy(q['x'],q['y']) for q in rows]
        p.d.line(pts,fill=col,width=7,joint='curve')
        for v in (1,22,28,103,189,314,331,390):
            q=rows[v-1]; p.dot(xy(q['x'],q['y']),8,col,BG,2)
        q=rows[-1]
        p.arrow(xy(q['x'],q['y']),xy(q['x']+.30*cos(q['yaw']),q['y']+.30*sin(q['yaw'])),col,5,17)
    p.d.line(xy(.8,0)+xy(.15,-1.05),fill=INK,width=2)
    p.dot(xy(.8,0),9,INK)
    p.label(*xy(.15,-1.4),'第 22 帧',21,INK,'Bold','mm')
    p.label(*xy(.15,-1.89),'(0.80, 0)',20,MUTED,'Medium','mm')
    # Legend is below the map, outside the trajectories and coordinate labels.
    ly=bottom+78
    p.rule(left,ly,left+42,BLUE,7); p.label(left+58,ly,'最近前沿  末帧 (2.88, 10.04)',21,BLUE,'Bold','lm')
    p.rule(left+400,ly,left+442,TEAL,7); p.label(left+458,ly,'双段组  末帧 (12.84, 0.36)',21,TEAL,'Bold','lm')
    p.label(left+938,ly,'末帧坐标 / m',20,MUTED,'Medium','rm')
    p.label(left+270,ly+43,'最近前沿车身 v189 首次离开 3 m 先验',21,BLUE,'Bold','mm')
    p.label(left+760,ly+43,'双段组车身 v103 首次离开 3 m 先验',21,TEAL,'Bold','mm')
    p.label(1260,350,'首个实质分叉',29,INK,'Bold')
    p.label(1260,402,'v22 改选目标',23,MUTED)
    p.label(1260,448,'前沿  (1.40, −0.20, −26.57°)',24,BLUE,'Bold')
    p.label(1260,494,'双段  (2.88, 0.96, +26.57°)',24,TEAL,'Bold')
    p.label(1260,556,'v27 控制首次不同',23,MUTED)
    p.label(1260,601,'前沿转 −0.12 rad',24,BLUE,'Bold')
    p.label(1260,647,'双段移 +0.04 m',24,TEAL,'Bold')
    p.label(1260,709,'v28 实姿、点云和累计面积首次不同',23,MUTED)
    p.label(1260,754,'前 27 帧共享实姿与点云载荷 SHA',24,INK,'Bold')
    p.label(1260,800,'原始 HT 仅有摘要，不能断言逐字节相同',22,MUTED)
    p.label(1260,880,'末段尚未闭合',29,INK,'Bold')
    p.label(1260,928,'前沿 v331 起执行 59 / 73 个控制周期',24,BLUE,'Bold')
    p.label(1260,974,'距目标仍有 0.52 m，未推演剩余动作',22,MUTED)
    p.label(1260,1025,'双段 v314 起执行 76 / 119 个周期',24,TEAL,'Bold')
    p.label(1260,1071,'距目标直线 2.178 m，原计划还余 2.182 m。',22,MUTED)
    p.rule(1260,1132,2310)
    p.label(1260,1198,'两组都在行进中用完 390 帧预算。',25,INK,'Bold')
    p.label(1260,1250,'最近前沿末帧前进 4 cm，双段组末帧倒行 5.66 cm。',23,MUTED)

def plot_area(p,m):
    p.label(75,1432,'02   实测面积随时间变化',32,INK,'Bold')
    p.label(76,1485,'第 1–389 帧按 0.1 s 间隔积分。第 390 帧有实姿和点云，缺同戳面积。',23,MUTED)
    left,top,w,h=125,1550,2150,480
    def xy(v,a): return left+(v-1)*w/388,top+h-a*h/120
    for a in (0,25,50,75,100,120):
        u=xy(1,a)[1]; p.d.line((left,u,left+w,u),fill=GRID if a else '#9BAEB8',width=2); p.label(left-12,u,f'{a:g}',20,MUTED,anchor='rm')
    for v in (1,28,103,189,309,332,389):
        u=xy(v,0)[0]; p.d.line((u,top,u,top+h),fill=GRID,width=1); p.label(u,top+h+25,str(v),20,MUTED,anchor='mm')
    for key,col in [(FRONT,BLUE),(PAIR,TEAL)]:
        rows=m['arms'][key]['rows']; pts=[xy(q['frame'],q['measured_m2']) for q in rows[:-1]]
        p.d.line(pts,fill=col,width=5,joint='curve')
        for v in (28,103,189,309,332,389): p.dot(xy(v,rows[v-1]['measured_m2']),7,col,BG,2)
    p.label(left+w/2,top+h+70,'仿真帧',22,MUTED,'Medium','mm')
    p.label(left-12,top-33,'面积 / m²',20,MUTED,'Medium','rm')
    p.rule(1420,2088,1470,BLUE,7);p.label(1485,2088,'前沿组 75.1808 m²',23,BLUE,'Bold','lm')
    p.rule(1840,2088,1890,TEAL,7);p.label(1905,2088,'双段组 113.7536 m²',23,TEAL,'Bold','lm')
    p.label(75,2150,'第 28 帧差异从 0.352 m² 开始，此后双段组累计面积保持领先。',25,INK,'Bold')
    p.label(75,2195,'领先最大为 38.5728 m²。v309→332，前沿组新增 2.5072 m²，双段组新增 0.1808 m²，领先收窄 2.3264 m²。',23,MUTED)


def plot_decisions(p,m):
    p.label(75,2275,'03   选点与证据范围',30,INK,'Bold')
    p.label(440,2275,'最近前沿',23,BLUE,'Bold'); p.label(670,2275,'双段组',23,TEAL,'Bold')
    labels=[('选点 / 到达', '9 / 8','5 / 4'),('先验外整车且全实测', '201 帧','287 帧'),('连续无增长最长', '8 帧','6 帧'),('倒车（含 v390）','1.2639 m','3.2810 m'),('实测面积积分','1924.936 m²·s','2641.30464 m²·s')]
    y=2320
    for lab,a,b in labels:
        p.label(78,y,lab,23,INK,'Medium'); p.label(440,y,a,24,BLUE,'Bold'); p.label(670,y,b,24,TEAL,'Bold'); y+=38
    p.label(1005,2275,'后继核验',27,INK,'Bold')
    p.label(1005,2320,'双段组 24 项提案，9 项通过核验，7 项在预算内参与排名，0 项最终选中。',23,INK)
    p.label(1005,2370,'两组候选提名和排序同时变化，面积差不能单独归因于后继核验。',22,MUTED)
    p.label(1005,2420,'前沿组缺 v321 独立 HT 摘要。两组 v390 均无 HT、导航或面积记录，未补齐。',22,MUTED)
    p.rule(75,2508,2318)
    p.label(76,2555,'来源   frontier_nearest_ticks / pair_path_ticks   ·   同一冻结场景、100 ms 仿真步   ·   实测面积来自回执中的累计格数，起点先验不计入实测',21,MUTED)


def render(m):
    p=Page(2400,2670)
    p.label(75,57,'室内探索  |  双段组末次实测面积多 38.5728 m²',45,INK,'Bold')
    p.label(2315,63,'Indoor   /   闭环仿真',25,ACCENT,'Bold','rm')
    p.label(76,120,'最近前沿与双段策略分别运行一次。第 22 帧选点不同，第 28 帧实际轨迹与实测面积首次不同。',26,MUTED)
    p.rule(75,165,2318)
    plot_xy(p,m); plot_area(p,m); plot_decisions(p,m); p.save('frontier_compare')


def main():
    m=gather();
    bind_area(m)
    m['equal_scale_map_check']=map_layout(m)
    render(m)
    m['png_sha256']=digest(OUT/'frontier_compare.png')
    write(OUT/'frontier_compare.json',m)


if __name__=='__main__':main()
