"""Offline scientific figures for two recorded Indoor fixed-goal runs.

Run door_run.py, door_hubs.py and door_grid.py first. No planner is executed.
"""
import hashlib
import json
from math import cos, sin, hypot, dist, pi, degrees, isclose
import numpy as np
from PIL import Image, ImageDraw
from draw import WS, OUT, Page, INK, MUTED, ACCENT, TRACK, GOAL, S, BG, require, sha, rgb, font
from long_cross import point, rectangle, PHYSICAL, NAV
from door_grid import SIM, ROOT, EXTENT

BASE=SIM/'indoor_door_baseline01'
NAVDIR=WS/'evidence/navigation'
OLD,TAIL,PURPLE,GRAY,KNOWN,SWEPT,VETO,EMPTY='#AC4412','#B7500B','#745693','#9DB3BE','#A4D9CA','#81ABCB','#A8264C','#EFF3F5'
MAP_COLORS=[EMPTY,KNOWN,SWEPT,VETO]


def js(path):
    return json.loads(path.read_text())


def gather():
    sources=[OUT/'door_runs.json',OUT/'door_hubs.json',OUT/'door_grid.json',
             SIM/'door_preflight/geometry.json',BASE/'diagnose.json',BASE/'edges_original.json',
             ROOT/'verdict.json',ROOT/'archival_diagnosis.json',NAVDIR/'door_decision.json',
             NAVDIR/'door_detour01_review.json']
    runs,hubs,grid,g,diag,edges,verdict,arch,decision,review=map(js,sources)
    for rel,h in grid['source_hashes'].items():
        require(sha(WS/rel)==h,f'changed {rel}')
    for name in ('baseline','detour'):
        r=runs[name]
        require(r['finished'] and not r['checks']['arrived'] and not r['checks']['body_passed'] and
                r['sweep']['mesh_sha256']==g['mesh_sha256'] and
                r['passage']['entry_x_m']==g['opening']['x_m'] and
                r['passage']['entry_y_m']==g['opening']['y_m'][0] and
                not r['passage']['passage']['body']['entered'],'changed geometry')
    require(runs['goal_xyyaw']==g['terminal_xyyaw']==decision['goal'] and
            runs['comparison']['identical_sensor_prefix_frames']==45 and
            runs['comparison']['first_difference_frame']['xy'] is None,'goal or common window')
    A,B=[runs[k]['frames'] for k in ('baseline','detour')]
    require([len(A),len(B)]==[53,483] and A[44]['why']==['unknown',[20,397]] and
            sum(t['status']=='no_verified_prefix' for t in A)==8 and
            B[44]['prefix_source']=='observation_detour' and
            B[44]['planned_end']==decision['first_target']==list(point(B[82])) and
            next(t['frame'] for t in B[45:] if dist(point(t)[:2],point(A[44])[:2])>1e-6)==56 and
            abs(B[45]['turn_rad']-.12)<1e-7,'first fork')
    check=runs['detour']['checks']
    require(check['complete_prefix_frames']==469 and len(verdict['moving_without_permit'])==12 and
            verdict['moving_without_permit']==check['moving_without_prior_report_ns'] and
            check['navigation_reports']==470 and check['result_report_count']==477 and
            arch['continuous_confirmed_actions']==469 and arch['resulting_pose']==list(point(B[469])) and
            check['raw_pairs']==470 and not check['terminal_stationary'] and
            review['frames']==469 and review['last_checked_pose']==list(point(B[469])) and
            B[469]['previous_permit_matched'] and B[469]['has_raw_pair'] and not B[469]['has_nav']
            and B[474]['has_nav'] and not B[474]['has_raw_pair'],'archive evidence')
    gr=grid['frames']
    require(grid['frame_id']=='map' and EXTENT==tuple(grid['world_index_bounds']) and
            all(s['swept_support_measured_prior'][2]==0 for s in gr[116:]) and
            grid['first_frame']['body_outside']==157 and
            gr[82]['ever']-gr[44]['ever']==decision['new_measured_cells']==5344 and
            gr[468]['measured_m2']==decision['last_measured_m2']==69.2304 and
            gr[468]['max_seen_y_m']<g['opening']['y_m'][0],'measured map')
    maps={}
    with np.load(OUT/'door_grid.npz',allow_pickle=False) as ar:
        for name in ar.files:
            n=int(name.split('_')[-1])
            a=ar[name]
            require(hashlib.sha256(a.tobytes()).hexdigest()==grid['map_sha256'][str(n)],'grid digest')
            require((a==1).sum()==gr[n-1]['untraversed'] and (a==3).sum()==gr[n-1]['veto'],'grid counts')
            maps[n]=a
    legs=hubs['detour']['legs']
    selected=[s for s in legs if s['is_roadmap_hub']]
    require([s['frame'] for s in selected]==[45,99,143,187,231,275,319,363,407,451] and
            all(s['roadmap_unvisited'] and s['valid_s0_s7'] and
                grid['selected_endpoints'][str(s['frame'])]['untraversed'] for s in selected)
            and [s['swept_prior_cells'] for s in selected]==[80,3]+[0]*8
            and [s['prior_gates'] for s in selected]==[19]+[0]*9 and
            sum(bool(s['entity_match_ns']) for s in selected)==9 and not selected[-1]['entity_match_ns'],
            'review changed endpoint selection')
    require(not edges['decision_field_mismatches'] and not edges['changed_navigation_sources'] and
            all(maps[45][y-EXTENT[2],x-EXTENT[0]]==3 for x,y in (v['grid'] for v in edges['obstacle_witnesses'])) and
            len(edges['failed_edges'])==4 and all(e['hybrid']['status']=='budget' for e in edges['failed_edges'])
            and diag['raw_diagnostic']['exact_goal_support']['unknown']==475,'baseline diagnostic')
    left,right=g['opening']['x_m']
    entry,exit_y=g['opening']['y_m']
    # The relevant recorded poses are axis-aligned and strictly south of the gate.
    rows=[]
    for name,t in [('baseline',A[44]),('synchronous',B[468]),('last_confirmed_action',B[469]),('entity_only',B[-1])]:
        require(abs(cos(t['yaw']))<1.e-7 and t['y']+.465<entry,'axis aligned distance only')
        x=t['x']
        corner=min(x+.35,max(x-.35,(left+right)/2)),t['y']+.465
        on_gate=min(right,max(left,corner[0])),entry
        rows.append(dict(scope=name,frame=t['frame'],xyyaw=point(t),body_point=corner,entry_point=on_gate,
                         body_to_entrance_m=dist(corner,on_gate),goal_distance_m=dist(point(t)[:2],g['terminal_xyyaw'][:2])))
    for key,row in [('baseline',rows[0]),('detour',rows[-1])]:
        require(isclose(row['body_to_entrance_m'],runs[key]['passage']['passage']['body']['min_recorded_box_to_entry_m']),
                'entrance distance')
    y,x=np.nonzero(maps[469]==1)
    x,y=(x+EXTENT[0])*S,(y+EXTENT[2])*S
    ds=np.hypot(np.maximum.reduce([left-x,x-right,np.zeros_like(x)]),entry-y)
    nearest=np.flatnonzero(abs(ds-ds.min())<1e-8)
    require(isclose(ds.min(),1.03743) and len(nearest)==11,'review nearest measured cells')
    meta=dict(sources={str(p.relative_to(WS)):sha(p) for p in sources+[OUT/'door_grid.npz']},
              geometry=g['opening'],goal=g['terminal_xyyaw'],comparison=runs['comparison'],distances=rows,
              selected_hubs=[dict(s,letter=chr(65+i)) for i,s in enumerate(selected)],
              nearest_untraversed_centres_xy_m=list(zip(x[nearest].tolist(),y[nearest].tolist())),
              nearest_untraversed_to_entrance_m=float(ds.min()),first_frame=grid['first_frame'],
              plotted_maps={n:gr[n-1] for n in (45,469)},branch_obstacle_witnesses=edges['obstacle_witnesses'],
              scope='Two recorded Indoor runs. Mapping uses only the detour archive through each specified frame. '
                    'The 3 m circle is a prior, not measured. Geometry is for retrospective annotation only. '
                    'Grid distances to the entrance are geometric, not feasible route lengths. Only selected hubs are localized. '
                    'The tail after frame 469 has incomplete evidence. Neither run entered the gap.')
    return meta,maps,A,B


class GridMap:
    def __init__(self,p,a,x,y,bounds,s):
        self.p,self.x,self.y,self.b,self.s=p,x,y,bounds,s
        xl,xr,yb,yt=bounds
        view=a[yb-EXTENT[2]:yt-EXTENT[2]+1,xl-EXTENT[0]:xr-EXTENT[0]+1][::-1,:]
        self.w,self.h=view.shape[1]*s,view.shape[0]*s
        q=Image.fromarray(np.asarray([rgb(c) for c in MAP_COLORS],dtype='uint8')[view])
        p.im.paste(q.resize((self.w,self.h),getattr(Image,'Resampling',Image).NEAREST),(x,y))
        p.d.rectangle((x-1,y-1,x+self.w,y+self.h),outline=GRAY,width=2)
    def xy(self,x,y):
        return (self.x+(x/S-self.b[0]+.5)*self.s,self.y+(self.b[3]-y/S+.5)*self.s)
    def ticks(self,xx,yy):
        p=self.p
        for i in xx:
            x=self.xy(i,0)[0]
            b=self.y+self.h
            p.d.line((x,b,x,b+9),fill=MUTED,width=2)
            p.label(x,b+29,i,22,MUTED,'Regular','mm')
        for i in yy:
            y=self.xy(0,i)[1]
            p.rule(self.x-8,y,self.x,MUTED)
            p.label(self.x-16,y,i,22,MUTED,'Regular','rm')
        p.label(self.x-9,self.y-23,'y / m',22,MUTED,'Medium','rm')
        p.label(self.x+self.w,self.y+self.h+29,'x / m',22,MUTED,'Medium','rm')
    def prior(self):
        for i in range(0,360,6):
            self.p.d.arc(self.xy(-3,3)+self.xy(3,-3),i,i+3.5,fill=PURPLE,width=4)
    def path(self,seq,c,width=8):
        pts=[self.xy(t['x'],t['y']) for t in seq]
        for col,w in [('white',width+6),(c,width)]:
            self.p.d.line(pts,fill=col,width=w,joint='curve')
    def box(self,t,col=INK,hw=PHYSICAL):
        pts=[self.xy(*q) for q in rectangle(point(t),hw)['corners_xy_m']]
        self.p.d.line(pts+[pts[0]],fill=col,width=3)
    def text(self,x,y,text,color=INK,size=22,anchor='lm',weight='Medium'):
        self.p.d.text(self.xy(x,y),text,font=font(size,weight),anchor=anchor,fill=color,stroke_width=4,stroke_fill=BG)
    def leader(self,a,b,c=INK):
        self.p.d.line(self.xy(*a)+self.xy(*b),fill=c,width=2)


def header(p,title,subtitle,tag):
    p.label(72,63,title,46,INK,'Bold')
    p.label(2315,65,tag,26,ACCENT,'Bold','rm')
    p.label(74,135,subtitle,26,MUTED)
    p.rule(74,181,2315)


def caption(p,y):
    for x,c,s in [(75,KNOWN,'直测未驶'),(326,SWEPT,'直测已驶'),(568,VETO,'否决格'),(784,EMPTY,'无直测支撑')]:
        p.key(x,y,c,s,22)


def overview(m,maps,A,B):
    p=Page(2390,2160)
    header(p,'室内狭口  |  基线停车，绕行继续到距入口 4.88 m 处',
           '两轮均未进入狭口，也未到达目标。绕行末帧仍在倒车。连续同步记录到 46.9 s，之后的轨迹仅表示仿真实体回读。','实测地图  /  事后几何')
    p.label(74,229,'绕行轮的实测地图与两轮实体轨迹',31,INK,'Bold')
    caption(p,289)
    v=GridMap(p,maps[469],132,360,(-88,198,-87,435),3)
    v.ticks(range(-3,8),range(-3,18))
    v.prior()
    v.path(B[:45],TRACK)
    v.path(B[44:469],ACCENT)
    v.path(B[468:],TAIL)
    p.dot(v.xy(0,0),8,TRACK)
    v.text(-.20,-.24,'起点',TRACK,22,'rm')
    v.text(-1.91,-2.64,'3 m 先验',PURPLE,22,'mm')
    v.text(-.38,1.22,'基线停车',OLD,22,'rm')
    p.dot(v.xy(0,1.2),10,OLD)
    # A-I matched a later entity pose. J is an uncompleted plan endpoint.
    for k,r in enumerate(m['selected_hubs']):
        x,y=r['planned_end'][:2]
        if k<9:
            p.dot(v.xy(x,y),9,ACCENT,'white',3)
        else:
            p.dot(v.xy(x,y),11,'white',INK,4)
        if k==9:
            v.text(x-.51,y+.04,r['letter'],INK,22,'rm','Bold')
        else:
            v.text(x+(.31 if k else .07),y+(.06 if k else -.4),r['letter'],INK,22,'lm' if k else 'mm','Bold')
    # Dimensional annotations are separate from the measured grid.
    g=m['geometry']
    l,r=g['x_m']
    a,b=g['y_m']
    p.d.line(v.xy(l,a)+v.xy(l,b),fill=INK,width=5)
    p.d.line(v.xy(r,a)+v.xy(r,b),fill=INK,width=5)
    for yy in (a,b):
        for j in range(0,10,2):
            v.leader((l+(r-l)*j/10,yy),(l+(r-l)*(j+1)/10,yy),INK)
    v.text(2.03,a+.10,'入口  y = 14.797 m',INK,23)
    v.text(2.03,b,'出口  y = 15.797 m',INK,23)
    gx,gy,_=m['goal']
    p.dot(v.xy(gx,gy),10,GOAL)
    p.arrow(v.xy(gx,gy+.1),v.xy(gx,gy+.60),GOAL,4,14)
    v.text(2.03,gy+.12,'目标 (1.16, 16.36) m',GOAL,23)
    v.text(-3.04,16.75,'事后几何',MUTED,22)
    v.text(-3.04,16.24,'仅供量距',MUTED,22)
    v.text(-3.04,13.94,'直测格心',ACCENT,22)
    v.text(-3.04,13.49,'最高 y = 13.76 m',ACCENT,22)
    v.leader((-.08,13.76),(1.18,13.76),ACCENT)
    for q in m['nearest_untraversed_centres_xy_m']:
        p.dot(v.xy(*q),2,ACCENT,ACCENT,1)
    v.box(B[-1],TAIL)
    # This reference segment ends at the rear corner, not the centre.
    row=m['distances'][-1]
    q=np.array(row['body_point'])
    w=np.array(row['entry_point'])
    for j in range(0,38,2):
        v.leader(q+(w-q)*j/38,q+(w-q)*(j+1)/38,TAIL)
    v.text(3.22,12.37,'车身距入口',TAIL,22)
    v.text(3.22,11.87,'4.882 m',TAIL,25,'lm','Bold')
    v.leader((2.18,12.22),(3.04,12.22),TAIL)
    v.leader((3.23,9.52),(4.17,10.18),TAIL)
    v.text(4.26,10.20,'48.3 s  末次回读',TAIL,22)
    v.leader((2.88,8.96),(4.17,8.85),ACCENT)
    v.text(4.26,8.84,'46.9 s  同步截止',ACCENT,22)
    v.text(3.67,5.16,'倒车向 +y',ACCENT,22)
    p.arrow(v.xy(3.84,5.46),v.xy(3.84,6.36),ACCENT,5,16)
    v.text(3.67,4.70,'平移时车头朝 −y',MUTED,21)
    p.label(74,2015,'第 469 帧累计实测 69.2304 m²，当前直测未驶 35,353 格。每格 4 cm。',22,MUTED)
    p.label(74,2061,'蓝线为共同轨迹，绿线为绕行。橙色末段缺少部分审计记录。',22,MUTED)
    p.label(74,2107,'狭口标线来自独立几何预检。空心 J 为未完成的规划端点。',22,MUTED)
    x=1074
    p.label(x,230,'首处分叉在 4.5 s，车心位于 (0, 1.20) m',31,INK,'Bold')
    p.label(x,292,'前 45 帧的点云负载哈希、HT 和里程计原始消息一致。',25,INK)
    p.label(x,344,'基线未找到核准路径，连续 8 次拒绝，5.3 s 结束时仍在原地。',25,OLD,'Medium')
    p.label(x,396,'绕行先转向，随后倒车到 A。第 46 帧起朝向和点云出现差异。',25,ACCENT,'Medium')
    p.label(x,448,'共同记录到第 53 帧，两轮车心始终同位。绕行第 56 帧才离开停车点。',23,MUTED)
    p.rule(x,494,2315)
    p.label(x,541,'入口、目标和记录终点',31,INK,'Bold')
    p.label(x,596,'墙与落地方块之间净宽 1.061 m，纵深 1.000 m。目标位于出口以北 0.563 m。',24,INK)
    p.label(x,643,'下表测量车身矩形到有限入口线段、车心到目标的直线距离。',23,MUTED)
    cols=[x,1695,2015,2312]
    def row(y,values,col=INK,bold=False):
        for i,(xx,s) in enumerate(zip(cols,values)):
            p.label(xx,y,s,23,col,'Bold' if bold else 'Regular','rm' if i else 'lm')
    row(703,['读数时刻','车心 y / m','车身距入口 / m','车心距目标 / m'],MUTED,True)
    for i,(r,name,c) in enumerate(zip(m['distances'],['基线首次拒绝  4.5 s','绕行同步截止  46.9 s','末次连续许可的回读  47.0 s','绕行末次回读  48.3 s'],[OLD,ACCENT,INK,TAIL])):
        row(757+50*i,[name,f"{r['xyyaw'][1]:.2f}",f"{r['body_to_entrance_m']:.3f}",f"{r['goal_distance_m']:.3f}"],c,i in (1,3))
    p.label(x,971,'同步截止时，距入口最近的直测格心仍差 1.037 m，狭口内没有直测支撑。',23,MUTED)
    p.rule(x,1012,2315)
    p.label(x,1062,'实际入选的 10 个路网端点',31,INK,'Bold')
    p.label(x,1118,'选取时均有直测、八向评分有效，且未被此前扫体覆盖。A 至 I 后有同位姿回读。',24,INK)
    colx=[x,1364,1600,1830,2077,2310]
    def hubrow(y,v,c=INK,bold=False):
        for i,(xx,s) in enumerate(zip(colx,v)):
            p.label(xx,y,s,22,c,'Bold' if bold else 'Regular','lm' if not i else 'rm')
    hubrow(1176,['端点','选取帧','x / m','y / m','先验格数','位姿匹配 / s'],MUTED,True)
    for k,r in enumerate(m['selected_hubs']):
        fx,fy=r['planned_end'][:2]
        hubrow(1228+43*k,[r['letter'],r['frame'],f'{fx:.2f}',f'{fy:.2f}',r['swept_prior_cells'],
                           f"{r['entity_match_ns']/1e9:.1f}" if r['entity_match_ns'] else '未匹配'],TAIL if k==9 else INK,k==9)
    p.label(x,1677,'先验格数按整段获选路径的扫体统计。A 在圈内，B 在圈外，B 段仍用到 3 格先验。',22,MUTED)
    p.label(x,1723,'从 11.7 s 至同步截止，每步扫体均有直测支撑，含历史直测。15.7 s 整车出圈。',22,MUTED)
    p.label(x,1769,'另有两次先验边界选点。日志未保存全部路网坐标，无法确定全路网最近端点。',22,MUTED)
    p.rule(x,1811,2315)
    p.label(x,1860,'为何不能认定通过',30,INK,'Bold')
    p.label(x,1917,'绕行实驶 11.944 m，其中倒车 10.744 m。最后车心 (2.88, 9.52) m，航向 −90°。',23,INK)
    p.label(x,1965,'归档触发限制后结束。483 次回读中，13 次缺同戳导航，12 步缺前帧许可记录。',23,INK)
    p.label(x,2015,'第 470 帧有原始观测对但缺导航，第 475 帧有导航但缺原始对。缺项未补齐。',22,MUTED)
    p.label(x,2061,'两轮源码清单有 5 项差异。单轮运动学仿真未验证接触动力学或实车安全性。',22,MUTED)
    p.label(x,2107,'来源  indoor_door_baseline01、indoor_door_detour01  ·  离线数据图',22,MUTED)
    p.save('door_compare')


if __name__=='__main__':
    m,maps,A,B=gather()
    overview(m,maps,A,B)
    m['png_sha256']={'door_compare.png':sha(OUT/'door_compare.png')}
    (OUT/'door_compare.json').write_text(json.dumps(m,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
