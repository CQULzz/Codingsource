"""Independent footprint clipping and recorded-HT overlays for Indoor detour02."""
from math import sin,cos,pi,dist,degrees,isclose
import json
import sys
from zipfile import ZipFile

import numpy as np
from PIL import Image
from door_plot import (SIM, Page, GridMap, OUT, WS, point, rectangle, PHYSICAL, NAV, S,
                       GRAY, TRACK, ACCENT, OLD, INK, MUTED, EMPTY, VETO, GOAL, js,
                       require, sha, header, rgb)
from door_run import load, digest
from door_hubs import grid

NAME='indoor_door_detour02'
D=SIM/NAME
CACHE=OUT/'door_detour02_run.json'
PALE,VALID,TIP='#B3DFD4','#578EAD','#D47B13'
LIMITS=(3,118,312,427)


def clip(poly,axis,level,sign):
    if not poly:return []
    points=[]
    for u,v in zip(poly[-1:]+poly[:-1],poly):
        p,q=sign*(u[axis]-level),sign*(v[axis]-level)
        if (p<0)!=(q<0):
            t=p/(p-q)
            points.append(tuple(a+t*(b-a) for a,b in zip(u,v)))
        if q>=0:points.append(v)
    return points


def geometry(t,half,g):
    p=rectangle(point(t),half)['corners_xy_m']
    (l,r),(bottom,top)=g['x_m'],g['y_m']
    part=clip(clip(p,1,bottom,1),1,top,-1)
    section=min(min(x-l,r-x) for x,y in part) if part else None
    area=clip(clip(part,0,l,1),0,r,-1)
    measured=abs(sum(x*b-y*a for (x,y),(a,b) in zip(area,area[1:]+area[:1])))/2
    return dict(frame=t['frame'],pose=point(t),corners=p,inside_polygon=area,
                overlap_m2=measured,section_clearance_m=section,
                full_projection_margin_m=min(min(x-l,r-x) for x,y in p),
                penetration_m=max((y-bottom for x,y in area),default=0.),
                centre_inside=l<t['x']<r and bottom<t['y']<top)


def observation(z,meta,ht,n):
    a,valid,_,rec=grid(z,meta,ht)
    x,y=[round(f/S) for f in ht['center'][:2]]
    x0,x1,y0,y1=LIMITS
    X,Y=np.meshgrid(np.arange(x0,x1+1),np.arange(y0,y1+1))
    i,j=x+120-X,y+120-Y
    require(min(i.min(),j.min())>=0 and max(i.max(),j.max())<=240,'display outside recorded window')
    direct=a['me'].astype(bool)
    blocked=a['ob'].astype(bool)
    require(not (direct&blocked).any() and
            all(np.array_equal(np.isfinite(a[f's{k}']),valid) for k in range(8)),'HT mask')
    ids=np.where(blocked,3,np.where(valid,2,np.where(direct,1,0)))[i,j]
    # Static 0.97 by 0.74 m planning box facing +y, centred at map (1.16,16.36).
    target=(abs(X*S-1.16)<=.37+S/2)&(abs(Y*S-16.36)<=.485+S/2)
    require(target.sum()==475 and direct[i,j][target].all(),'goal bounds')
    data=dict(frame=n,ht_sha256=rec['sha256'],goal_cells=int(target.sum()),
              goal_direct=int(direct[i,j][target].sum()),goal_scored=int(valid[i,j][target].sum()),
              goal_fresh=int(a['fresh'][i,j][target].sum()),goal_ob=int(blocked[i,j][target].sum()))
    return ids,data


def gather(refresh):
    if refresh or not CACHE.is_file():
        report=load(NAME)
        require(report['finished'],'waiting for closed records')
        CACHE.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    run=js(CACHE)
    for name,h in run['input_sha256'].items():
        require(digest(D/name)==h,f'changed input {name}')
    sources=[SIM/'door_preflight/geometry.json',D/'finite_overlap.json',D/'verdict.json',
             D/'controller.json',D/'decisions.json',D/'first_rejection.json',CACHE]
    geom,finite,verdict,ctrl,decisions,reject,_=map(js,sources)
    g=geom['opening']
    rows=run['frames']
    c=run['checks']
    require(geom['mesh_sha256']==run['sweep']['mesh_sha256'] and
            finite['trajectory_sha256']==run['input_sha256']['trajectory.jsonl'] and
            c['entities']==943 and c['navigation_reports']==ctrl['raw_and_controller_prefix']==942 and
            c['moving_steps']==c['matched_moving_steps']==934 and c['complete_ticks']==941 and
            37200000000 in c['missing_ns']['points'] and not c['arrived'] and
            not verdict['gate']['body']['verified_passage'] and
            not verdict['gate']['planning']['verified_passage'] and
            all(r['status']=='no_verified_prefix' for r in rows[934:942]) and
            c['terminal_stationary'] and not rows[-1]['has_nav'],'outcomes')
    require(rows[718]['planned_end']==[3.84,14.4,0.] and
            rows[718]['prefix_source']=='observation_detour' and
            dist(point(rows[824]),rows[718]['planned_end'])<1e-6 and
            dist(point(rows[934]),[3.84,15.36,pi])<1e-8 and
            reject['version']==935 and reject['why'] is None and reject['path_poses']==0 and
            len(reject['prefix_trials'])==9 and all(x[1]=='hybrid_budget' for x in reject['prefix_trials']),
            'decision change')
    events={}
    for name,half,first,last in [('body',PHYSICAL,711,730),('planning',NAV,710,731)]:
        all_frames=[geometry(r,half,g) for r in rows]
        hit=[u for u in all_frames if u['overlap_m2']>1e-10]
        ref=finite['events'][name][0]
        peak=max(hit,key=lambda u:u['penetration_m'])
        require(not any(u['centre_inside'] for u in all_frames)
                and [u['frame'] for u in hit]==list(range(first,last+1))
                and peak['frame']==ref['max_depth']['frame']==725
                and abs(peak['penetration_m']-ref['max_depth']['depth_m'])<1e-10
                and abs(peak['overlap_m2']-ref['max_depth']['intersection_m2'])<1e-10
                and abs(min(u['section_clearance_m'] for u in hit)-ref['minimum_sampled_side_clearance_m'])<1e-10,
                'footprint clip')
        events[name]=hit
    require(events['body'][0]['full_projection_margin_m']<0 and
            isclose(events['body'][8]['section_clearance_m'],.0388) and
            isclose(events['body'][8]['penetration_m'],.06757),'section and projection')
    logs=[json.loads(s) for s in (D/'audit.jsonl').read_text().splitlines()]
    ht={q['stamp_ns']:q for q in logs if q['topic']=='ht'}
    obs,images={},{}
    meta=js(D/'rejection_cdr.json')
    with ZipFile(D/'rejection_cdr.zip') as z:
        for n in (719,935):
            images[n],obs[n]=observation(z,meta,ht[n*10**8],n)
            require(rows[n-1]['ht_sha256']==obs[n]['ht_sha256'],'HT receipt')
    require([obs[n]['goal_scored'] for n in (719,935)]==[0,71],'score counts')
    result=dict(source_sha256={str(f.relative_to(WS)):sha(f) for f in sources},
                geometry=g,goal=geom['terminal_xyyaw'],observations=obs,overlap=events,
                final_pose=point(rows[-1]),remaining_goal_m=c['remaining_m'],roi_world_indices=LIMITS,
                scope='Detour02 only. Recorded single-frame HT, native 4 cm cells. Direct and valid scoring '
                      'are distinct. Geometry is a post-run measurement. Clipping is pointwise, not a continuous '
                      'clearance or collision test. The plot includes no planned continuation after rejection.')
    return result,images,rows


class Local(GridMap):
    def __init__(self,p,a,x,y):
        self.p,self.x,self.y,self.s,self.b=p,x,y,9,LIMITS
        self.w,self.h=a.shape[1]*9,a.shape[0]*9
        lut=np.array([rgb(c) for c in [EMPTY,PALE,VALID,VETO]],dtype='uint8')
        q=Image.fromarray(lut[a[::-1]])
        p.im.paste(q.resize((self.w,self.h),getattr(Image,'Resampling',Image).NEAREST),(x,y))
        p.d.rectangle((x-1,y-1,x+self.w,y+self.h),outline=GRAY,width=2)


def panel(p,m,a,tr,n,left):
    v=Local(p,a,left,355)
    v.ticks([.5,1,1.5,2,2.5,3,3.5,4],[12.5,13,13.5,14,14.5,15,15.5,16,16.5,17])
    l,r=m['geometry']['x_m']
    low,high=m['geometry']['y_m']
    for y in (low,high):
        for k in range(0,20,2):v.leader((l+k*(r-l)/20,y),(l+(k+1)*(r-l)/20,y))
    for x in (l,r):
        p.d.line(v.xy(x,low)+v.xy(x,high),fill=INK,width=3)
    gx,gy,theta=m['goal']
    v.box(dict(x=gx,y=gy,yaw=theta),GOAL,NAV)
    p.dot(v.xy(gx,gy),8,GOAL)
    p.arrow(v.xy(gx,gy),v.xy(gx,gy+.32),GOAL,5,15)
    v.text(1.71,16.49,'最终目标',GOAL,23)
    v.text(1.71,16.30,'(1.16, 16.36) m',GOAL,21)
    v.text(1.17,15.30,'狭口',INK,24,'mm','Bold')
    v.text(.57,14.80,'入口',INK,20,'rm')
    v.text(.57,15.80,'出口',INK,20,'rm')
    v.path(tr[626:719],TRACK,8)
    if n==719:
        v.box(tr[718],TRACK)
        p.arrow(v.xy(1.32,14.39),v.xy(1.32,14.07),TRACK,5,16)
        v.text(1.91,14.43,'车头朝 −y',TRACK,23)
        v.text(1.91,14.24,'车尾部分伸入',TRACK,23)
        v.text(3.04,12.89,'倒车接近',TRACK,24)
        v.leader((2.6,12.76),(2.98,12.89),TRACK)
        v.text(2.90,15.52,'本帧目标足迹',INK,22)
        v.text(2.90,15.34,'直测 475 / 475',INK,22)
        v.text(2.90,15.16,'有效评分 0 格',INK,22)
    else:
        v.path(tr[718:825],ACCENT,8)
        v.path(tr[824:935],OLD,8)
        p.dot(v.xy(3.84,14.4),8,ACCENT)
        v.box(tr[934],OLD)
        p.arrow(v.xy(3.93,15.17),v.xy(3.63,15.17),OLD,5,15)
        v.text(3.33,15.97,'停车 (3.84, 15.36) m',OLD,22,'mm')
        v.text(3.83,14.19,'82.5 s',ACCENT,22,'mm')
        v.text(2.73,13.18,'撤回后向右绕行',ACCENT,22,'mm')
        v.text(.91,13.05,'目标直测 475 格',INK,21,'lm')
        v.text(.91,12.87,'有效评分 71 格',INK,21,'lm')
    p.dot(v.xy(1.32,14.40),9,TRACK)
    if n==935:p.dot(v.xy(3.84,15.36),8,OLD)


def detail(p,m,i,left):
    q=m['overlap']['body'][i-711]
    l,r=m['geometry']['x_m']
    low=m['geometry']['y_m'][0]
    x,y,yaw=q['pose']
    def xy(x,y): return (left+(x-.56)*260,1630+(15.09-y)*260)
    p.label(left+193,1575,f'第 {i} 帧   {degrees(yaw):.1f}°',24,INK,'Bold','mm')
    p.d.rectangle(xy(l,15.09)+xy(r,low),fill='#DDE9EE')
    for xx in (r,l):p.d.line(xy(xx,15.09)+xy(xx,low),fill=INK,width=4)
    for j in range(0,22,2):p.d.line(xy(l+j*(r-l)/22,low)+xy(l+(j+1)*(r-l)/22,low),fill=INK,width=2)
    c=[xy(*v) for v in q['corners']]
    p.d.line(c+[c[0]],fill=TRACK,width=4)
    p.d.polygon([xy(*v) for v in q['inside_polygon']],fill=TIP)
    p.dot(xy(x,y),7,TRACK)
    p.arrow(xy(x,y),xy(x+.34*cos(yaw),y+.34*sin(yaw)),TRACK,5,15)
    p.label(left+193,2061,f"伸入 {q['penetration_m']*100:.2f} cm",24,OLD,'Bold','mm')


def render(m,images,rows):
    p=Page(2400,2310)
    header(p,'绕行 02  |  车身局部伸入狭口后撤回，车心未进入',
           '仿真车身与狭口的重叠持续了 20 个采样时刻。沿 +y 最大伸入 18.36 cm。随后车辆向右绕行，连续 8 次未找到核准路径后停车。','室内狭口  /  独立复测')
    for x,c,label in [(78,VALID,'直测且八向评分有效'),(455,PALE,'直测但无有效评分'),(796,VETO,'本帧否决'),(1045,EMPTY,'无直测支撑')]:
        p.key(x,233,c,label,23)
    p.label(2315,233,'底图为各帧 HT，黑色狭口边线来自事后几何核验。',23,MUTED,'Regular','rm')
    p.label(78,297,'71.9 s  |  到达观察点，选择向右绕行',30,INK,'Bold')
    p.label(1272,297,'93.5 s  |  首次拒绝，距目标 2.860 m',30,INK,'Bold')
    for n,x in [(719,128),(935,1308)]:panel(p,m,images[n],rows,n,x)
    p.label(78,1481,'蓝线为第 627–719 帧的实驶轨迹，绿线为撤回、绕行至第 825 帧，橙线为此后的实驶轨迹。两图等比例，每格 4 cm。紫红框为目标停车足迹。',23,MUTED)
    p.rule(78,1524,2315)
    for i,x in [(711,75),(719,514),(725,952)]:detail(p,m,i,x)
    x=1455
    p.label(x,1577,'局部重叠与整车通过的区别',29,INK,'Bold')
    p.label(x,1636,'橙色为车身与狭口重叠部分。蓝箭头指车头。',23,INK)
    p.label(x,1690,'第 711–730 帧有重叠。第 719 帧车尾伸入',23,INK)
    p.label(x,1734,'6.76 cm，右侧余量 3.88 cm。随后原地转向，',23,INK)
    p.label(x,1778,'第 725 帧车角伸入最深，第 731 帧已撤出。',23,INK)
    p.label(x,1840,'最靠近入口时车心仍在入口外 39.74 cm。',24,OLD,'Bold')
    p.label(x,1893,'整车横向投影未能持续落在狭口两侧边界内。',23,MUTED)
    p.label(x,1947,'第 935–942 帧均未找到核准路径。第 943 帧',23,INK)
    p.label(x,1991,'静止在 (3.84, 15.36) m，车头朝 −x。',23,INK)
    p.label(x,2048,'无有效评分的直测格不能按低分处理。',22,MUTED)
    p.rule(78,2112,2315)
    p.label(78,2160,'原始 HT 与里程计和控制回执连续 942 帧，934 次运动均匹配上帧许可。第 372 帧缺旁路点云摘要，第 943 帧仅作末次实体回读。',23,MUTED)
    p.label(78,2211,'全程 23.478 m，倒车 15.820 m。局部图按 0.93 × 0.70 m 车身逐帧裁剪。重叠不代表碰撞，单帧余量也不保证连续净空。',23,MUTED)
    p.label(78,2262,'来源  evidence/sim/indoor_door_detour02  ·  独立运动学闭环的离线数据图，未验证接触动力学。评分格数只描述观测，未据此归因全部拒绝。',22,MUTED)
    p.save('door_overlap')


if __name__=='__main__':
    result,images,tr=gather('--recheck' in sys.argv)
    render(result,images,tr)
    result['png_sha256']=sha(OUT/'door_overlap.png')
    (OUT/'door_overlap.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
