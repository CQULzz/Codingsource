"""Paired true GridMaps and all 667 sensor stamps, without running the planner.

From scout_ws, python3 -B tools/inspect_scout/real667_plot.py --recheck
Only --recheck reads the original bag. Source summaries and both GridMaps are
checked on every run. Local path nodes come from the original action string.
"""
import argparse
from collections import Counter
import json
from math import cos, sin, degrees, dist, hypot
from pathlib import Path
import numpy as np
from PIL import Image
from draw import Page, OUT, WS, BG, INK, MUTED, TRACK, ACCENT, S, paint, rgb, sha, require, font
import real667_grid as grids

ROOT = grids.ROOT
OLD, NEW = 198, 199
RED, VIOLET, GOLD, GREY, LINE = '#B1274B', '#67339A', '#AB511E', '#687B85', '#D2DEE2'
TEAL, SLATE, OBS, NA = '#006859', '#243D4B', '#5B5162', '#E5E8EE'
RAMP = ['#DE8959','#F5C28D','#FAEDC3','#C4E9D8','#60BDAF']
W, L, R = 2260, 76, 2184
CROP = (-323,-230,85)
PITCH = 11

def verified(recheck):
    files = {k:OUT/f'real667_{k}.json' for k in ('run','grid','path')}
    if recheck:
        import real667_path, real667_run
        for k,mod in [('grid',grids),('path',real667_path),('run',real667_run)]:
            data=mod.audit()
            files[k].write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    run,grid,path=[json.loads(f.read_text()) for f in files.values()]
    a,b=run['frames'][197:199]
    src=run['source']
    require(run['run']==grid['source']==path['run']==ROOT.name and
            src['verified_raw_payloads']==src['verified_poses']==run['totals']['same_stamp_acks']==667,
            'source audit mismatch')
    digests={}
    for d in (path['inputs'],grid['input_sha256'],run['input_sha256'][ROOT.name]):
        for k,v in d.items():
            if k not in digests:digests[k]=sha(ROOT/k)
            require(digests[k]==v,'input changed '+k)
    frames=run['frames']
    for r,t in zip(frames,path['rows'],strict=True):
        require(r['stamp_ns']==t['stamp_ns'] and r['frame']==t['frame'] and
                r['status']==t['status'] and dist([r['x'],r['y'],r['yaw']],t['pose'])<1.e-10,
                'frame mismatch')
    require(run['totals']['states']==dict(unsafe_ingress=639,verified=1,hybrid_budget=2,unsupported_pose=25)
            and run['totals']['valid_path_frames']==[198] and run['totals']['locked']==470 and
            run['windows']['body_complete']['ranges']==[[198,200],[455,458],[541,563]] and
            run['windows']['ingress']['ranges']==[[198,200],[456,458],[542,563]] and
            all(r['target']==path['goal'] for r in frames[197:]) and
            all(r['why']==['obstacle',[-273,-175]] for r in frames if r['status']=='unsupported_pose'),
            'windows changed')
    require(grid['snapshots']==[1,198,199,667] and grid['common']['shift_ij']==[-2,-2] and
            a['path_poses']==len(path['path'])==46 and a['body']==509 and b['body']==508 and
            a['ingress'] and b['ingress'] and b['path_poses']==b['global_path_poses']==0 and
            b['changes']=={'rechecked':1,'withdrawn':1} and b['why'] is None,'wire status')
    require(all(path['recorded'][k]['execution']=='idle' for k in ('nav198','nav199')) and
            path['recorded']['nav199']['stats']['hybrid_calls']==5,'execution or search')
    delta=dist((a['x'],a['y']),(b['x'],b['y']))
    closest=min((r['remaining_goal_m'],r['frame']) for r in frames[197:])
    require(closest[1]==198 and abs(delta-path['next_frame']['measured_displacement_m'])<1.e-12 and
            (b['stamp_ns']-a['stamp_ns'])==99247932,'pose alignment')
    body=path['body_cells_xy']
    readers=path['readers']
    failed=[r for r in readers if r['failed199']]
    require(len(set(tuple(c) for c in body))==2061 and len(readers)==116 and
            len({tuple(r['key']) for r in readers})==116 and len(failed)==30 and
            len({tuple(r['key'][:2]) for r in failed})==28 and
            Counter(r['key'][3] for r in failed)=={50:26,65:4} and
            Counter(r['key'][3] for r in readers)=={50:106,65:10} and
            path['failure_actions']==list(range(19,31)),'gate set')
    ref={tuple(v['cell']+[v['k'],round(v['threshold']*100)]):(v['before'],v['after'])
         for v in grid['withdrawal']['gates']}
    require(ref=={tuple(v['key']):(v['score198'],v['score199']) for v in failed},'failure set disagrees')
    examples=[next(r for r in failed if r['key']==key) for key in
              [[-297,-183,3,65],[-288,-180,2,65],[-279,-183,1,65]]]
    pivot=path['path'][18][:2]
    require(pivot==path['path'][19][:2]==path['path'][20][:2]==[-11.52,-7.68] and
            {tuple(r['key']) for r in failed if 19 in r['actions_1based']}==
            {tuple(r['key']) for r in examples[:2]},'pivot sources')
    samples=[]
    for n in (198,199):
        data,(x0,y0),meta=grids.load_grid(n)
        v=frames[n-1]
        require(meta['stamp_ns']==v['stamp_ns'] and meta['sha256']==v['grid_sha256'] and
                meta['nav']==path['recorded'][f'nav{n}'],'CDR mismatch')
        for i,(x,y) in enumerate(body):
            flags=[int(data[k][y-y0,x-x0]) for k in path['body_masks']['columns']]
            require(flags[:5]==[1,1,1,0,0] and flags==path['body_masks'][f'frame{n}'][i],'sweep flags')
        for q in readers:
            x,y,k,z=q['key']
            s=float(data[f's{k}'][y-y0,x-x0])
            require(data['valid'][y-y0,x-x0] and s==q[f'score{n}'] and
                    (s<z/100)==(n==199 and q['failed199']),'read point mismatch')
        x,y,m=CROP
        crop=np.s_[y-y0:y-y0+m,x-x0:x-x0+m]
        local={k:data[k][crop] for k in ('valid','ob','hard','fresh','s1')}
        require(not local['hard'].any() and local['valid'].shape==(m,m) and
                not np.any(local['valid']&local['ob']),'crop masks')
        samples.append(dict(frame=n,stamp_ns=v['stamp_ns'],t_s=v['t_s'],raw_scan=v['raw_scan_index'],
            measured_pose_m_rad=[v[k] for k in ['x','y','yaw']],remaining_m=v['remaining_goal_m'],
            local_poses=v['path_poses'],global_poses=v['global_path_poses'],status=v['status'],
            body=v['body'],missing=v['missing'],crop_valid=int(local['valid'].sum()),
            crop_ob=int(local['ob'].sum()),crop_unscored=int((~local['valid']&~local['ob']).sum()),
            fresh_sweep=sum(r[-1] for r in path['body_masks'][f'frame{n}']),
            source_sha256=meta['sha256']))
    report=dict(run=run['run'],source=src,inputs={f.name:sha(f) for f in files.values()},
            stamps=samples,elapsed_ms=(b['stamp_ns']-a['stamp_ns'])/1e6,
            delta_xy_m=[b['x']-a['x'],b['y']-a['y']],delta_m=delta,
            target=path['goal'],closest_after_lock_m_and_frame=closest,
            crop_lower_left_cell_and_width=CROP,cell_m=S,grid_centres_shift_cells=grid['common']['shift_ij'],
            snapshots=grid['snapshots'],observations=run['totals'],
            windows={k:run['windows'][k] for k in ('body_complete','ingress','verified','hybrid_budget','unsupported_pose','locked')},
            geometry=path['geometry'],pivot_xy_m=pivot,example_readers=examples,
            score_loss={k:v for k,v in path['next_frame'].items() if k!='first_failed_action'},
            failure_actions=path['failure_actions'],readers=readers,local_path_recomputed=path['path'],
            recorded_wire=path['recorded']['wire'],retained_interior_path=False,
            scope=['原始点云与 ENU 插值位姿来自第二包固定轨迹，未执行回放规划。',
                   '局部路径以当时实姿、接入和动作串展开，仅首尾、姿态数与长度有 Path 摘要。图中不假设全局中点朝向或路网边端点。',
                   '两图按世界整格对齐。方向底图只示 s1，读点复查用各自 k 与门槛。只在第 199 帧标记事后复核失分格。',
                   '第 199 帧撤销一条旧边，新搜索达到预算。回执未说明各候选失败原因。只保留 1、198、199、667 的原始 HT。'])
    return run,path,report

def note(p,x,y,t,size=23,c=INK,anchor='lm'):
    p.d.text((x,y),t,fill=c,font=font(size,'Bold'),anchor=anchor,stroke_width=4,stroke_fill=BG)

def goal(p,xy):
    x,y=xy
    for r,c in ((19,BG),(15,VIOLET),(7,BG)):
        p.d.polygon([(x,y-r),(x+r,y),(x,y+r),(x-r,y)],fill=c)

def line_dashes(p,pts,c,width=5,dash=14,blank=9):
    offset=0.
    for (x,y),(u,v) in zip(pts,pts[1:]):
        n=hypot(u-x,v-y)
        if n==0:continue
        at=0.
        while at<n-1.e-10:
            phase=offset%(dash+blank)
            on=phase<dash
            step=min(n-at,(dash if on else dash+blank)-phase)
            if step<1.e-8: step=min(n-at,1.e-5)
            if on:
                p.d.line((x+(u-x)*at/n,y+(v-y)*at/n,x+(u-x)*(at+step)/n,y+(v-y)*(at+step)/n),fill=c,width=width)
            at+=step
            offset+=step

def axis_map(p,left,top,n,path,rep):
    data,(x0,y0),meta=grids.load_grid(n)
    x,y,m=CROP
    sub=np.s_[y-y0:y-y0+m,x-x0:x-x0+m]
    mask=data['valid'][sub]
    raw=np.empty((m,m,3),np.uint8)
    raw[:]=rgb(NA)
    raw[data['ob'][sub]]=rgb(OBS)
    raw[mask]=paint(data['s1'][sub][mask],RAMP)
    size=m*PITCH
    p.im.paste(Image.fromarray(raw[::-1]).resize((size,size),getattr(Image,'Resampling',Image).NEAREST),(left,top))
    p.d.rectangle((left-1,top-1,left+size,top+size),outline='#8AA0AA',width=2)
    def pt(q):return (round(left+PITCH*(q[0]/S-x)+PITCH//2),round(top+PITCH*(y+m-1-q[1]/S)+PITCH//2))
    for k in np.arange(-12.5,-9.5,.5):
        xx=pt((k,0))[0]
        p.d.line((xx,top+size,xx,top+size+10),fill=MUTED,width=2)
        p.label(xx,top+size+32,f'{k:g}',22,MUTED,anchor='mm')
    for k in np.arange(-9,-5.5,.5):
        yy=pt((0,k))[1]
        p.d.line((left-9,yy,left,yy),fill=MUTED,width=2)
        p.label(left-17,yy,f'{k:g}',22,MUTED,anchor='rm')
    p.label(left+size-1,top+size+34,'x / m',22,MUTED,'Medium','rm')
    p.label(left-16,top-12,'y / m',22,MUTED,'Medium','rm')
    cells=set(map(tuple,path['body_cells_xy']))
    require(all(x<=i<x+m and y<=j<y+m for i,j in cells),'sweep outside crop')
    for i,j in cells:
        u,v=pt((i*S,j*S))
        for a,b in [(1,0),(0,1),(-1,0),(0,-1)]:
            if (i+a,j+b) in cells:continue
            dx,dy=5.5*a,-5.5*b
            p.d.line((u+dx+dy,v+dy-dx,u+dx-dy,v+dy+dx),fill=SLATE,width=2)
    route=[pt(q) for q in path['path']]
    if n==OLD:
        for c,w in [(BG,13),(TRACK,8)]:p.d.line(route,fill=c,width=w,joint='curve')
        for q in dict.fromkeys(route):p.dot(q,4,BG,TRACK,2)
    else:
        for c,w in [(BG,10),(GREY,6)]:line_dashes(p,route,c,w)
    v=rep['stamps'][n-OLD]
    px,py,t=v['measured_pose_m_rad']
    outline=[pt((px+i*cos(t)-j*sin(t),py+i*sin(t)+j*cos(t)))
             for i,j in ((.485,.37),(-.485,.37),(-.485,-.37),(.485,-.37),(.485,.37))]
    for c,w in [(BG,7),(INK,3)]:p.d.line(outline,fill=c,width=w,joint='curve')
    loc=pt((px,py))
    end=pt((px+.36*cos(t),py+.36*sin(t)))
    p.arrow(loc,end,BG,13,34)
    p.arrow(loc,end,INK,7,26)
    p.dot(loc,10,INK)
    note(p,loc[0]+42,loc[1]+22,'实姿',22)
    u,v=pt(rep['pivot_xy_m'])
    p.dot((u,v),12,BG,TRACK if n==OLD else SLATE,5)
    note(p,u-30,v+16,'车心转点',22,INK,'rm')
    gx,gy=pt(rep['target'])
    goal(p,(gx,gy))
    note(p,gx+29,gy-8,'锁定目标',22,VIOLET)
    note(p,gx+29,gy+25,'(−10.60, −6.72) m',20,VIOLET)
    if n==NEW:
        previous=pt(rep['stamps'][0]['measured_pose_m_rad'])
        a,b=previous
        p.d.line((a,b,a+60,b-35,a+99,b-35),fill=INK,width=2)
        p.dot(previous,8,BG,INK,3)
        note(p,a+108,b-37,'实移 8.34 cm',21,INK)
    if n==NEW:
        for j,r in enumerate(rep['example_readers'][:2]):
            a,b=pt(r['xy_m'])
            p.d.line((u,v-12,a,b),fill=SLATE,width=3)
        for i,j in sorted({tuple(q['key'][:2]) for q in path['readers'] if q['failed199']}):
            a,b=pt((i*S,j*S))
            p.d.rectangle((a-5,b-5,a+5,b+5),fill=RED,outline=BG,width=1)
        for q,letter,(dx,dy) in zip(rep['example_readers'],'ABC',[(-43,-40),(-26,-58),(60,66)]):
            a,b=pt(q['xy_m'])
            p.d.line((a,b,a+dx,b+dy),fill=RED,width=3)
            p.dot((a+dx,b+dy),21,RED)
            p.label(a+dx,b+dy-2,letter,23,BG,'Bold','mm')
    else:
        note(p,u-30,v-35,'第 19 个动作',22,TRACK,'rm')
    return pt

def margin_graph(p,path):
    p.label(L,1514,'旧路径的 116 项方向检查',31,INK,'Bold')
    p.label(L,1565,'每列是一项检查，按首次使用的动作排序。纵轴为方向评分减去各自门槛。',22,MUTED)
    x0,x1=157,1148
    yy=lambda v:round(1810-v*378)
    rows=sorted(path['readers'],key=lambda r:(min(r['actions_1based']),r['key']))
    for v in [.5,.25,0,-.25]:
        y=yy(v)
        p.rule(x0,y,x1,SLATE if not v else LINE,3 if not v else 2)
        p.label(x0-14,y,('0' if not v else f'{v:+.2f}'),21,MUTED,anchor='rm')
    for j,r in enumerate(rows):
        x=round(x0+(j+.5)*(x1-x0)/len(rows))
        a,b=[yy(r[k]-r['threshold']) for k in ('score198','score199')]
        c=RED if r['failed199'] else TEAL
        p.d.line((x,a,x,b),fill='#C493A1' if r['failed199'] else '#829BA6',width=2)
        p.dot((x,a),4,BG,TRACK,2)
        p.dot((x,b),4,c,c,1)
    for j in [1,20,40,60,80,100,116]:
        x=x0+(j-.5)*(x1-x0)/len(rows)
        p.label(x,1971,str(j),21,MUTED,anchor='mm')
    for x,col,txt in [(85,TRACK,'198 帧 · 全部通过'),(444,TEAL,'199 帧 · 86 项通过'),(830,RED,'199 帧 · 30 项低分')]:
        p.dot((x,2029),8,BG if col==TRACK else col,col,3)
        p.label(x+22,2029,txt,23,col,'Medium')

def render_pair(path,r):
    p=Page(W,2202)
    p.label(L,63,'667 帧仅一次发布有效路径，下一帧 30 项方向评分跌破门槛',45,INK,'Bold')
    p.label(R,67,'实录  16_38_58   /   01',24,ACCENT,'Bold','rm')
    p.label(L,131,'两次点云相隔 99.248 ms，实录车心移动 0.0834 m，距同一目标从 1.558 m 增至 1.623 m。固定轨迹回放未执行规划。',27,MUTED)
    p.rule(L,178,R)
    for idx,(left,v) in enumerate(zip((143,1230),r['stamps'])):
        n=v['frame']
        p.label(left,229,('第 198 帧    核准路径 2.165 m' if not idx else '第 199 帧    撤销 1 条边，新路径为空'),32,TRACK if not idx else RED,'Bold')
        p.label(left+935,229,f"{v['t_s']:.4f} s",25,MUTED,'Medium','rm')
        p.label(left,281,('局部路径 46 个姿态，蓝线按当帧动作串复算。' if not idx else '灰虚线只示上一帧计划，红格为复核时的 28 个低分位置。'),23,MUTED)
        axis_map(p,left,329,n,path,r)
        x,y,t=v['measured_pose_m_rad']
        p.label(left,1357,f"实姿 ({x:.3f}, {y:.3f}) m   ·   航向 {degrees(t):.2f}°   ·   车底支撑 {v['body']} / {v['body']} 格",23,INK,'Medium')
    p.label(L,1425,'底图  s1  ↗ 45°',24,INK,'Bold')
    grad=np.linspace(0,1,377)[None,:]
    p.im.paste(Image.fromarray(paint(grad,RAMP)).resize((377,22)),(321,1414))
    for i in [0,.5,1]:p.label(321+i*376,1452,f'{i:g}',18,MUTED,anchor='mm')
    p.key(755,1425,NA,'无有效分',22)
    p.key(952,1425,OBS,'当帧否决',22)
    p.d.rectangle((1164,1414,1203,1438),outline=SLATE,width=2)
    p.label(1216,1425,'阶梯线为旧路扫体边界',22,MUTED)
    p.arrow((1565,1426),(1611,1426),INK,5,16)
    p.label(1627,1425,'实姿与规划包络',22,MUTED)
    p.label(R,1425,'每格 4 cm，右 +x，上 +y',22,MUTED,anchor='rm')
    p.rule(L,1475,R)
    margin_graph(p,path)
    ox=1230
    p.label(ox,1514,'第 19 个动作在原地转向，读的是前缘格',30,INK,'Bold')
    p.label(ox,1565,'车心在 (−11.52, −7.68) m。A、B 是此时的两个失分读点。',22,MUTED)
    for x,text in [(ox,'读点'),(ox+100,'格心坐标 / m'),(ox+429,'方向'),(ox+555,'198 帧'),(ox+706,'199 帧'),(ox+865,'门槛')]:
        p.label(x,1631,text,22,MUTED,'Medium')
    for j,(letter,e) in enumerate(zip('ABC',r['example_readers'])):
        y=1703+j*67
        p.rule(ox,y-36,R,LINE)
        p.dot((ox+23,y),21,RED)
        p.label(ox+23,y-2,letter,23,BG,'Bold','mm')
        x1,y1=e['xy_m']
        for x,txt,c in [(100,f'({x1:.2f}, {y1:.2f})',INK),(429,'s'+str(e['key'][2]),INK),
                        (555,f"{e['score198']:.4f}",TRACK),(706,f"{e['score199']:.4f}",RED),(865,'0.65',INK)]:
            p.label(ox+x,y,txt,24,c,'Medium')
    p.label(ox,1902,'C 在动作 20、21 同时涉及转向 0.65 和平移 0.50 两个门槛。',22,MUTED)
    p.label(ox,1957,'旧动作 19–30 受影响。平移 26 / 106、转向 4 / 10 项低分。',23,RED,'Bold')
    p.label(ox,2017,'旧扫体 2,061 格在两帧均有实测支撑，116 项检查均有分。',23,INK,'Medium')
    p.rule(L,2072,R)
    p.label(L,2110,'回执记录第 199 帧调用 Hybrid A* 5 次，达到搜索预算。旧路径失分由两帧原始地图逐格复核，回执未记录每条新候选边的失败原因。',23,INK)
    p.label(L,2162,'来源   real_second_full.vX2DyW3E   ·   ENU / map   ·   原始路径仅留首尾、长度和姿态数。动作串用于恢复中间位置，未从后续帧补图。',22,MUTED)
    p.save('real667_compare')

STATUS={'unsafe_ingress':('#A3B3BE','接入拒绝'),'verified':(TRACK,'有效路径'),
        'hybrid_budget':(GOLD,'搜索预算耗尽'),'unsupported_pose':(VIOLET,'目标支撑不足')}

def trajectory(p,frames,report):
    p.label(L,232,'实录车心轨迹',32,INK,'Bold')
    p.label(L,288,'平面折线长 62.757 m，首尾直线距离 3.255 m。',23,MUTED)
    x0,yt,scale=148,349,39
    X=lambda x:round(x0+(x+16)*scale)
    Y=lambda y:round(yt+(1-y)*scale)
    pts=[(X(r['x']),Y(r['y'])) for r in frames]
    for x in range(-16,5,4):
        p.d.line((X(x),Y(1),X(x),Y(-24)),fill=LINE,width=2)
        p.label(X(x),Y(-24)+31,f'{x}',22,MUTED,anchor='mm')
    for y in range(-24,1,4):
        p.rule(X(-16),Y(y),X(4),LINE,2)
        p.label(X(-16)-14,Y(y),str(y),22,MUTED,anchor='rm')
    p.label(X(-16)-15,Y(1)-9,'y / m',21,MUTED,'Medium','rm')
    p.label(X(4)+43,Y(-24)+31,'x / m',21,MUTED,'Medium','lm')
    p.d.line(pts,fill=SLATE,width=6,joint='curve')
    for n in [84,242,335,421,502,594]:
        p.arrow(pts[n-6],pts[n],SLATE,5,18)
    for a,b in report['windows']['ingress']['ranges']:
        p.d.line(pts[a-1:b],fill=TEAL,width=12,joint='curve')
        for n in (a,b):p.dot(pts[n-1],6,TEAL,TEAL,1)
    for n,txt,dx,dy,col in [(1,'首帧',-66,-44,SLATE),(667,'末帧',-55,60,SLATE),
                            (198,'①  198–200',50,81,TRACK),(456,'②  456–458',10,79,TEAL),
                            (542,'③  542–563',-90,92,TEAL)]:
        x,y=pts[n-1]
        p.dot((x,y),11 if n!=198 else 14,col)
        p.d.line((x,y,x+dx,y+dy),fill=col,width=2)
        note(p,x+dx,y+dy,txt,24,col,'rm' if dx<0 else 'lm')
    pos=report['target']
    x,y=X(pos[0]),Y(pos[1])
    goal(p,(x,y))
    p.d.line((x-18,y-6,x-68,y-61),fill=VIOLET,width=2)
    note(p,x-75,y-66,'目标',23,VIOLET,'rm')
    p.rule(133,1380,190,SLATE,6)
    p.label(207,1380,'实录轨迹',23,MUTED)
    p.rule(394,1380,452,TEAL,10)
    p.label(465,1380,'通过接入',23,MUTED)
    p.dot((675,1380),12,TRACK)
    p.label(697,1380,'唯一有效路径帧',23,MUTED)

def trend(p,frames):
    p.label(1084,232,'全程 667 次同戳回执',32,INK,'Bold')
    p.label(1084,288,'横轴为有效帧序号。两条曲线的蓝色标记表示车底支撑完整。',23,MUTED)
    x0,x1=1166,2166
    X=lambda n:x0+(n-1)*(x1-x0)/666
    ticks=[1,100,200,300,400,500,600,667]
    for title,key,yp,high,step,col in [('累计实测面积 / m²','measured_m2',407,750,250,TEAL),
                                       ('车底未获支撑的格数 / 格','missing',817,500,125,GOLD)]:
        p.label(1084,yp-55,title,25,INK,'Bold')
        Y=lambda a:yp+272-(a/high)*272
        for i in range(0,high+1,step):
            y=Y(i)
            p.rule(x0,y,x1,LINE)
            p.label(x0-13,y,str(i),21,MUTED,anchor='rm')
        for q in ticks:
            p.d.line((X(q),yp,X(q),Y(0)),fill=LINE,width=1)
            p.label(X(q),Y(0)+31,str(q),20,MUTED,anchor='mm')
        pts=[(X(q['frame']),Y(q[key])) for q in frames]
        p.d.line(pts,fill=col,width=4,joint='curve')
        for a,b in ((198,200),(455,458),(541,563)):
            p.d.line(pts[a-1:b],fill=TRACK,width=8)
            p.dot(pts[a-1],7,TRACK)
        if key=='measured_m2':
            note(p,x1,yp-40,'末帧 697.1248 m²',23,TEAL,'rm')
            x,y=pts[197]
            note(p,x-6,y-35,'240.6352 m²',22,TRACK,'mm')
        else:
            for a,b,txt,dx in [(198,200,'①',22),(455,458,'②',-22),(541,563,'③',0)]:
                x=X((a+b)/2)
                p.d.line((x,Y(0)-7,x+dx,Y(0)-74),fill=TRACK,width=2)
                note(p,x+dx,Y(0)-92,txt,30,TRACK,'mm')
    p.label(1084,1202,'规划状态',25,INK,'Bold')
    p.label(R,1202,'共 1 帧发布有效路径',24,TRACK,'Bold','rm')
    for q in frames:
        x0q=round(X(q['frame']-.5))
        x1q=round(X(q['frame']+.5))-1
        p.d.rectangle((x0q,1243,x1q,1281),fill=STATUS[q['status']][0])
    for n in ticks:
        p.label(X(n),1308,str(n),20,MUTED,anchor='mm')
    for (key,(col,t)),x in zip(STATUS.items(),[1086,1327,1550,1884]):
        count=sum(r['status']==key for r in frames)
        p.key(x,1380,col,f'{t} {count}',21)

def strip(p,frames):
    p.label(L,1488,'三个短窗口逐帧展开',31,INK,'Bold')
    p.label(R,1488,'每格代表一帧   ·   前两行深绿为通过，浅灰为未通过',23,MUTED,'Medium','rm')
    lefts=[366,741,1152]
    for j,(a,b,step,label) in enumerate([(197,201,58,'①   19.700–19.899 s'),
                                        (454,459,55,'②   45.400–45.700 s'),
                                        (540,564,41,'③   54.000–56.200 s')]):
        left=lefts[j]
        p.label(left,1561,label,23,INK,'Bold')
        for n in range(a,b+1):
            x=left+(n-a)*step
            v=frames[n-1]
            if step>45 or n%2==0 or n in (541,563):
                p.label(x+(step-4)/2,1625,str(n),18,MUTED,anchor='mm')
            for k,c in enumerate((TEAL if v['body_complete'] else '#E1E7EB',
                                  TEAL if v['ingress'] else '#E1E7EB',STATUS[v['status']][0])):
                y=1652+60*k
                p.d.rectangle((x,y,x+step-5,y+42),fill=c)
                if k==2 and n==198:p.label(x+(step-5)/2,y+19,'✓',25,BG,'Bold','mm')
    for i,lab in enumerate(('车底支撑完整','接入通过','规划回执')):
        p.label(L,1672+i*60,lab,24,INK,'Medium')
    for i,(title,subtitle,col) in enumerate([
          ('①  198–200 帧均通过接入','仅第 198 帧有效。第 199、200 帧均耗尽搜索预算。',TRACK),
          ('②  455 帧、③  541 帧仅支撑完整','第 455 帧方向分 0.6436，未到 0.65。第 541 帧报障碍。',GOLD),
          ('后两窗其余 25 帧已接入','同一目标姿态均报格 (−273, −175) 障碍。',VIOLET)]):
        x=[L,777,1530][i]
        p.label(x,1886,title,25,col,'Bold')
        p.label(x,1943,subtitle,22,INK)
    p.label(L,2011,'第 198 帧起目标保持到末帧，实录车心距目标最近 1.558 m，未到达。后两窗没有留存完整 HT 地图，无法确定该格何时或为何被否决。',23,INK)

def render_run(run,report):
    p=Page(W,2210)
    p.label(L,63,'全程 30 帧车底支撑完整，28 帧可接入，仅 1 帧发布有效路径',44,INK,'Bold')
    p.label(R,67,'实录  16_38_58   /   02',24,ACCENT,'Bold','rm')
    p.label(L,131,'原包 674 次扫描，前 7 次缺少包围该时刻的 ENU 里程计。其余 667 次逐一核对点云与实姿，传感时间跨度 66.604 s。',26,MUTED)
    p.rule(L,178,R)
    trajectory(p,run['frames'],report)
    trend(p,run['frames'])
    p.rule(L,1436,R)
    strip(p,run['frames'])
    p.rule(L,2068,R)
    p.label(L,2113,'固定轨迹回放，无起点先验。面积取导航累计实测格数 × 0.0016 m²，未设覆盖率分母。窗口时间显示首末采样时刻，从首个有效扫描起算。',22,MUTED)
    p.label(L,2168,'来源   rosbag2_2026_09_01-16_38_58   ·   real_second_full.vX2DyW3E   ·   完整 HT 只留存第 1、198、199、667 帧。无控制执行或闭环到达证据。',22,MUTED)
    p.save('real667_windows')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--recheck',action='store_true')
    run,path,report=verified(parser.parse_args().recheck)
    render_pair(path,report)
    render_run(run,report)
    report['png_sha256']={f:sha(OUT/f) for f in ['real667_compare.png','real667_windows.png']}
    out=OUT/'real667_compare.json'
    out.write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(out)
