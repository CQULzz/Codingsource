"""Static, equal-scale Indoor391 plot from the sealed decision and receipt audit."""
from math import dist, sqrt, ceil, floor
from PIL import Image, ImageColor
import numpy as np
import sys,json
from draw import OUT, INK, MUTED, BG, font, require
from indoor391_plot import Sheet, header, BLUE, TEAL, PURPLE, AMBER, GRID, FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from indoor391_hubs_run import NAME,run,write,S,METHODS
from door_run import digest

UNKNOWN='#D4DFE8';DIRECT='#F2F6F2';VETO='#854558';PRIOR='#99632C';OLD='#97A9B9'
PLANNED='#73CDB9';PAID='#90C9EA';MISS='#A53913';HUB='#075F58';AUX='#792AA1'
X=(117,1149);W=936;H=576


def tag(p,x,y,text,c=INK,size=23):
    l,t,r,b=p.d.textbbox((x,y),text,font=font(size,'Bold'),anchor='mm')
    p.d.rounded_rectangle((l-8,t-5,r+8,b+6),6,fill=BG)
    p.label(x,y,text,size,c,'Bold','mm')


def dashes(p,pts,color,w=6):
    # Continuous dash phase across every short step. Never join the route's endpoints directly.
    phase=0.
    for a,b in zip(pts,pts[1:]):
        d=dist(a,b);h=0.
        while h<d-1e-7:
            take=min(d-h,(17 if phase<17 else 28)-phase)
            if phase<17:
                def at(s):return (a[0]+(b[0]-a[0])*s/d,a[1]+(b[1]-a[1])*s/d)
                p.d.line([at(h),at(h+take)],fill=color,width=w)
            h+=take;phase+=take
            if phase>=28-1e-8:phase=0.


def frame(p,q,j,top,second,checks):
    left=X[j];l,r,b,t=q['ht_bounds_cells']
    xb=((l-.5)*S,(r+.5)*S);yb=((b-.5)*S,(t+.5)*S)
    xy,box,s=equal_xy_transform(xb,yb,left,top,W,H)
    pts=[z[:2] for z in q['original_path']+q['actual']['poses']+q['full_grid']['poses']]
    pts+=[(x*S,y*S) for x,y in q['body']]
    checks.append(dict(phase='receipt' if second else 'dispatch',v=q['v'],box=box,bounds_m=[xb,yb],
        check=check_xy_fit(pts,xb,yb,box,xy,21)))
    a=np.array([list(line) for line in q['ht_rows']],np.uint8)
    require(a.shape==(t-b+1,r-l+1) and abs(s-150)<1e-6 and not (a==3).any(),'dimensions and visible prior')
    new=set(map(tuple,q['new_to_body']));absent=set(map(tuple,q['actual']['not_swept_previously_undriven']))
    for i,k in q['body']:
        require(a[t-k,i-l] in (1,4) and (a[t-k,i-l]==1)==((i,k) in new),'support colors')
        if (i,k) in new:a[t-k,i-l]=6 if second and (i,k) in absent else 5
        else:a[t-k,i-l]=7
    palette=(UNKNOWN,DIRECT,VETO,'#FBE1B8',DIRECT,PAID if second else PLANNED,MISS,OLD)
    rgb=np.array([ImageColor.getrgb(c) for c in palette],np.uint8)
    raster=Image.fromarray(rgb[a]).resize((W,H),getattr(Image,'Resampling',Image).NEAREST)
    p.im.paste(raster,(left,top))
    for k in range(ceil(xb[0]),floor(xb[1])+1):
        u=xy(k,0)[0]
        p.d.line((u,top+H,u,top+H+8),fill=FRAME,width=2)
        p.label(u,top+H+28,str(k),22,MUTED,anchor='mm')
    for k in range(ceil(yb[0]),floor(yb[1])+1):
        z=xy(0,k)[1];p.rule(left-7,z,left,FRAME,2)
        p.label(left-13,z,str(k).replace('-','−'),22,MUTED,anchor='rm')
    if j==0:
        arc=[]
        for i in range(H):
            y=yb[1]-(i+.5)/s;x=sqrt(9-y*y)
            if xb[0]<x<xb[1]:arc.append(xy(x,y))
        dashes(p,arc,PRIOR,4)
    p.d.rectangle(box,outline=FRAME,width=2)
    return xy


def markers(p,xy,q,second,j):
    route=q['actual']['poses'] if second else q['original_path']
    line=[xy(*z[:2]) for z in route];color=BLUE if second else INK
    p.d.line(line,fill=BG,width=14,joint='curve')
    p.d.line(line,fill=color,width=9,joint='curve')
    if second:
        full=[xy(*z[:2]) for z in q['full_grid']['poses']]
        dashes(p,full,BG,9);dashes(p,full,AUX,6)
    for k,h in enumerate(q['hubs']):
        u,x=xy(*h['xyyaw_m_rad'][:2])
        if second:
            dx,dy=([(0,-105),(0,-105),(0,-105)] if not j else [(59,-80),(93,-40),(-59,88)])[k]
            p.d.line((u,x,u+dx,x+dy),fill=BLUE,width=2)
            tag(p,u+dx,x+dy,'v'+str(h['first_pose_version']),BLUE,24)
            p.dot((u,x),10,BLUE,BG,3)
        else:
            p.dot((u,x),22,HUB,BG,4);p.label(u,x-1,str(k+1),24,BG,'Bold','mm')
    start,end=line[0],line[-1]
    p.dot(start,13,BG,color,5)
    u,x=end;p.d.polygon([(u-17,x),(u,x-17),(u+17,x),(u,x+17)],fill=AMBER,outline=BG,width=3)
    if not j and not second:
        tag(p,*xy(2.28,-.86),'先验圈内',PRIOR,22)
    if j and not second:
        tag(p,*xy(10.34,.50),'此窗全在先验圈外',PRIOR,22)
    if not second:
        tag(p,start[0]-12,start[1]-92,'段起点',INK)
        tag(p,end[0]+52,end[1]-78,'目标',AMBER)
    else:
        tag(p,start[0]-32,start[1]-79,'v'+str(q['v']),BLUE,23)
        tag(p,end[0]+52,end[1]-75,'v'+str(q['end_v'])+' 确认',AMBER,23)


def linekey(p,x,y,c,text,dash=False):
    if dash:dashes(p,[(x,y),(x+60,y)],c)
    else:p.rule(x,y,x+57,c,7)
    p.label(x+75,y,text,24,MUTED)


def draw(d):
    p=Sheet(2160,2668);checks=[];a,b=d['segments']
    require(all(q['original']['prior_only']==0 and q['actual']['grouped_by_original_path']['matches_entire_plan'] and
        q['actual']['grouped_by_original_path']['all_plan_only_in_turns'] and len(q['hubs'])==3 for q in (a,b)),'figure scope')
    header(p,'两段探索路线都经过了当时已测、尚未驶过的中间站',
        'Indoor391 闭环仿真   /   Scout 在同一轮探索中连续选点。上图看发令时的依据，下图用后续实体回读核对。','v31b    ·    单次记录',TEAL)
    p.label(75,250,'01   派发时，每段都用到 3 个未驶中间站',34,INK,'Bold')
    p.label(2085,250,'世界坐标 / m    ·    横轴 +x 向右，纵轴 +y 向上    ·    每格 4 cm',24,MUTED,anchor='rm')
    linekey(p,75,316,INK,'原始 Path')
    p.dot((356,316),15,HUB,BG,2);p.label(383,316,'未驶中间站',24,MUTED)
    for x,c,t in [(610,PLANNED,'计划扫体内已测未驶'),(945,OLD,'扫体内已驶'),(1190,DIRECT,'其他直测'),(1398,UNKNOWN,'无支撑'),(1578,VETO,'否决')]:
        p.key(x,316,c,t,24)
    linekey(p,1750,316,PRIOR,'先验边界',True)
    for j,q in enumerate((a,b)):
        x=X[j];v=q['v'];orig=q['original'];act=q['actual'];grid=q['full_grid']
        p.label(x,390,f'v{v}   ·   原计划 {orig["ticks"]} 拍',29,INK,'Bold')
        p.label(x+W,390,f'已测未驶 {orig["direct_undriven"]:,} / 扫体 {orig["body_cells"]:,} 格',25,TEAL,'Bold','rm')
        xy=frame(p,q,j,436,False,checks);markers(p,xy,q,False,j)
        p.label(x,1090,f'扫体内 {orig["direct_in_prior"]} 个直测格也在任务原点 3 m 先验内，单靠先验支撑的格数为 0。',24,MUTED)
        p.label(x,1145,f'过滤未驶中间站后无连接。目标距已驶格最近约 {q["nearest_m"]:.3f} m，超过 1.60 m。',25,INK,'Bold')
        p.label(x,1200,f'保留这些站，原路网最后一跳为 {q["final_hop_m"]:.3f} m。',24,MUTED)
    p.rule(75,1250,2085)
    p.label(75,1309,'02   车心逐站到达，完整格 A* 也有同目标路线',34,INK,'Bold')
    p.label(2085,1309,'底图仍为派发时的证据    ·    v 编号标出车心首次对齐各站姿态的时刻',24,MUTED,anchor='rm')
    linekey(p,75,1374,BLUE,'后续实际轨迹');linekey(p,420,1374,AUX,'完整格 A* 离线路线，未执行',True)
    p.key(982,1374,PAID,'原已测未驶格中，逐拍回读扫过的部分',24)
    p.key(1630,1374,MISS,'逐拍扫体未重合的边格',24)
    for j,q in enumerate((a,b)):
        x=X[j];v=q['v'];orig=q['original'];act=q['actual'];grid=q['full_grid']
        p.label(x,1446,f'v{v} → v{q["end_v"]}   ·   实走 {act["length_m"]:.3f} m',28,BLUE,'Bold')
        p.label(x+W,1446,f'实走 {orig["ticks"]} 拍   /   格 A* 预计 {grid["ticks"]} 拍',25,AUX,'Bold','rm')
        xy=frame(p,q,j,1493,True,checks);markers(p,xy,q,True,j)
        p.label(x,2148,f'实扫重合 {act["swept_previously_undriven"]:,} / {orig["direct_undriven"]:,} 格，差 {len(act["not_swept_previously_undriven"])} 格。原路径 {len(q["original_path"])} 个姿态全部按序对齐。',24,INK,'Bold')
    p.label(75,2206,'差格都在转动边缘。按原路点合并转动，实姿扫体与计划一致。拍数含 1 拍到达确认，每拍 0.1 s。紫线只画车心，交叉不表示姿态相同。',24,MUTED)
    p.rule(75,2254,2085)
    p.label(75,2310,'03   去掉未驶中间站，合格候选从 19 项减至 4 项',33,INK,'Bold')
    p.label(2085,2310,'v22、85、196、314    ·    排除启动页 v1    ·    28 个姿态，页内去重共 16 个位置',23,MUTED,anchor='rm')
    counts=d['counts']
    for i,(key,label,color) in enumerate(zip(METHODS,['原路网','仅已驶中间站','完整格 A*','直接 Hybrid'],[TEAL,AMBER,AUX,MUTED])):
        x=76+i*513;z=counts['qualified'][key];y=2381
        p.label(x,y,label,26,INK,'Bold')
        p.label(x+453,y,f'{z["poses"]} / 28',29,color,'Bold','rm')
        p.rule(x,y+43,x+453,GRID,13);p.rule(x,y+43,x+453*z['poses']/28,color,13)
    p.label(75,2483,'减少的 15 项中，11 项从段起点或任意已驶格到目标的直线距离都超过 1.60 m。其余 4 项只确认过滤后查不到连接。',25,INK)
    p.label(75,2540,'完整格 A* 覆盖原路网全部 19 项，另多 2 项。合格需通过运动与名义代价检查、含确认不超过 150 拍，且预测新增为正。',24,MUTED)
    p.label(75,2596,'只删除未驶中间站，目标和经过的地面不受此限制。四法预算不同，仅原路线有执行回读。本例不用于推断物理安全或全程探索效率。',23,MUTED)
    require(len(checks)==4 and len({round(z['check']['x_px_per_m'],7) for z in checks})==1,'cross-panel XY scales')
    p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(page=p.im.size,labels=len(p.labels),text_bounds_and_collisions='pass',
        maps=checks,sha256={NAME+ext:digest(OUT/(NAME+ext)) for ext in ('.png','.json')}))


if __name__=='__main__':
    draw(run() if '--recheck' in sys.argv else json.loads((OUT/(NAME+'.json')).read_bytes()))
