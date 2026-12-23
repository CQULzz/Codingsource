"""Fixed-input coordinate rotations. No model invocation, planning or execution.
Run after rotation_read.py. Recheck the full saved report and render signed
point-by-point comparisons. An earlier, mislabelled figure is archived as v1.
"""
import json
from math import dist
from draw import OUT,INK,MUTED,require
from indoor391_plot import Sheet
from frontier_plot import equal_xy_transform,check_xy_fit
from door_run import digest
from rotation_read import extract,crosscheck,put,NAME,S
JSON=OUT/(NAME+'.json')
PNG=OUT/(NAME+'.png')
SIZE=(2260,1660)
TEAL='#007466';PALE='#CBECE7';PEACH='#F8D6BD';BLUE='#205FA7';RED='#AD313E'
PLUM='#76459A';GRAY='#8EA4B0';DARK='#173A55';RULE='#CCDDE0'
L,R=74,2186
EX=[(71,'A',RED),(62,'B',PLUM)]
def text(p,x,y,s,sz=24,col=INK,wt='Regular',anchor='lm'):p.label(x,y,s,sz,col,wt,anchor)
def title(p,x,y,no,s):
    text(p,x,y,no,26,TEAL,'Bold');text(p,x+56,y,s,31,INK,'Bold')

def audit(r):
    # Check every caption involving a measurement against unrounded source values.
    require(r['gate_types']=={50:106,65:10} and len(r['path'])==46 and len(r['body'])==2061
        and abs(r['path_m']-2.16515)<.000005 and len(r['keys'])==116,'fixed route counts')
    verdict={}
    for v,row in r['times'].items():
        require(row['support_checked']==2061 and row['masks']['approved']['keys']==116
            and not row['original_motion_prior_cells'],'source support')
        verdict[v]=[]
        for j,a in enumerate(row['phases']):
            failed=[n for n,t in enumerate(r['keys']) if t['values'][v][j]<t['threshold']]
            require(a['degrees']==90*j and a['fail_zero_based_rows']==failed and
                a['rejected']==len(failed) and a['passed']==116-len(failed),'actual per-cell threshold')
            verdict[v].append(set(failed))
    require(verdict[198]==[set(),set(),{71},{62}] and list(map(len,verdict[199]))==[30,33,24,30]
        and len(set.intersection(*verdict[199]))==20 and len(set.union(*verdict[199][1:]))==35,'four choices')
    for j,step in enumerate(r['transitions']):
        require(set(step['passed_then_failed'])==verdict[199][j]-verdict[198][j]
            and set(step['failed_both'])==verdict[199][j]&verdict[198][j]
            and set(step['failed_then_passed'])==verdict[198][j]-verdict[199][j],'temporal comparison')
    require(verdict[199][3]&verdict[198][3]=={62} and verdict[198][2]-verdict[199][2]=={71}
        and r['times'][199]['changes']['withdrawn']==1 and r['times'][199]['nav_status']=='hybrid_budget'
        and r['times'][199]['path_poses']==0,'original v199 event')
    cells=[]
    for idx,name,_ in EX:
        t=r['keys'][idx];x,y,k,z=t['key'];i=t['actions_one_based'][0]
        require((k,z)==(1,50) and (x-t['centre'][0],y-t['centre'][1])==(9,9)
            and t['actions_one_based']==([30] if idx==71 else [27]) and r['word'][i-1]=='F'
            and t['world_m']==[x*S,y*S] and t['threshold']==.50,'s1 readers')
        for v in (198,199):
            require([a[2] for a in t['native_ijk'][v]]==[1,3,5,7],'native heads')
            for j,q in enumerate(t['values'][v]):
                yes=q>=t['threshold']
                require(yes==(idx not in verdict[v][j]) and (round(q,6)>=.5)==yes,'rounding hazard')
                cells.append(dict(id=idx,letter=name,frame=v,degrees=j*90,score=q,threshold=t['threshold'],
                    raw_channel=t['native_ijk'][v][j][2],passed=yes,printed=f'{q:.6f}',label='通过' if yes else '低分'))
    require([c['passed'] for c in cells if c['frame']==199]==[False,False,True,True]+[False]*4,'v199 A and B')
    return cells

def map_panel(p,r,layers):
    title(p,L,235,'01','v198 的计划与两处前缘读格')
    text(p,1010,235,'原图局部  ·  格距 4 cm',23,MUTED,'Medium','rm')
    # A whole number of cells. Bounds are outer edges; no cell crosses the frame.
    x0,x1,y0,y1=-307,-245,-227,-147
    xb=((x0-.5)*S,(x1+.5)*S);yb=((y0-.5)*S,(y1+.5)*S)
    xy,box,s=equal_xy_transform(xb,yb,132,318,890,1040)
    a,b,c,d=box
    pts=[q[:2] for q in r['path']]+[(x*S,y*S) for x,y in r['body']]+[q['world_m'] for q in r['keys']]
    fit=check_xy_fit(pts,xb,yb,box,xy,20)
    p.d.rectangle(box,fill='white')
    ax,ay=r['times'][198]['anchor'];valid=layers['v']&layers['ph']&~layers['ob']
    counts=dict(above=0,low=0,blank=0)
    for x in range(x0,x1+1):
        for y in range(y0,y1+1):
            i=120+ax-x;j=120+ay-y
            if not valid[i,j]:counts['blank']+=1;continue
            u,v=xy((x-.5)*S,(y+.5)*S);w,z=xy((x+.5)*S,(y-.5)*S)
            high=layers['s1'][i,j]>=.50;counts['above' if high else 'low']+=1
            p.d.rectangle((round(u),round(v),round(w)-1,round(z)-1),fill=PALE if high else PEACH)
    require(sum(counts.values())==(x1-x0+1)*(y1-y0+1),'crop denominator')
    for x in (-12,-11.5,-11,-10.5,-10):
        u=xy(x,0)[0];p.d.line((u,b,u,d),fill='#ABCBC9',width=1)
        text(p,u,d+24,f'{x:.1f}',21,MUTED,anchor='mm')
    for y in (-9,-8.5,-8,-7.5,-7,-6.5,-6):
        v=xy(0,y)[1];p.rule(a,v,c,'#ABCBC9',1)
        text(p,a-12,v,f'{y:.1f}',21,MUTED,anchor='rm')
    text(p,a-10,b-24,'Y / m',22,MUTED,'Medium','rm')
    text(p,c+20,d+24,'X / m',22,MUTED,'Medium')
    p.d.rectangle(box,outline=GRAY,width=2)
    body=set(r['body'])
    for x,y in sorted(body):
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            if (x+dx,y+dy) in body:continue
            endpoints=[xy((x+.5*dx+t*.5*dy)*S,(y+.5*dy-t*.5*dx)*S) for t in (-1,1)]
            p.d.line(endpoints,fill='#65788A',width=3)
    path=[xy(*q[:2]) for q in r['path']]
    p.d.line(path,fill='white',width=11,joint='curve');p.d.line(path,fill=BLUE,width=6,joint='curve')
    p.arrow(path[8],path[11],BLUE,5,18);p.arrow(path[14],path[16],BLUE,5,18)
    for k,cap,col in [(0,'实录起点',INK),(-1,'计划终点',BLUE)]:
        x,y=path[k];p.dot((x,y),10,col)
        if k==0:text(p,x+18,y+10,cap,23,col,'Bold')
        else:text(p,x-18,y-26,cap,23,col,'Bold','rm')
    # These are closed-cell references, not poses on a driven track. Keys A/B
    # and their centres are collinear, so do not join four points into a path.
    for idx,name,col in EX:
        key=r['keys'][idx];x,y=xy(*key['world_m']);u,v=xy(*[q*S for q in key['centre']])
        p.dot((u,v),9,'white',col,4);p.dot((x,y),11,col)
        p.d.line((x+11,y,x+45,y),fill=col,width=3)
        text(p,x+55,y,name+'  读格',23,col,'Bold')
        p.d.line((u-9,v,u-48,v),fill=col,width=3)
        text(p,u-57,v,name+'  车心格',22,col,'Bold','rm')
    text(p,L,1435,'原图东北向 s1',22,INK,'Bold')
    for x,col,cap in [(277,PALE,'≥ 0.50'),(439,PEACH,'< 0.50'),(615,'white','无分')]:
        p.d.rectangle((x,1424,x+23,1446),fill=col,outline=GRAY)
        text(p,x+35,1435,cap,22,INK)
    p.rule(751,1435,799,BLUE,6);text(p,813,1435,'原计划 2.16515 m',22,INK)
    p.rule(L,1486,L+45,'#65788A',3);text(p,L+59,1486,'车身扫过范围的外边界由计划复算。两帧 2,061 格均有实测支撑。',23,INK)
    text(p,L,1534,'实心点为读格，较对应空心车心格向 +X、+Y 各偏 0.36 m，斜距 0.509 m。',22,MUTED)
    return dict(box_px=box,bounds_m=[xb,yb],fit=fit,crop=counts,scale_px_per_m=s,offset_m=[.36,.36],
                reader_distance_m=dist((0,0),(.36,.36)))

def right(p,r,cells):
    x=1085
    title(p,x,235,'02','每个时刻都重读 v198 原路线的 116 项')
    text(p,x,295,'106 项平移以 0.50 为门槛，10 项转向以 0.65 为门槛。所有检查都有分。',24,MUTED)
    xs=[x+24,x+338,x+580,x+817,x+1028]
    p.d.rounded_rectangle((x,342,R,653),15,fill='#EFF5F7')
    for j,cap in enumerate(['输入旋转','v198 低分','v199 低分','新增跌破','恢复通过']):
        text(p,xs[j],382,cap,23,MUTED,'Medium','lm' if j==0 else 'rm')
    p.rule(x+22,412,R-22)
    for j,tr in enumerate(r['transitions']):
        y=447+55*j
        items=[f'{90*j}°'+('  原坐标' if j==0 else '')]
        for v in (198,199):items.append(f"{r['times'][v]['phases'][j]['rejected']} / 116")
        items.extend([str(len(tr['passed_then_failed'])),str(len(tr['failed_then_passed']))])
        for k,s in enumerate(items):
            col=INK if k not in (1,2) else (TEAL if s.startswith('0 ') else RED)
            text(p,xs[k],y,s,25,col,'Bold' if k<=2 else 'Medium','lm' if k==0 else 'rm')
    text(p,x,695,'末两列比较相同坐标下的两帧。270° 的 30 项低分中，B 在上一帧已经低分。',23,INK)
    title(p,x,771,'03','两个读格都朝东北，平移门槛为 0.50')
    text(p,x,825,'通道随输入一起转，回到原世界轴后按同一位置、同一物理方向比较。',24,MUTED)
    xs=[x+374,x+576,x+778,x+980]
    p.d.rounded_rectangle((x,865,R,1251),14,fill='#F1F6F7')
    text(p,x+23,908,'读格 / 时刻',23,MUTED,'Medium')
    for j,u in enumerate(xs):text(p,u,908,f'{90*j}°  ·  s{1+j*2}',23,MUTED,'Medium','mm')
    for row,(idx,name,col) in enumerate(EX):
        t=r['keys'][idx];gx,gy=t['world_m'];act=t['actions_one_based'][0]
        y=966+150*row
        p.rule(x+20,y-28,R-20)
        text(p,x+20,y,f'{name}   ({gx:.2f}, {gy:.2f}) m    ·    第 {act} 个动作    ·    读格编号 {idx}',22,col,'Bold')
        for m,v in enumerate((198,199)):
            yy=y+45+45*m
            text(p,x+24,yy,f'v{v}',23,INK,'Bold')
            for j,u in enumerate(xs):
                cell=next(c for c in cells if (c['id'],c['frame'],c['degrees'])==(idx,v,90*j))
                fg,bg=(TEAL,'#DAF1E9') if cell['passed'] else (RED,'#FCE6E3')
                p.d.rounded_rectangle((u-96,yy-18,u+96,yy+19),7,fill=bg)
                text(p,u,yy,cell['printed']+' '+cell['label'],20,fg,'Medium','mm')
    text(p,x,1296,'v199 的 A 在 180°、270° 通过，B 在四种坐标下均低分。',25,INK,'Bold')
    text(p,x,1350,'整条原路仍未通过。v199 有 20 项在四种坐标下始终低于门槛。',24,MUTED)
    p.rule(x,1391,R)
    text(p,x,1435,'原坐标回放',25,INK,'Bold')
    text(p,x+189,1435,f"两帧相隔 {r['stamp_delta_s']*1000:.2f} ms，实录定位相距 {r['poses_distance_m']:.5f} m。",24,INK)
    text(p,x,1486,'v199 原路有 30 项跌破门槛，撤销 1 条旧边。新实姿搜索返回 hybrid_budget。',23,INK)
    text(p,x,1534,'该帧没有新路径。坐标旋转是离线诊断，未用于原回放中的撤边或重搜。',23,MUTED)

def build():
    r,maps=extract();crosscheck(r)
    require(json.loads(JSON.read_bytes())==json.loads(json.dumps(r,allow_nan=False)),'stale signed source JSON')
    cells=audit(r);p=Sheet(*SIZE)
    text(p,L,67,'同一条计划，改变输入坐标后有两处读格跌破门槛',45,DARK,'Bold')
    text(p,R,67,'实车记录回放   /   v198 与 v199',26,TEAL,'Bold','rm')
    text(p,L,136,'每帧固定原始高度输入，绕整数图心无插值旋转。四种坐标对应同一车身姿态，每帧只有一个真实时刻。',27,MUTED)
    p.rule(L,182,R);layout=map_panel(p,r,maps[198]);right(p,r,cells)
    p.rule(L,1578,R)
    text(p,L,1615,'来源  ·  real86 原始 HT、里程、Path 和动作，rotation.6664aohq 原始模型输出。原计划未执行，无物理通过真值。',22,MUTED)
    text(p,R,1615,'逐格复核版  02',22,TEAL,'Medium','rm')
    p.save(NAME)
    put(OUT/(NAME+'_layout.json'),dict(revision=2,size=SIZE,map=layout,text_boxes_checked=len(p.labels),
        all_16_displayed_scores=cells,source_json=digest(JSON),png_sha256=digest(PNG),
        supersedes_png_sha256=digest(OUT/'rotation198_superseded_v1/rotation198.png')))
if __name__=='__main__':build()
