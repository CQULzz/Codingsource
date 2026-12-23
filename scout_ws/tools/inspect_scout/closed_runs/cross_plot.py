"""Draw both pages from the two checked JSONs. Equal-scale axes; all text bounds checked."""
import json, math, sys, hashlib
from pathlib import Path
from math import sin,cos,radians,degrees,dist
HERE=Path(__file__).resolve().parent
if HERE.name=='closed_runs': HERE=HERE.parents[2]/'evidence/visual/cross391_prep'
TOOLS=HERE.parents[2]/'tools/inspect_scout/closed_runs'
sys.path.insert(0,str(TOOLS))
import plot_common as P
P.W=2340; P.H=2010
W=P.W
ink='#102E43'; muted='#446278'; dim='#D8E3EA';sky='#EAF2F7';paper='#FFFFFF';teal='#006A65';rust='#B84612';blue='#1563A0'
violet='#704099';dark='#0F3146'; pale='#F2F6F8';prior='#EBF5EA';green='#668A65'
A,B,C,D=ks=['frontier_sparse','frontier_grid','rate_sparse','rate_grid']
names=dict(zip(ks,['前沿 · 稀疏','前沿 · 全格','沿途 · 稀疏','沿途 · 全格']))
cols=dict(zip(ks,['#304F9F','#9B3E8A','#007465','#BC5610']))
raw=(HERE/'cross_data.json').read_bytes(); a=json.loads(raw)['arms']
j=json.loads((HERE/'cross_join.json').read_text()); b=j['arms']
assert hashlib.sha256(raw).hexdigest()==j['raw_reader_result_sha256']
assert j['scored'] and j['four_sha256']=='60b5f4f571d6af42f9868f4c6ba22df0dc905eb96753575343dcdb28faa29eec'
layout={}
def signed(x,n=2):return f'{x:+.{n}f}'.replace('-','−')
def save(name):
    fn=HERE/(name+'.png')
    p.im.save(fn,compress_level=6)
    layout[name]=dict(size=p.im.size,checked_text_boxes=len(p.textboxes),xy_axes=axes,sha256=hashlib.sha256(fn.read_bytes()).hexdigest())
def begin(page,title,sub,height):
    global p,t,axes
    P.H=height
    axes=[]; p=P.Painter();t=p.txt
    p.rect((0,0,W,173),dark)
    t(66,38,'INDOOR 391     /     闭环仿真      ·      选点策略 × 求解器',26,'#A3D9D4',True)
    t(W-65,38,'CMU Indoor     /     01 号交叉组      ·      '+page+'  /  02',25,'#CEE1EA',False,'rm')
    t(65,96,title,49,paper,True)
    t(66,147,sub,24,'#E0EDF3')
def hd(x,y,number,s):
    p.rect((x,y-22,x+64,y+24),teal)
    t(x+32,y,number,25,paper,True,'mm')
    t(x+85,y,s,33,ink,True)
def dashed(points,c,w=5,on=15,off=9):
    carry=0
    for (u,v),(x,y) in zip(points,points[1:]):
        length=math.hypot(x-u,y-v)
        if length<1e-7:continue
        pos=0
        while pos<length-1e-8:
            div=on if carry<on else on+off
            end=min(length,pos+div-carry)
            if carry<on:p.line([(u+(x-u)*s/length,v+(y-v)*s/length) for s in (pos,end)],c,w)
            carry+=end-pos
            if abs(carry-on)<1e-7:carry=on
            if carry>=on+off-1e-7:carry=0
            pos=end
def toggle(key,pts,w=6):
    if key in (A,C):p.line(pts,cols[key],w)
    else:dashed(pts,cols[key],w,17,11)
def ring(x,y,r,color,w=3,fill=None):
    p.d.ellipse((x-r,y-r,x+r,y+r),fill=fill,outline=color,width=w)
def goal(x,y):
    p.line([(x-10,y-10),(x+10,y+10)],violet,4);p.line([(x-10,y+10),(x+10,y-10)],violet,4)
def arrow_dot(x,y,s,c=ink):
    p.dot(x,y,7,c);p.glyph(x,y,s,27,c,4,11)
def axes_box(name,x,y,box,s,xticks,yticks,task=False):
    x0,x1,y0,y1=box; w=(x1-x0)*s;h=(y1-y0)*s
    def f(u,v,*_):
        assert x0-1e-6<=u<=x1+1e-6 and y0-1e-6<=v<=y1+1e-6,(name,u,v,box)
        return x+(u-x0)*s,y+(y1-v)*s
    axes.append(dict(name=name,px_per_m=[s,s],world=box,bounds_px=[x,y,x+w,y+h]))
    assert x>1 and x+w<W-1 and y>1 and y+h<P.H-1 and abs(w/(x1-x0)-h/(y1-y0))<1e-8
    p.rect((x,y,x+w,y+h),paper,dim,2)
    if task:
        u,v=f(0,0); r=3*s; assert u-r>=x and u+r<=x+w and v-r>=y and v+r<=y+h
        p.d.ellipse((u-r,v-r,u+r,v+r),fill=prior,outline='#97AF93',width=3)
    for u in xticks:
        xx,_=f(u,y0);p.line([(xx,y+1),(xx,y+h-1)],'#B2C7D1' if u==0 else '#E2EAF0',2)
        t(xx,y+h+21,f'{u:g}'.replace('-','−'),20,muted,False,'mm')
    for v in yticks:
        _,yy=f(x0,v);p.line([(x+1,yy),(x+w-1,yy)],'#B2C7D1' if v==0 else '#E2EAF0',2)
        t(x-12,yy,f'{v:g}'.replace('-','−'),20,muted,False,'rm')
    return f
def status_line(k,x,y):
    m=b[k];de=a[k]['metrics']
    t(x,y,names[k],29,cols[k],True)
    t(x+187,y,f"实走 {m['distance_m']:.2f} m",24,ink,True)
    t(x+349,y,f"倒行 {m['reverse_m']:.2f} m",24,rust,True)
    if k in (C,D):
        t(x+560,y,f"到站 {m['outcomes']['reached']} 次     整车离圈 v{de['first_crossing_report']['whole_body']['version']}",24,muted)
def track(k,x,y):
    jx=k in (A,B); met=a[k]['metrics'];rs=a[k]['frames']
    box=(-3.8,5.6,-3.7,11.9) if jx else (-3.8,16.35,-3.6,3.6)
    f=axes_box(k,x,y,box,53,[-3,0,3] if jx else [-3,0,3,6,9,12,15],[-3,0,3,6,9] if jx else [-3,0,3],True)
    for r,n in zip(rs,rs[1:]):
        if r['source_kind'] not in ('forward','reverse'):continue
        c=blue if r['source_kind']=='forward' else rust
        p.line([f(*r['pose']),f(*n['pose'])],c,9)
        p.dot(*f(*n['pose']),4,c)
    for r in rs:
        if r['arrival']:ring(*f(*r['pose']),8,ink,3,paper)
    p.dot(*f(0,0),9,ink)
    u,v=f(*rs[-1]['pose']); g,h=f(*rs[-1]['target'])
    if jx:
        # For FG the actual 8 cm gap is only 4 px. Offset label leaders, never shift map points.
        p.line([(x+258,h-19),(g-17,h-19),(g,h)],violet,2)
        t(x+240,h-20,'末目标  Y 10.56',22,violet,True,'rm')
        p.line([(x+258,v+22),(u-28,v+22),(u,v)],ink,2)
        t(x+240,v+21,f"末姿  Y {rs[-1]['pose'][1]:.2f}",22,ink,True,'rm')
        t(x+29,y+234,'末段沿 +Y',25,ink,True)
        t(x+29,y+278,('车头朝 +Y，前进' if k==A else '车头朝 −Y，倒行'),24,blue if k==A else rust,True)
        t(x+29,y+324,('v331 起  2.40 m' if k==A else 'v345 起  1.84 m'),23,muted)
        t(x,y+890,f"到站 {b[k]['outcomes']['reached']} 次    ·    整车离圈 v{met['first_crossing_report']['whole_body']['version']}",25,muted)
        if k==A:goal(g,h);p.dot(u,v,5,ink);p.glyph(u,v,rs[-1]['pose'][2],14,ink,4,8)
        else:
            p.line([(g-10,h),(g+10,h)],violet,4)
            p.glyph(u,v,rs[-1]['pose'][2],29,ink,5,12)
            p.dot(u,v,3,ink)
    else:
        goal(g,h);arrow_dot(u,v,rs[-1]['pose'][2])
        t(g-24,h-1,'未到',21,violet,True,'rm')
        tx,ty=f(8.5,2.35)
        end=b[k]['decisions']['196']['actual_target']; m=b[k]['decisions']['196']['readback']
        t(tx,ty,f"v196 选定  ({end[0]:.2f}, −1.92) m",23,muted,True,'mm')
        t(tx,ty+37,f"到站朝向 {signed(degrees(end[2]),1)}°   ·   "+('前进' if k==C else '倒行')+f" {m['actual_distance_m' if k==C else 'actual_reverse_m']:.2f} m",23,blue if k==C else rust,True,'mm')
        z=f(*end)
        p.line([(tx+65,ty+65),(tx+65,ty+100),(z[0]-9,z[1]-17)],'#718D9E',2)
    return f
def caption_checks():
    for k in ks:
        frames=a[k]['frames'];assert len(frames)==391 and not frames[-1]['control']
        assert frames[0]['cells']==2382 and frames[0]['pose']==[0,0,0]
        assert b[k]['refusals']['total_intervals']==0 and b[k]['outcomes']['censored']==1
        assert b[k]['all_maps']['counts']['bootstrap_queries']==8
        assert all(abs(s['t_s']-(s['v']-1)/10)<1e-9 for s in frames)
    for k,v,heading,sign,metres in [(A,331,90,1,2.4),(B,345,-90,-1,1.84)]:
        end=a[k]['frames'][-1];target=end['target']; pose=end['pose']
        assert dist(target[:2],(2.88,10.56))<1e-8 and abs(degrees(target[2])-heading)<1e-8
        seg=a[k]['frames'][v-1:390];assert seg[0]['new_dispatch']
        assert abs(sum(u['control'][0] for u in seg)-sign*metres)<1e-8
        assert all(u['control'][0]*sign>0 for u in seg)
        if k==B:assert abs(dist(target[:2],pose[:2])-.08)<1e-8
    for k,v,total,rev in [(C,314,4.60,0),(D,305,4.25,4.16)]:
        z=b[k]['decisions']['196']['readback']
        assert z['arrival_v']==v and round(z['actual_distance_m'],2)==total and round(z['actual_reverse_m'],2)==rev
    assert abs(dist(a[C]['frames'][195]['target'][:2],a[D]['frames'][195]['target'][:2])-.04)<1e-8
    assert all(a[k]['frames'][85]['arrival'] for k in (A,B))
    for k,v in [(C,85),(D,79)]:
        assert a[k]['frames'][v-1]['arrival']
        assert all(dist(f['control'],(.04,0))<1e-8 for f in a[k]['frames'][21:25])
        assert b[k]['all_maps']['counts']['successor_offered']==24
    assert [b[k]['all_maps']['counts']['successor_proposal_pool'] for k in ks]==[0,0,89,126]
    for k in (A,B):
        r=b[k]['decisions']['22']['outcomes']
        assert len(r)==7 and all('budget' in t for t in r[:5]) and r[5:]==['verified']*2
    assert [p['first']['first_changed_control_source'] for p in j['pairs'].values()]==[42,26,27,26]
    assert all(math.hypot(*a[k]['frames'][v-1]['pose'][:2])<3 for k,v in zip(ks,[42,42,26,26]))
    assert [j['pairs'][s+' minus '+f]['delta']['integral_m2_s'] for s,f in [(C,A),(D,B)]]==[724.09408,699.39144]
    assert max(ks,key=lambda k:b[k]['integral_m2_s'])==C and max(ks,key=lambda k:b[k]['last_m2'])==D
def main_page():
    begin('01','沿途选点下，稀疏求解的实测面积积分最高，全格求解的末面积最大',
          '同一场景、同一起点、每组一次。每轮 39.0 仿真秒，共 391 帧观测与 390 个控制间隔。最后一帧只收图，四组都还在去往末站的途中。',2010)
    hd(63,223,'01','累计直接实测面积  /  m²')
    for i,k in enumerate(ks):
        x=593+200*i;toggle(k,[(x,225),(x+48,225)])
        t(x+60,223,names[k],22,cols[k],True)
    x0,x1,y0,y1=118,1343,285,679
    X=lambda s:x0+(x1-x0)*s/39
    Y=lambda m:y1-(y1-y0)*m/120
    for u in [0,5,10,15,20,25,30,35,39]:
        x=X(u);p.line([(x,y0),(x,y1)],dim,2);t(x,y1+28,str(u),22,muted,False,'mm')
    for v in range(0,121,20):
        y=Y(v);p.line([(x0,y),(x1,y)],dim,2);t(x0-17,y,str(v),22,muted,False,'rm')
    for k in ks:
        pts=[(X(f['t_s']),Y(f['area_m2'])) for f in a[k]['frames']]
        assert all(x0-.01<=x<=x1+.01 and y0<=y<=y1 for x,y in pts)
        toggle(k,pts,6)
    t(732,752,'任务时间 / s     ·     v1 为 0，v391 为 39.0',23,muted,False,'mm')
    sx=1418
    p.rect((sx,203,2276,769),sky)
    t(sx+30,244,'积分与终值的排序不同',31,ink,True)
    for x,lab in zip([sx+32,1850,2058,2240],['组合','积分 / m²·s','扣初值后','末值 / m²']):
        t(x,301,lab,23,muted,True,'lm' if x==sx+32 else 'rm')
    for i,k in enumerate(ks):
        y=353+i*58;m=b[k]
        if k in (C,D):
            cell=(1654,y-25,1862,y+28) if k==C else (2077,y-25,2252,y+28)
            p.rect(cell,'#C9E9E1' if k==C else '#FFE4C9')
        t(sx+32,y,names[k],26,cols[k],True)
        for x,n,fm in [(1850,'integral_m2_s',3),(2058,'since_start_integral_m2_s',3),(2240,'last_m2',4)]:
            t(x,y,f'{m[n]:.{fm}f}',28,ink,n=='integral_m2_s' and k==C or n=='last_m2' and k==D,'rm')
    p.line([(sx+30,572),(2245,572)],'#B0C9D6',2)
    t(sx+32,609,'全格减稀疏',25,ink,True)
    t(2043,609,'积分差 / m²·s',23,muted,True,'rm');t(2241,609,'末值差 / m²',23,muted,True,'rm')
    for i,(k,l) in enumerate([(B,A),(D,C)]):
        y=665+53*i; df=j['pairs'][k+' minus '+l]['delta']
        t(sx+32,y,['前沿选点','沿途信息率选点'][i],25,muted)
        t(2043,y,signed(df['integral_m2_s'],5),27,ink,True,'rm')
        t(2241,y,signed(df['last_m2'],4),27,ink,True,'rm')
    p.line([(64,801),(2276,801)],dim,2)
    hd(63,850,'02','四组车心实迹')
    p.line([(495,850),(549,850)],blue,8);t(566,849,'前进',24,ink)
    p.line([(660,850),(714,850)],rust,8);t(733,849,'倒行',24,ink)
    ring(850,850,8,ink,3,paper);t(872,849,'确认到站',24,ink)
    p.dot(1045,850,8,ink);t(1066,849,'起点',24,ink)
    p.glyph(1169,850,0,39,ink,4,12);t(1224,849,'末姿车头',24,ink)
    p.rect((1383,838,1410,863),prior,green,2);t(1425,849,'3 m 先验',24,ink)
    t(2270,849,'四图同尺度    ·    X 向右，Y 向上，单位 m',24,muted,True,'rm')
    for k,x,y in ((A,80,956),(B,653,956),(C,1210,956),(D,1210,1458)):
        status_line(k,x,y-49);track(k,x,y)
    p.line([(63,1894),(2276,1894)],dim,2)
    t(67,1931,'实测面积按 4 cm 世界格去重，排除先验与插补。初值均为 3.8112 m²，积分按 0.1 s 梯形累加。沿途选点相对前沿的积分增量为稀疏 +724.09408、全格 +699.39144 m²·s。',23,ink)
    t(67,1974,'紫色标记是未到的末目标。前沿全格距末站 8 cm。沿途两组 v196 起点不同，目标差 1 格。全格这段实走 4.25 m，含倒行 4.16 m 和前进 0.09 m。',23,muted)
    save('cross391')
def plan_panel(left,grid,sparse,v):
    front=grid==B
    pairs=j['pairs'][grid+' minus '+sparse]['first']
    vctl=pairs['first_changed_control_source']
    gp,sp=(b[k]['decisions'][str(v)] for k in (grid,sparse))
    target=gp['actual_target']
    assert gp['actual_target']==sp['actual_target'] and gp['chosen'][0]==sp['chosen'][0]
    assert len(gp['nominations'])==len(sp['nominations'])
    t(left,285,('前沿  /  v42' if front else '沿途信息率  /  v22'),30,ink,True)
    t(left+335,286,f"提名相同，共 {len(gp['nominations'])} 项    ·    参与排序 {len(sp['eligible'])} / {len(gp['eligible'])} 项（稀疏 / 全格）",24,muted)
    f=axes_box(('frontier' if front else 'rate')+'_issued_path',left+49,335,
               (.38,2.23,-.56,1.22) if front else (.48,3.27,-.56,1.22),202,
               [.5,1,1.5,2] if front else [1,1.5,2,2.5,3],[-.5,0,.5,1])
    offset=left+(460 if front else 649)
    for k in (sparse,grid):
        pa=a[k]['events'][str(v)]['path_xyyaw'];assert dist(pa[-1],target)<1e-7
        toggle(k,[f(*xy) for xy in pa],7)
    p.dot(*f(*gp['actual_pose']),8,ink)
    pos=f(*target);ring(*pos,10,ink,4,paper)
    p.glyph(*pos,target[2],36,ink,4,12)
    if front:
        t(*f(.65,-.23),'起姿',21,muted,True,'mm')
        p.line([f(.81,-.23),f(1.31,-.2)],muted,2)
        t(*f(1.48,1.01),'同终姿',21,ink,True,'mm')
    else:
        t(*f(.88,-.25),'起姿',21,muted,True,'mm')
        t(*f(2.38,1.03),'同终姿',21,ink,True,'mm')
        x,y=f(.96,0);ring(x,y,9,'#0B455D',3)
        p.line([(x,y-12),f(.96,.49)],muted,2)
        t(*f(1.23,.65),'v26 实控首异',21,muted,True,'mm')
    t(offset,349,f"目标  ({target[0]:.2f}, {target[1]:.2f}) m",27,ink,True)
    t(offset,393,f"朝向 {signed(degrees(target[2]),3)}°    ·    "+('倒挡到站' if front else '前进挡到站'),24,muted)
    for i,k in enumerate((sparse,grid)):
        y=454+i*104;g=b[k]['decisions'][str(v)]
        toggle(k,[(offset,y),(offset+52,y)],7)
        t(offset+67,y,('稀疏' if i==0 else '全格')+f"    {g['chosen'][3]} 拍  /  预测 {g['chosen'][4]} 格",25,cols[k],True)
        r=a[k]['frames'][vctl-1]; ds,turn=r['control']
        what=f'原地转 {signed(turn)} rad' if abs(turn)>1e-7 else f'前进 {ds*100:.0f} cm'
        t(offset+67,y+42,f'v{vctl}  {what}',25,ink,True)
    t(offset,664,'两组在 v86 到达，随后目标不同。' if front else '全格 v79 到，稀疏 v85 到。',23,muted)
    if front:
        t(left,766,'v22 前五问的预算标签已不同，后两问都通过。两组先签发相同路线。',24,muted)
    else:
        t(left,766,'前四拍都前进 4 cm。v23 内部历史已异，v26 原始输入仍同。',24,muted)
def mechanism():
    begin('02','同一目标也会发出不同控制，查询用时较少的组整轮未必更快',
      '原始签发路径取自同帧 Path。图中“拍数”和“预测格”属于签发时估算。实际车迹见第 1 页。每种组合仅一次，墙钟包含本轮不同的地图和工作量。',2096)
    hd(64,222,'01','同一选点策略下，路线与实控何时分开')
    t(2272,222,'实线为稀疏，虚线为全格    ·    箭头为目标朝向    ·    X 向右，Y 向上，单位 m',24,muted,False,'rm')
    plan_panel(79,B,A,42);plan_panel(1190,D,C,22)
    p.line([(1157,259),(1157,783)],dim,2)
    xvals=[82,503,695,878,1063,1240,1423,1600,1788,1978,2170]
    headers=['对照方式','共同状态至','提名异','查询异','菜单异','排序异','目标异','签发异','实控异','实姿异','实测异']
    p.rect((65,810,2274,864),dark)
    for i,(x,s) in enumerate(zip(xvals,headers)):t(x,836,s,23,paper,True,'lm' if i==0 else 'mm')
    for ix,(pk,desc) in enumerate(zip(j['pairs'].values(),['前沿，换求解器','沿途，换求解器','稀疏，换选点策略','全格，换选点策略'])):
        y=893+50*ix
        p.rect((65,y-25,2274,y+25),sky if ix%2==0 else paper)
        r=pk['first']
        t(82,y,desc,24,ink,True)
        fields=['common_input_through','first_pre_nomination','first_query_result','first_post_menu','first_ranked_ports','first_target','first_dispatch_fork','first_changed_control_source','first_pose','first_measured_count']
        for x,key in zip(xvals[1:],fields):
            t(x,y,'v'+str(r[key]),25,teal if key in ('first_dispatch_fork','first_changed_control_source') else ink,key in ('first_dispatch_fork','first_changed_control_source'),'mm')
    t(69,1104,'共同状态含历史。四对在首次实控分歧当帧仍有相同的 HT、里程和规划起姿。下一帧实姿和累计实测格数才不同。换选点策略时，提名与排序都会变。',24,muted)
    p.line([(64,1145),(2276,1145)],dim,2)
    hd(64,1197,'02','实际工作量与计时')
    t(2273,1197,'每组 391 页，含末图    ·    时间单位为秒    ·    各阶段存在包含关系，不能相加',25,muted,False,'rm')
    xs=[81,428,727,947,1213,1527,1886,2171]
    labels=['组合','通过 / 问数','查询层请求','展开次数','查询 CPU / 墙钟','维护 CPU / 墙钟','摄入至记录 CPU / 墙钟','整轮墙钟']
    p.rect((65,1244,2274,1302),dark)
    for i,(x,s) in enumerate(zip(xs,labels)):t(x,1272,s,23,paper,True,'lm' if i==0 else 'mm')
    for i,k in enumerate(ks):
        m=b[k];cost=m['all_maps'];cnt=cost['counts'];y=1336+59*i
        p.rect((65,y-29,2274,y+29),sky if i%2==0 else paper)
        t(xs[0],y,names[k],26,cols[k],True)
        def seconds(key):
            return ' / '.join(f"{cost['clocks'][key][q]/1e9:.3f}" for q in ('cpu_ns','wall_ns'))
        vals=[f"{cnt['verified']} / {cnt['queried']}",f"{cnt['query_requests']:,}",f"{cnt['expanded']:,}",
            seconds('queries'),seconds('refresh'),seconds('ingest_through_record'),f"{m['wall_s']:.3f}"]
        for n,(x,s) in enumerate(zip(xs[1:],vals)):
            if i>=2 and n in (3,6):
                if (i,n) in ((2,3),(3,6)):p.rect((x-(132 if n==3 else 88),y-23,x+(132 if n==3 else 88),y+25),'#C5E8DE')
            t(x,y,s,25,ink,n in (3,6),'mm')
    dq=(b[D]['all_maps']['clocks']['queries']['wall_ns']-b[C]['all_maps']['clocks']['queries']['wall_ns'])/1e9
    dw=b[C]['wall_s']-b[D]['wall_s']
    t(72,1589,f'沿途组中，稀疏累计查询少用 {dq:.3f} s，整轮记录却多用 {dw:.3f} s。全格比稀疏多倒行 {b[B]["reverse_m"]-b[A]["reverse_m"]:.3f} m（前沿）和 {b[D]["reverse_m"]-b[C]["reverse_m"]:.3f} m（沿途）。',27,teal,True)
    t(72,1640,'每组含 8 个启动证明。普通查询上限为每问 16,384 层请求、每页 200,000 展开。稀疏另有内部限额，全格在同页同根续搜。触及限额的候选仍未证实。',23,muted)
    t(72,1685,'查询和维护都包含在摄入至记录时段内。整轮墙钟采用各组记录的 elapsed_wall_s，包含仿真和等待，区别于宿主进程存活时间及 39 s 任务时间。',23,muted)
    p.line([(64,1728),(2276,1728)],dim,2)
    hd(64,1776,'03','只重排同一帧已获准的首段')
    t(2273,1776,'排除共同启动，影子选择未执行，无后续观测可归给它。',24,muted,False,'rm')
    for idx,(k,l,title,typ) in enumerate(((A,B,'前沿菜单改按沿途信息率','rate'),(C,D,'沿途菜单改按最少拍数','nearest_ticks'))):
        x=66+idx*1120
        p.rect((x,1822,x+1087,1981),sky)
        t(x+26,1855,title,27,ink,True)
        for i,key in enumerate((k,l)):
            u=b[key]['shadow'][typ];n=u['eligible'];y=1906+i*46
            t(x+26,y,('稀疏','全格')[i],24,cols[key],True)
            t(x+152,y,f"改站 {len(u['changed'])}/{n}      首控改变 {len(u['different_control'])}/{n}",25,ink,True)
            t(x+606,y,'改站帧   '+ '、'.join('v'+str(z) for z in u['changed']),22,muted)
    t(68,2021,'最少拍数排序未包含前沿区域提名。沿途稀疏和全格分别记录 89、126 个后继提案，各保留 24 项做诊断。四组后继查询、核验、派发均为 0。',24,ink)
    t(68,2066,'两次实控首次分叉时，车心均在起点 3 m 内。后续使用各自的真实输入，不能把累计倒行差或面积差全部归因于第一拍。单场仿真不作显著性或实车推断。',23,muted)
    save('cross391_mechanism')
if __name__=='__main__':
    caption_checks();main_page();mechanism()
    (HERE/'cross_layout.json').write_text(json.dumps(layout,indent=2,ensure_ascii=False)+'\n')
