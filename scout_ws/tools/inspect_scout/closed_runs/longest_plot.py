"""Equal-scale figures for the signed Tunnel longest extension. No route generation."""
import json,math
import plot_common as P
from plot_common import INK as ink,BLUE as blue,TEAL as teal,SUB as sub,DIM as dim
out=P.E/'visual/tunnel_longest'
src=out/'data.json'
assert P.digest(src)=='f14bb7f08c845f2e817e4d5d68afc68c5b6f36de060e911ac35fa88449883f04'
q=json.loads(src.read_bytes());f=q['frames'];e=q['events']
white='#FFFFFF';navy='#0E3046';orange='#AE420D';red='#BD431E';purple='#77449C'
sea='#DAECE6';clear='#F3F7F8';muted='#65808F';sky='#DDEAFB';amber='#F9E7CF';gray='#CEDAE1';green='#088970'
pal={0:white,1:sea,2:'#F4DCBC',3:'#AA8790'}
layout={}
def start(num,title,note,h=1890):
    global p,t,axes
    P.W=2300;P.H=h;p=P.Painter();t=p.txt;axes=[]
    p.rect((0,0,P.W,176),navy)
    t(65,35,'TUNNEL     /     120 秒闭环仿真     ·     最长可停近段',25,'#B9E4DC',True)
    t(2235,35,f'原始 HT、Path 和实体回读     /     {num}  /  2',23,'#D2E6EF',False,'rm')
    t(63,94,title,47,white,True)
    t(65,149,note,24,'#DEEAF3')
def save(name):
    fn=out/(name+'.png');p.im.save(fn);layout[name]=dict(sha256=P.digest(fn),size=p.im.size,labels=len(p.textboxes),axes=axes)
def title(x,y,num,label):
    p.rect((x,y-22,x+62,y+22),teal);t(x+31,y,num,24,white,True,'mm');t(x+82,y,label,32,ink,True)
def dot(a,r,c,fill=white,w=4):
    x,y=a;p.d.ellipse((x-r,y-r,x+r,y+r),fill=fill,outline=c,width=w)
def box(x,y,c,s):
    p.rect((x,y-11,x+23,y+11),c,'#95ABB5',1);t(x+35,y,s,23,sub)
def seg(x,y,c,s,dash=False):
    if dash:
        for u in (0,21):p.line([(x+u,y),(x+u+13,y)],c,6)
    else:p.line([(x,y),(x+36,y)],c,7)
    t(x+49,y,s,23,sub)
def dash(a,b,c,width=3,on=12,off=8):
    length=math.dist(a,b)
    if not length:return
    def at(z):return tuple(u+(v-u)*z/length for u,v in zip(a,b))
    for r in range(0,math.ceil(length),on+off):p.line([at(r),at(min(r+on,length))],c,width)
def trail(points,c,width=5,period=19):
    acc=0
    for a,b in zip(points,points[1:]):
        L=math.dist(a,b)
        if L<1e-6:continue
        for t0 in range(math.ceil(L)):
            if (acc+t0)%period<period*.62:
                def at(z):return tuple(x+(y-x)*z/L for x,y in zip(a,b))
                p.line([at(t0),at(min(t0+1,L))],c,width)
        acc+=L
def axis(v,x,y,bounds,sc,xx,yy,name,grid=False):
    a,b,c,d=bounds;w=(b-a+1)*sc;h=(d-c+1)*sc
    assert sc>0 and 0<x<x+w<P.W and 0<y<y+h<P.H
    axes.append(dict(label=name,source=v,grid_extents=bounds,px_m=[sc*25,sc*25],bounds=[x,y,x+w,y+h]))
    def pt(i,j):
        assert a-.501<=i<=b+.501 and c-.501<=j<=d+.501,(name,i,j,bounds)
        return (x+(i-a+.5)*sc,y+(d-j+.5)*sc)
    def cell(i,j,ii=None,jj=None):
        if ii is None:ii=i
        if jj is None:jj=j
        return (*pt(i-.5,jj+.5),*pt(ii+.5,j-.5))
    p.rect((x,y,x+w,y+h),white)
    for j,l,r,k in q['world_maps'][str(v)]['runs']:
        if c<=j<=d and r>=a and l<=b:
            left,top,right,bot=cell(max(a,l),j,min(b,r),j)
            p.rect((left,top,right-1,bot-1),pal[k])
    if grid:
        for i in range(a,b+1):p.line([pt(i-.5,c-.5),pt(i-.5,d+.5)],'#C0D5D5',1)
        for j in range(c,d+1):p.line([pt(a-.5,j-.5),pt(b+.5,j-.5)],'#C0D5D5',1)
    for i in xx:
        u=pt(i,c)[0];p.line([(u,y),(u,y+h)],'#B0C7CF',1)
        text=f'{i*.04:.2f}'.rstrip('0').rstrip('.').replace('-','−')
        t(u,y+h+22,text,21,sub,False,'mm')
    for j in yy:
        vv=pt(a,j)[1];p.line([(x,vv),(x+w,vv)],'#AEC5CD',1)
        text=f'{j*.04:.2f}'.rstrip('0').rstrip('.').replace('-','−')
        t(x-11,vv,text,21,sub,False,'rm')
    p.rect((x,y,x+w,y+h),None,'#93AEBB',2)
    return pt,cell
def track(pt,path,c,width):
    coords=[pt(x/.04,y/.04) for x,y,*_ in path]
    p.line(coords,c,width)
    for a in coords:p.dot(*a,width*.4,c)
def car(pt,x,y,c,fill=None,w=4):
    p.rect((*pt(x-12.125,y+9.25),*pt(x+12.125,y-9.25)),fill,c,w)
def tag(pt,x,y,s,c=ink,sz=22):
    p.flag(*pt(x,y),s,c,sz)
def figure1():
    start(1,'v516 只差 4 厘米，为什么先把停车点收回一格？',
          '同一输入下，历史 guarded 轮拒发。最长可停段从原余路中核准 107 拍倒行，到第 108 拍时，车尾扫体会多覆盖一列缺支撑格。',1890)
    title(64,231,'01','当帧核准的近段')
    title(1310,231,'02','车尾相差一格，车头读点在另一端')
    box(65,298,sea,'直接支撑');box(259,298,pal[2],'历史实测失支撑');box(546,298,pal[3],'否决')
    seg(694,298,blue,'当帧 Path');seg(937,298,orange,'第 108 拍未获准',True)
    t(1310,298,'同一 v516 裁窗放大，每格 4 cm。细网格为世界格边界。',23,sub)
    pt,cell=axis(516,130,349,(-238,-78,-60,12),7,[-225,-200,-175,-150,-125,-100],[-50,-25,0],'v516 full')
    p.rect(cell(-225,-33,-94,-15),None,blue,4)
    track(pt,e['516']['path'],blue,8)
    p.glyph(*pt(-164,-24),0,111,blue,7,16)
    car(pt,-213,-24,navy,white,4);p.glyph(*pt(-213,-24),math.pi,64,navy,6,16)
    dot(pt(-213,-24),7,navy,navy)
    for j in range(-33,-14):p.rect(cell(-93,j),red,white,1)
    dot(pt(-106,-24),9,blue)
    p.line([pt(-213,-34),pt(-213,-40)],navy,3)
    tag(pt,-211,-44,'实姿  −8.52 m',ink,22)
    tag(pt,-157,-10,'倒行向 +X  ·  107 × 4 cm = 4.28 m',blue)
    tag(pt,-211,-10,'车头朝 −X',navy)
    tag(pt,-151,-43,'蓝框为连续扫体',blue)
    p.line([pt(-106,-26),pt(-106,-40)],blue,3)
    tag(pt,-106,-44,'可停  −4.24 m',blue)
    p.line([pt(-93,-14),pt(-93,-6)],red,3)
    tag(pt,-96,-2,'重入 19 格',red)
    t(130,917,'XY 等比例 · m      车心 Y = −0.96 m。蓝框按 0.97 × 0.74 m 规划外廓取闭格。',22,sub)
    r,cell2=axis(516,1394,349,(-125,-87,-36,-12),20,[-120,-110,-100,-90],[-35,-30,-25,-20,-15],'v516 rear',True)
    for j in range(-33,-14):p.rect(cell2(-93,j),red,white,1)
    car(r,-106,-24,blue,None,5)
    rect=[r(-105+u,-24+w) for u,w in [(-12.125,-9.25),(12.125,-9.25),(12.125,9.25),(-12.125,9.25),(-12.125,-9.25)]]
    for a,b in zip(rect,rect[1:]):dash(a,b,orange,4,12,8)
    dot(r(-118,-24),7,purple,purple);dot(r(-106,-24),8,blue);dot(r(-105,-24),7,orange)
    p.glyph(*r(-107,-24),math.pi,139,ink,5,14)
    tag(r,-108,-18,'车头朝左    /    车尾向右',ink,23)
    tag(r,-112,-28,'s4 读点',purple,21)
    p.line([r(-118,-24.6),r(-116,-27.4)],purple,3)
    tag(r,-105,-31,'蓝框 107 拍  ·  橙框 108 拍',ink,21)
    tag(r,-104,-21,'车心',ink,20)
    t(1394,917,'实框车心 X = −4.24 m，虚框 X = −4.20 m。红列 X = −3.72 m。',22,sub)
    p.rect((65,960,2235,1115),clear)
    for x,head,info,c in [(89,'107 拍通过   ·   2,508 格','全为直接支撑，原图同姿逆行检查也通过。',teal),
                           (823,'再走 1 拍   ·   2,527 格','新增的 19 个扫体格均失去支撑。',orange),
                           (1541,'平移方向检查   ·   s4','原余路 109 项，最低 0.999905，门槛 0.50。',purple)]:
        t(x,1005,head,28,c,True);t(x,1065,info,23,sub)
    title(65,1172,'03','同一列格子如何重新获得支撑')
    t(2235,1172,'世界格 x = −93，y = −33 至 −15     /     每排按 y 递增列出 19 格',24,sub,False,'rm')
    bx=475;bw=47
    for k in [-33,-30,-25,-20,-15]:
        t(bx+(k+33+.5)*bw,1230,str(k).replace('-','−'),20,sub,False,'mm')
    for j,(v,label,desc) in enumerate([(330,'上次在窗实测','19 格早已计入累计实测。'),(515,'仍在图窗外','本拍没有读数，保留此前的直接支撑。'),(516,'从右边界重入','19 格当时均未测到，也没有否决标记。'),(517,'倒行 4 cm 后','这一列仍未重获支撑。'),(518,'倒行 8 cm 后','中间 15 格在本扫重新测到。'),(519,'倒行 12 cm 后','两端各补 2 格，累计 19 格恢复。')]):
        y=1273+j*61
        t(80,y,'v'+str(v),25,ink,True);t(202,y,label,24,sub)
        for i,row in enumerate(q['sample'][str(v)]['gap']):
            m=row['masks'];x=bx+i*bw
            col=gray if m is None else (green if m['fresh'] and v>=518 else '#6BBBB0' if row['direct'] else '#E88D65')
            p.rect((x+1,y-20,x+bw-3,y+20),col)
            if m is None:p.line([(x+10,y+10),(x+bw-12,y-10)],white,3)
            if m and m['fresh'] and v>=518:t(x+bw/2,y,'+',21,white,True,'mm')
        t(1420,y,desc,25,ink if v!=519 else teal,v==519)
    p.rect((65,1634,2235,1740),navy)
    t(88,1687,'v519 扩回原端',30,'#A6E6D4',True)
    t(388,1687,'已倒行 3 拍，余下 105 拍和终停重新获准。这 19 格并未扩大实测面积。',29,white,True)
    t(66,1790,'当帧可停不等于实际停车。v623 经过 −4.24 m，没有停。v624 抵达 −4.20 m，随后付出一拍静止，v625 确认。',24,ink)
    t(66,1842,'红列是车尾需要的支撑格，紫点是车头方向读格。v519 红列本身仍无可读方向分。逆行仅做当图复核，没有执行。',23,sub)
    save('boundary')
def supplement():
    base=P.E/'exploration/longest_results_01'
    def read(name,h):
        assert P.digest(base/name)==h
        return json.loads((base/name).read_bytes())
    g=read('geometry.json','18612fdcb789b5f74a9ed1454cd6f73b95b73bb9d3c4022b87e0b5662b799032')
    b=read('tail_recheck_01/result.json','eca1f3e50cec647759c471f1060f0ecf34f945a420a0d02a46c7d21aa9b97a37')
    assert g['accepted']==b['approval']==q['approval']
    checks=[(a['v'],a['tail']) for a in g['pages']]+[(a['v'],a['remote_recheck']) for a in g['closures']]
    assert len(checks)==len(q['remote_rechecks'])==110
    for (v,a),(source,ok,why,key) in zip(checks,q['remote_rechecks']):
        assert (v,a['native'],a['native_reason'])==(source,ok,why)
        assert not a['strict'] and a['ticks']==186
        if ok: assert 28<=a['prior_checks']<=31
    r=b['pages'][-1]
    assert r['source']==685 and r['review']==e['685']['tail_review'] and r['actual_control']==f[684]['action']
    assert r['strict_forward']['ok'] and r['strict_return']['ok'] and not r['both_head_and_return_within_remaining']
    assert (r['strict_forward']['support'],r['strict_forward']['gates'],r['strict_forward']['ticks'])==(2264,128,90)
    gap=[x['xy'] for x in r['exception_cells'] if not x['now']['supported']]
    assert gap==[[75,i] for i in range(2,8)]
    for i,j in gap:
        assert any(row==j and l<=i<=h and k==2 for row,l,h,k in q['world_maps']['685']['runs'])
    first=r['tail']['first'];assert first['key']==e['685']['gate_events'][0]['key']
    assert first['at'][:2]==q['relay']['625']['unsent_grid'][first['index']]
    assert abs(math.dist(f[684]['pose'][:2],[.04*i for i in first['key']])-4.92)<1e-9
    assert r['tail']['gate_reasons']['no_score']==9
def figure2():
    supplement()
    old,now=q['reference'],q['new']
    path=e['625']['path'];tail=q['relay']['625']['unsent_grid']
    assert len(path)==133 and tail[0]==[16,4] and tail[-1]==[108,11]
    assert all(math.dist(a['pose'][:2],b[:2])<1e-8 for a,b in zip(f[624:685],path[:61]))
    assert all(not x['path_count'] and x['action']==[0.,0.] for x in f[684:1200])
    assert all(a['readback']=='stopped' for a in f[685:])
    assert q['additions']==[[606,-3,57,True],[681,-41,95,True]]
    assert q['sample']['685']['K']['last_me']==146 and e['685']['gate_events'][0]['atom']==39
    assert len(q['remote_rechecks'])==110 and sum(r[1] for r in q['remote_rechecks'])==62
    assert e['625']['planned_prior']==69 and e['625']['prior_gates']==9
    start(2,'多倒行 6.72 米，累计实测只增加 2 格',
          '同一隧道各跑一次。新轮抵达原近端并再次出发，随后因另一条未签发的尾段失效而停下，最后 51.6 个仿真秒没有移动。',2110)
    title(65,231,'01','从 v516 起，车实际走到了哪里？')
    title(1675,231,'02','两次撤销，原因不同')
    seg(68,298,teal,'恢复实走 4.32 m');seg(345,298,blue,'新中继实走 2.40 m')
    seg(665,298,purple,'v625 路径未走部分',True);seg(989,298,muted,'未签尾段 · 动作还原',True)
    box(1328,298,sea,'直接支撑')
    pt,cell=axis(685,135,350,(-245,125,-81,105),4,[-225,-175,-125,-75,-25,25,75,100],[-75,-50,-25,0,25,50,75,100],'v685')
    # The prior boundary is a reference circle, never a fill for unobserved cells.
    prior='#997637'
    cx,cy=pt(0,0)
    p.d.ellipse((cx-300,cy-300,cx+300,cy+300),outline=prior,width=3)
    p.line([pt(0,-2.5),pt(0,2.5)],prior,3);p.line([pt(-2.5,0),pt(2.5,0)],prior,3)
    tag(pt,25,-62,'半径 3 m 先验边界',prior,21)
    # Draw the archived issue first and overlay the independently matched entity samples.
    trail([pt(x/.04,y/.04) for x,y,_ in path[60:]],purple,7)
    trail([pt(*pair) for pair in tail],muted,6,16)
    track(pt,[x['pose'] for x in f[515:625]],teal,11)
    track(pt,[x['pose'] for x in f[624:685]],blue,11)
    for x,c in [(-213,navy),(-105,teal),(-45,blue)]:dot(pt(x,-24),10,c,white,5)
    p.glyph(*pt(-173,-24),0,104,teal,8,21)
    p.glyph(*pt(-96,-24),0,78,blue,8,21)
    car(pt,-45,-24,navy,None,4)
    p.glyph(*pt(-45,-24),math.pi,42,navy,5,16)
    p.line([pt(-45,-14),pt(-45,5)],navy,3)
    tag(pt,-47,10,'车头朝左',navy,21)
    tag(pt,-157,-10,'倒行向 +X',teal,23)
    for x,txt,c,j in [(-213,'v516  旧轮停在这里',navy,-43),(-105,'v625  恢复到站',teal,-43),(-45,'v685  新轮停在这里',blue,-53)]:
        p.line([pt(x,-35 if x==-45 else -27),pt(x,j+5)],c,3)
        tag(pt,x,j,txt,c,21)
    dot(pt(16,4),10,purple);p.line([pt(16,7),pt(16,28)],purple,3)
    tag(pt,16,33,'新切点未到',purple,21)
    dot(pt(108,11),9,muted);p.line([pt(108,14),pt(108,27)],muted,3)
    tag(pt,97,32,'未签远端',sub,21)
    p.rect(cell(75,2,75,7),red)
    dot(pt(75,3),13,red,None,4);p.line([pt(75,-1),pt(75,-16)],red,3)
    tag(pt,77,-22,'远段首拒格 · 距车心 4.92 m',red,20)
    tag(pt,77,-32,'(3.00, 0.12) m',red,20)
    for v,i,j,_ in q['additions']:
        p.rect(cell(i,j),teal);dot(pt(i,j),13,teal,None,4)
        p.line([pt(i-4,j),pt(i-13,j)],teal,3)
        tag(pt,i-37,j,f'v{v}  新增 1 格',teal,22)
    tag(pt,-174,73,'v685 累积底图  /  XY 等比例 · m',ink,24)
    tag(pt,-174,59,'两处新增格均用圆圈放大标记',sub,21)
    box(137,1170,pal[2],'曾实测，现缺支撑');box(472,1170,pal[3],'否决');box(640,1170,white,'无证据')
    t(858,1170,'实线为逐拍车心回读，虚线来自 v625 的第 9 次决策。',23,sub)
    for y,head,c,lines in [
        (302,'v516  ·  第 8 次决策撤销',orange,[
            '原近段失去支撑，远段也有未知格。',
            '旧轮拒发，新轮获准缩短后倒行。',
            '本拍控制首异，v517 实姿与观测首异。']),
        (516,'v519  ·  可再走到原切点',teal,[
            '19 格全部重测。v624 到位，静止一拍，',
            'v625 确认恢复抵达。原决策仍失效。']),
        (683,'v625  ·  另签第 9 次决策',blue,[
            '新近段 5.675 m，实际倒行 60 拍。',
            '计划含 69 格先验及 9 个先验方向检查。',
            '自 v516 起，实发动作未用先验支撑。']),
        (892,'v685  ·  近段仍通过，远段失效',red,[
            '近段余 90 拍，可停且通过当图逆向核验。',
            '尾段 6 格重入窗后缺支撑，另有 9 门缺分。',
            '首拒格 (75, 3) 上次实测在 v146。',
            '预算内未选出正收益替代，路径清空。',
            'v686 至 v1201 共 516 拍回读均静止。'])]:
        t(1675,y,head,27,c,True)
        for j,line in enumerate(lines):t(1675,y+51+j*42,line,23,ink)
    p.line([(65,1214),(2235,1214)],dim,2)
    title(65,1270,'03','第 8 次决策的旧远段，仅在允许先验时有 62 版通过，始终未签发')
    t(2235,1270,'仅从原切点重验 · 共 110 版',23,sub,False,'rm')
    t(65,1331,'现场按当时地图，从原切点 (−4.20, −0.96) m 复核旧尾段 186 拍。到达时已再次失效。另按直接支撑和方向实分复核，110 版均未通过。',25,ink)
    scale=2170/110
    colors={'unknown':orange,'no_score':'#815273',None:teal,'latched_low':'#8B4043'}
    for a,b,why in q['review_runs']:
        x=65+(a-516)*scale;w=(b+1-a)*scale
        p.rect((x,1378,x+w-2,1440),colors[why])
        t(x+w/2,1408,{None:'通过复核，未签发','unknown':'支撑未知','no_score':'缺方向分','latched_low':'低分锁存'}[why],24,white,True,'mm')
        t(x+w/2,1473,f'v{a}–{b}',23,sub,False,'mm')
    title(65,1554,'04','两次独立运行的全程读数')
    t(2235,1554,'每轮 1,201 版观测，1,200 个控制间隔，仿真 120.0 s',23,sub,False,'rm')
    cols=[(84,'运行'),(514,'里程 / m'),(791,'倒行 / m'),(1090,'实测 / m²'),(1456,'积分 / m²·s'),(1683,'拒发 / 拍'),(1950,'末停 / s'),(2209,'采集墙钟 / s')]
    for i,(x,label) in enumerate(cols):t(x,1628,label,23,sub,True,'rm' if i else 'lm')
    for j,(name,d) in enumerate([('历史 guarded',old),('本次 longest',now),('本次减历史',None)]):
        y=1692+68*j
        p.rect((65,y-30,2235,y+31),['#EEF3F6','#E5F3EE',navy][j])
        vals=[name]
        for field,num in [(lambda z:z['all_intervals']['distance_m'],5),(lambda z:z['all_intervals']['reverse_m'],5),
                          (lambda z:z['last_m2'],4),(lambda z:z['integral_m2_s'],5),(lambda z:z['refusals'],0),
                          (lambda z:z['refusal_runs'][-1]['duration_s'],1),(lambda z:z['launch_elapsed_wall_s'],2)]:
            s=f'{field(d):.{num}f}' if d else f'{field(now)-field(old):+.{num}f}'
            vals.append(s.replace('-','−'))
        for i,((x,_),v) in enumerate(zip(cols,vals)):
            t(x,y,v,26,[ink,teal,white][j],True,'rm' if i else 'lm')
    t(66,1919,'两轮均有 7 次非恢复到达，含启动 1 次。本次另有 1 次恢复到达。两轮末次实测分别为 65,072 和 65,074 格，先验不计面积。',25,ink,True)
    t(66,1985,'任务时刻从 v1 计零，观测头戳从 0.1 s 起，v1201 仅收尾。实测按 4 cm 世界格去重，积分按相邻观测梯形累加。',23,sub)
    t(66,2046,'旧轮是开发参照。两轮各一次，宿主墙钟含调度开销。实绩仅描述这两轮闭环仿真，无法据此判断长期增益或物理安全。',23,sub)
    save('outcome')
if __name__=='__main__':
    figure1()
    figure2()
    (out/'layout.json').write_text(json.dumps(layout,ensure_ascii=False,indent=2)+'\n')
