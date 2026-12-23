"""One equal-axis overview of the sealed Indoor Short26 run. CPU only."""
import json,math
import plot_common as P
from plot_common import INK as ink,TEAL as teal,SUB as sub,BLUE as blue,DIM as dim
O=P.E/'visual/short26'
assert P.digest(O/'data.json')=='d4426d3b27fd45a1dc436dabc30361d673157062cfd5ee124e1a3fc2988deb0d'
q=json.loads((O/'data.json').read_bytes());F=q['frames'];G=q['goal'];gate=q['gate_after_only']
P.W=2460;P.H=2160;p=P.Painter();t=p.txt;line=p.line;rect=p.rect;axes=[]
white='#FFFFFF';navy='#0E3046';rust='#AE430E';red='#AE3626';purple='#734B91'
mint='#C4E5DA';grey='#587689';light='#F0F5F6';gold='#99712A';grid='#DCE6E9'
colors={'advance':teal,'cw':rust,'ccw':blue,'stopped':red}
def title(x,y,k,s):
    rect((x,y-22,x+62,y+22),teal);t(x+31,y,k,24,white,True,'mm');t(x+82,y,s,32,ink,True)
def circ(pos,c,r=9,fill=white,w=4):
    x,y=pos;p.d.ellipse((x-r,y-r,x+r,y+r),fill=fill,outline=c,width=w)
def legend(x,y,c,s):
    rect((x,y-10,x+26,y+10),c);t(x+39,y,s,23,sub)
def axes_me(x,y,bounds,sc,xx,yy,name):
    a,b,c,d=bounds;w=(b-a+1)*sc;h=(d-c+1)*sc
    axes.append(dict(name=name,grid_bounds=bounds,pixel_bounds=[x,y,x+w,y+h],px_m=[sc*25,sc*25],source=888))
    def pt(i,j):
        assert a-.50<=i<=b+.50 and c-.50<=j<=d+.50,(name,i,j)
        return (x+(i-a+.5)*sc,y+(d-j+.5)*sc)
    def m(u,v,*extra):return pt(u/.04,v/.04)
    rect((x,y,x+w,y+h),white)
    n=0
    for j,l,r in q['runs_measured']:
        u,v=pt(l-.5,j+.5);u1,v1=pt(r+.5,j-.5)
        rect((u,v,u1-1,v1-1),mint);n+=r-l+1
    assert n==F[-1]['measured']==58753
    for i in xx:
        u=m(i,0)[0];line([(u,y),(u,y+h)],'#C0D4D7',1)
        t(u,y+h+23,str(i).replace('-','−'),21,sub,False,'mm')
    for i in yy:
        v=m(0,i)[1];line([(x,v),(x+w,v)],'#C0D4D7',1)
        t(x-12,v,str(i).replace('-','−'),21,sub,False,'rm')
    rect((x,y,x+w,y+h),None,'#A2BAC5',2)
    x0,y0=m(0,0);r=75*sc
    assert x<x0-r and x0+r<x+w and y<y0-r and y0+r<y+h
    p.d.ellipse((x0-r,y0-r,x0+r,y0+r),outline=gold,width=3)
    line([m(*a['pose']) for a in F],teal,4*sc+1)
    for row in F:p.dot(*m(*row['pose']),2*sc,teal)
    return m
def mark(m,x,y,text,color,size=21):
    p.flag(*m(x,y),text,color,size)
def stripe(x,y,w,h,first,last):
    def X(v):return x+round((v-first)*w/(last-first))
    for k in range(first,last):
        rect((X(k),y,X(k+1)-1,y+h),colors[F[k-1]['motion']])
    return X
def heading():
    rect((0,0,P.W,181),navy)
    t(64,35,'INDOOR    /    单目标闭环仿真     ·     SHORT26',25,'#BDE7DB',True)
    t(2394,35,'任务失败    /    未进入指定闸区    ·    未到达',25,'#FFCCB9',True,'rm')
    t(62,97,'累计行驶 18.45 米，停车时距目标仍有 24.25 米',49,white,True)
    t(64,151,'888 版同戳观测与实姿回读。全程 887 个控制间隔，445 拍前进、434 拍原地转向，最后 8 拍拒发并停稳。',25,'#DCEAF2')
    title(65,237,'01','目标与实测边界')
    title(770,237,'02','实际推进与局部路点')
    title(1570,237,'03','同一车心，两次转向')
    legend(65,299,mint,'累计实测');legend(267,299,teal,'实走');legend(412,299,gold,'3 m 先验边界')
    circ((787,298),blue,8);t(811,298,'局部路径末姿',23,sub)
    p.glyph(1045,298,0,37,blue,4,11);t(1094,298,'车头',23,sub)
    p.glyph(1221,298,math.pi/2,19,teal,4,10);t(1246,298,'推进方向',23,sub)
    t(1570,299,'选取 v152–204，曲线为实姿航向，色带为实控。',24,sub)
def maps():
    m=axes_me(125,350,(-225,300,-100,1075),1,[-8,-4,0,4,8,12],[0,5,10,15,20,25,30,35,40],'global')
    gx0,gx1,gy0,gy1=gate
    rect((*m(gx0,gy1),*m(gx1,gy0)),None,purple,3)
    xg,yg=m(*G);p.d.polygon([(xg,yg-9),(xg+9,yg),(xg,yg+9),(xg-9,yg)],fill=red)
    line([m(gx0,39.6),m(1.5,39.6)],purple,3)
    mark(m,-3.2,39.65,'参考闸区',purple,22)
    line([m(4.6,39.1),m(4.6,37.5)],red,3)
    mark(m,4.6,36.65,'目标 (4.60, 39.60)',red,22)
    mark(m,1.5,32.95,'闸区仅作事后定位',purple,23)
    mark(m,1.5,31.20,'任务只给目标，未给闸位',sub,21)
    mark(m,1.5,26.6,'此处无实测记录',ink,26)
    mark(m,1.5,24.6,'空白区域通行性未知',sub,22)
    assert q['runs_measured'][-1]==[422,29,185]
    line([m(-2.3,18.56),m(-2.3,17.95),m(1.16,16.88)],grey,2)
    mark(m,1.5,19.45,'最北实测格心 Y = 16.88 m',sub,21)
    circ(m(0,0),navy,7);circ(m(*F[-1]['pose']),red,8)
    line([m(4.25,15.36),m(8.15,15.36),m(8.15,13.25)],red,3)
    mark(m,8.15,12.21,'停车',red,22)
    mark(m,-4.45,6.5,'车心距闸区',sub,21)
    mark(m,-4.45,4.95,'最近 23.75 m',ink,22)
    mark(m,-5.8,.1,'起点',navy,22);line([m(-4.25,0),m(-.35,0)],navy,2)
    a=axes_me(804,350,(-100,225,-80,507),2,[-3,0,3,6,9],[0,3,6,9,12,15,18],'near')
    for src in q['issues']:
        f=F[src-1];x,y,h=f['planned_end'];u,v=a(x,y)
        if src>=114:p.glyph(u+2,v,h,33,blue,4,11)
        circ((u,v),blue,7)
    for i in (4.20,7.08,9.96,12.84):p.glyph(*a(2.88,i),math.pi/2,19,teal,6,15)
    p.glyph(*a(3.28,13.84),math.pi/4,25,teal,6,14)
    p.glyph(*a(3.84,14.70),math.pi/2,22,teal,6,14)
    circ(a(0,0),navy,8);circ(a(*F[-1]['pose']),red,9)
    line([a(3.84,15.58),a(3.84,17.34)],red,3)
    mark(a,2.55,18.40,'末车心 (3.84, 15.36) m',red,24)
    mark(a,2.55,17.61,'v866 到此，v880 完成转向',red,20)
    # Each selected hub is a local path endpoint, not an arrival acknowledgement.
    for y,v in [(13.44,790),(8.64,530),(1.92,166)]:
        line([a(2.7,y),a(1.2,y)],blue,2)
        mark(a,-.70,y,f'v{v}',blue,21)
    line([a(4.16,14.4),a(6.3,14.4)],blue,2)
    mark(a,7.05,14.4,'v828',blue)
    for y in (1.92,13.44):line([a(4.60,y),a(4.98,y)],purple,3)
    line([a(4.98,1.92),a(4.98,13.44)],purple,3)
    mark(a,6.91,8.48,'12 次',purple,23)
    mark(a,6.94,7.68,'同位往返转向',purple,20)
    mark(a,6.94,6.90,'推进 11.52 m',purple,20)
    mark(a,-.59,11.29,'X = 2.88 m',ink,20)
    mark(a,-.59,10.53,'沿 +Y 推进',teal,20)
    mark(a,-.61,-1.12,'起点 (0, 0)',navy,20)
    mark(a,4.29,-1.84,'起点先验半径 3 m',gold,20)
    t(124,1598,'世界 XY · m     1 m = 25 px',23,sub)
    t(802,1598,'世界 XY · m     1 m = 50 px     两窗均为末帧累计图',23,sub)
def cycle():
    x=1640;y=393;w=728;h=186
    def X(v):return x+(v-152)*w/52
    def Y(angle):return y+h-angle*h/(math.pi/2)
    t(1570,361,'车头航向  /  °',21,sub,True)
    for a in (0,45,90):
        z=Y(math.radians(a));line([(x,z),(x+w,z)],grid,2)
        t(x-13,z,str(a)+'°',20,sub,False,'rm')
    for v in (152,166,180,204):
        xv=X(v);line([(xv,y),(xv,y+h+29)],'#BDCDD4',2)
        t(xv,y+h+61,f'v{v}',22,ink,True,'mm')
    for v in range(152,204):
        a,b=F[v-1:v+1]
        line([(X(v),Y(a['pose'][2])),(X(v+1),Y(b['pose'][2]))],colors[a['motion']],7)
    for v in (152,166,180,204):circ((X(v),Y(F[v-1]['pose'][2])),navy,7)
    stripe(x,y+h+17,w,16,152,204)
    t(X(159),690,'右转 14 拍',23,rust,True,'mm')
    t(X(173),690,'左转 14 拍',23,blue,True,'mm')
    t(X(192),690,'前进 24 拍',23,teal,True,'mm')
    rect((1570,737,2395,966),light)
    t(1599,778,'上一段结束时朝 +X，下一段转回 +Y',28,ink,True)
    t(1599,835,'在 (2.88, 1.92) m，先从 90° 转至 0°，',24,sub)
    t(1599,881,'v166 换段后再转回 90°。这 28 拍车心未动。',24,sub)
    t(1599,927,'随后每拍前进 4 cm，至 v204 累计前进 0.96 m。',24,sub)
    t(1571,1019,'v152–776 连续 12 轮，每轮用时 5.2 个仿真秒。',24,ink,True)
    t(1571,1070,'其中 336 拍原地转向，288 拍前进。全程没有倒行。',23,sub)
    line([(1570,1114),(2394,1114)],dim,2)
    title(1570,1172,'04','最后一次推进与连续拒发')
    for k,(v,caption,s,c) in enumerate([
        ('v828','签发最后一段','原 Path 33 姿，末姿朝 +X。',blue),
        ('v866','车心停止平移','此后原地右转 14 拍。',teal),
        ('v880','首次拒发','上拍转向已回读，当拍路径为空。',red),
        ('v881–888','8 次静止回读','v888 锁停，无下一拍动作。',red)]):
        yy=1247+72*k
        t(1570,yy,v,23,c,True);t(1721,yy,caption,24,ink,True);t(1948,yy,s,22,sub)
    rect((1570,1517,2395,1616),'#FCEDE7')
    t(1595,1550,'未找到获准的局部路径。8 次连续拒发触发终止。',24,rust,True)
    t(1595,1590,'没有驶近指定闸区，记录无法判定该处能否穿越。',22,sub)
def bottom():
    line([(65,1652),(2394,1652)],dim,2)
    title(65,1710,'05','全程航向与逐拍控制')
    legend(765,1710,teal,'前进 445 拍');legend(1018,1710,blue,'左转 217 拍')
    legend(1268,1710,rust,'右转 217 拍');legend(1522,1710,red,'拒发 8 拍')
    t(2394,1710,'绝对转角合计 2,790°',25,ink,True,'rm')
    left=136;right=2370;top=1770;h=151
    def X(v):return left+(v-1)*(right-left)/(len(F)-1)
    def Y(deg):return top+(90-deg)*h/120
    for a in (-30,0,45,90):
        yy=Y(a);line([(left,yy),(right,yy)],'#CBDDE3',2)
        t(left-12,yy,str(a).replace('-','−')+'°',20,sub,False,'rm')
    for v in [1,114,152,204,308,412,516,620,724,776,828,880]:
        xx=X(v);line([(xx,top),(xx,top+h+43)],dim,2);t(xx,top+h+71,'v'+str(v),21,sub,False,'mm')
    line([(X(f['v']),Y(math.degrees(f['pose'][2]))) for f in F],navy,4)
    stripe(left,top+h+15,right-left,25,1,888)
    t(65,2054,'浅绿色为原始 HT 的实测格去重，共 58,753 格（94.0048 m²）。不计先验或未测区域。蓝点是局部路径末姿，未计为任务到达。',23,ink)
    t(65,2110,'仿真 88.7 s，采集墙钟 785.36 s。源 v 的控制由 v+1 实姿核对。v888 仅锁停。图据六话题归档绘制，未使用点云旁录。',23,sub)
if __name__=='__main__':
    assert math.isclose(q['distance'],18.4525984356) and math.isclose(q['end_error_m'],24.2519112649)
    assert all(r['measured']>=pr['measured'] for r,pr in zip(F[1:],F))
    assert F[879]['measured']==58743 and F[-1]['measured']==58753
    assert len(q['clockwise_then_back'])==12 and math.isclose(math.degrees(q['absolute_turn_rad']),2790.)
    assert all(F[v-1]['path_count']==0 for v in range(880,889))
    assert all(math.isclose(r['pose'][0],2.88) for r in F[151:776])
    heading();maps();cycle();bottom()
    fn=O/'overview.png';p.im.save(fn)
    (O/'layout.json').write_text(json.dumps(dict(sha256=P.digest(fn),dimensions=p.im.size,axes=axes,labels=len(p.textboxes)),indent=2)+'\n')
