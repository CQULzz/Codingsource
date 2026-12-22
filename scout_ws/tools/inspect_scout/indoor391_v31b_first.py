"""Verified first-translation commitments. Do not count queue receipt as extra motion."""
from math import degrees
from draw import OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from indoor391_v31b_run import run,write,digest
import sys,json
NAME='indoor391_v31b_first_translation'


def draw(data):
    m=data['metrics'];seq=data['frames'];g=data['groups'];episodes=data['episodes']
    require(not data['paired'] and m['last_translation_readback']==391 and
        m['motion_attribution']==dict(current_motion=380,prior_motion=6,queue=6,no_permit=4)
        and [z['last_transfer'] for z in episodes]==[237,241,345] and
        m['moves']['forward']==310 and not m['reverse_m'] and len(g)==78 and
        data['shutdown']['codes']==dict(native=0,terrain=-6,extended=-6),'first translation scope')
    p=Sheet(2160,1990)
    header(p,'Indoor391  |  三次保留旧路径，均在换路前完成首次平移',
        'TARE 每五扫发布路点，Scout 逐帧核验路径。新路点到来时，旧路径经当帧许可可延续到首次平移。下一帧读回位移后，再应用等候的新路点。',
        '闭环仿真  ·  单组核验',TEAL)
    p.label(75,247,'01   实驶 12.920 m，倒车 0 m',33,INK,'Bold')
    p.label(2085,247,'39.0 s   ·   391 次观测   ·   390 个间隔含 4 次等待、310 次前进、76 次原地转向',24,MUTED,'Medium','rm')
    xb=(-3.65,19.23);yb=(-3.62,10.72)
    xy,b,scale=equal_xy_transform(xb,yb,121,301,1090,684)
    pts=[q['pose'][:2] for q in seq]+[q['raw'][:2] for q in g]+[q['prefix'][:2] for q in g]
    fit=check_xy_fit(pts+[(x,y) for x in (-3,3) for y in (-3,3)],xb,yb,b,xy,16)
    l,t,r,d=b;p.d.rectangle(b,fill='#F4F8FA',outline=FRAME,width=2)
    for x in range(-2,19,2):
        a=xy(x,0)[0];p.d.line((a,t,a,d),fill=GRID,width=1);p.label(a,d+26,str(x).replace('-','−'),21,MUTED,'Regular','mm')
    for y in range(-2,11,2):
        a=xy(0,y)[1];p.d.line((l,a,r,a),fill=GRID,width=1);p.label(l-13,a,str(y).replace('-','−'),21,MUTED,'Regular','rm')
    p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline='#91A6B0',width=3)
    p.d.line([xy(*f['pose'][:2]) for f in seq],fill=BLUE,width=8,joint='curve')
    for j in (83,145,205,288):
        p.arrow(xy(*seq[j-10]['pose'][:2]),xy(*seq[j]['pose'][:2]),BLUE,5,20)
    for q in g:
        u,v=xy(*q['prefix'][:2]);p.d.rectangle((u-6,v-6,u+6,v+6),fill=TEAL,outline='white',width=2)
        p.dot(xy(*q['raw'][:2]),7,AMBER,'white',2)
    p.dot(xy(0,0),10,INK);p.label(*xy(0,-.79),'起点',23,INK,'Medium','mm')
    z=xy(*seq[-1]['pose'][:2]);p.dot(z,10,BLUE)
    p.d.line((z[0]-6,z[1]-9,z[0]-130,z[1]-128,z[0]-180,z[1]-128),fill=BLUE,width=3)
    p.label(z[0]-185,z[1]-129,'末车心 (12.20, 1.84) m',24,BLUE,'Bold','rm')
    p.dot(xy(-2.74,9.53),8,AMBER);p.label(*xy(-2.22,9.53),'TARE 原始路点',24,INK)
    p.key(*xy(-2.92,8.49),TEAL,'每五扫的 Scout 前缀终点',23)
    u,v=xy(-2.92,7.45);p.rule(u,v,u+27,BLUE,7);p.label(u+36,v,'车心实驶',23,INK)
    p.label(*xy(10.55,-1.89),'灰圈为起点 3 m 先验，v108 整车首次离圈',23,MUTED,'Medium','mm')
    p.label(*xy(10.55,-2.78),'水平 x、竖直 y，单位 m',22,MUTED,'Medium','mm')
    p.label(1270,326,'历史实测面积 / m²',29,INK,'Bold')
    p.label(2085,326,'3.8112 → 106.6384',27,TEAL,'Bold','rm')
    x0=1340;x1=2066;y0=646;y1=386
    tx=lambda tt:x0+(x1-x0)*tt/39
    ty=lambda yy:y0-(y0-y1)*yy/112
    for x in (0,10,20,30,39):
        a=tx(x);p.d.line((a,y1,a,y0),fill=GRID,width=1);p.label(a,y0+27,str(x),22,MUTED,'Regular','mm')
    for y in (0,50,100):
        a=ty(y);p.rule(x0,a,x1,GRID,1);p.label(x0-11,a,str(y),21,MUTED,'Regular','rm')
    p.d.line([(tx(f['t_s']),ty(f['measured_m2'])) for f in seq],fill=TEAL,width=6,joint='curve')
    p.label(2085,725,'仿真经过时间 / s',22,MUTED,'Medium','rm')
    p.label(1270,725,'梯形积分 2,468.72616 m²·s',24,TEAL,'Medium')
    p.rule(1270,771,2085)
    for j,s in enumerate(('v5 获得首次授权，v6 读回前进 4 cm。','v381 → v389 原地转向 0.8 s，其中 0.5 s 无新增。','v389、v390 发出两次前进，末帧已读回平移。','距末组换算目标仍有 7.909 m，未记录到达。')):
        p.label(1270,822+j*52,s,24,INK)
    p.rule(75,1060,2085)
    p.label(75,1111,'02   v235 与 v240 换了许可，首次平移后才换运动路径',32,INK,'Bold')
    p.label(2085,1111,'浅橙为新路点等待期间，浅绿为首次平移命令',23,MUTED,'Medium','rm')
    start=350;step=131
    values=seq[229:242];head=['命令帧 v','许可来源 v','路径来源 v','当步动作','位移 / cm']
    y0=1185
    for i,f in enumerate(values):
        x=start+i*step;cmd=f['outgoing']
        col='#E6F4ED' if f['v'] in (237,241) else '#FCEDDC' if f['queued'] else '#F0F5F7'
        p.d.rectangle((x,y0-20,x+step-4,y0+235),fill=col)
        vals=[f['v'],f['permit_source'],f['motion_source'],dict(forward='前进',left='左转',right='右转')[cmd['kind']],f"{cmd['ds']*100:.2f}" if cmd['ds'] else '0']
        for j,q in enumerate(vals):
            color=TEAL if cmd['ds'] and j>=3 else AMBER if f['queued'] and j in (1,2) else INK
            p.label(x+(step-4)/2,y0+7+j*51,q,23,color,'Bold' if j in (0,3) else 'Medium','mm')
    for j,title in enumerate(head):p.label(75,y0+7+j*51,title,24,MUTED,'Medium')
    p.label(75,1477,'v237 和 v241 分别发出 5.657 cm、6.000 cm 前进。v238 和 v242 读回后，分别启用来自 v235 和 v240 的新路点。',25,INK)
    p.label(75,1533,'第三次发生在 v345。当帧许可沿用 v340 的路径前进 6 cm，v346 读回并应用 v345 的路点。',25,INK)
    p.label(75,1589,'排队与保留各 6 步，指向同一批间隔。386 个许可间隔中，380 步来自当前组路径，6 步来自先前组路径。',24,MUTED)
    p.rule(75,1646,2085)
    p.label(75,1700,'03   终态与适用范围',31,INK,'Bold')
    p.label(75,1758,'每组路点按扫描索引、点云摘要和派发区间关联。391 对 HT / 里程原文逐包一致，v391 仅签收终态，不再下发动作。',24,INK)
    p.label(75,1814,'原生规划器退出码 0。两个地形进程在关停时报告上下文失效，退出码均为 −6。全部进程已回收，终态封存通过。',23,RED,'Medium')
    p.label(75,1871,'面积按 4 cm 世界格的历次实测并集统计，不含先验。三次平移来自真实回读，不能据此推断其他路点下也会恢复平移。',23,MUTED)
    p.label(75,1931,'来源   sim77 / tare39_v31bfirst    ·    TARE 选点与 Scout 共同跟踪的单组闭环仿真    ·    未做配对',23,MUTED)
    p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(map=fit,text_boxes=len(p.labels),size=p.im.size,
        png_sha256=digest(OUT/(NAME+'.png')),json_sha256=digest(OUT/(NAME+'.json'))))


if __name__=='__main__':
    if '--recheck' in sys.argv:run('first_translation')
    draw(json.loads((OUT/(NAME+'.json')).read_bytes()))
