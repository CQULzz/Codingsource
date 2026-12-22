"""Render the released same_lattice process alone, with every terminal control interval."""
from math import degrees
from draw import OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from indoor391_v31b_run import run,write,digest
import sys,json
NAME='indoor391_v31b_same_lattice'


def draw(data):
    m=data['metrics'];seq=data['frames'];g=data['groups'];tail=data['terminal_groups']
    require(not data['paired'] and m['last_translation_readback']==365 and m['moves']['forward']==318 and
        m['motion_attribution']['prior_motion']==15 and m['no_growth']['runs'][-1]['start_version']==368 and
        m['no_translation']['runs'][-1]['start_version']==365 and len(g)==78 and
        data['shutdown']['codes']==dict(native=0,terrain=-6,extended=-6),'sample-specific captions')
    p=Sheet(2160,2050)
    header(p,'Indoor391  |  同格保留组末段 26 步均获授权，车心未移动',
        'TARE 五扫选点，Scout 规划与控制。全程 39.0 s，实驶 13.247 m，倒车 0 m。最后一次平移在 v365 读回，之后车心保持在 (12.16, 2.16) m。',
        '闭环仿真  ·  单组核验',TEAL)
    p.label(75,250,'01   路点、授权前缀和车心实驶',33,INK,'Bold')
    p.label(2085,250,'世界坐标  ·  x 向右、y 向上，单位 m    |    灰圈为 3 m 先验',23,MUTED,'Medium','rm')
    xb=(-3.65,19.23);yb=(-3.62,11.20)
    xy,b,scale=equal_xy_transform(xb,yb,120,305,1110,720)
    pts=[q['pose'][:2] for q in seq]+[q['raw'][:2] for q in g]+[q['prefix'][:2] for q in g]
    fit=check_xy_fit(pts+[(x,y) for x in (-3,3) for y in (-3,3)],xb,yb,b,xy,16)
    l,t,r,d=b;p.d.rectangle(b,fill='#F4F8FA',outline=FRAME,width=2)
    for x in range(-2,19,2):
        a=xy(x,0)[0];p.d.line((a,t,a,d),fill=GRID,width=1);p.label(a,d+26,str(x).replace('-','−'),21,MUTED,'Regular','mm')
    for y in range(-2,11,2):
        a=xy(0,y)[1];p.d.line((l,a,r,a),fill=GRID,width=1);p.label(l-13,a,str(y).replace('-','−'),21,MUTED,'Regular','rm')
    p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline='#91A6B0',width=3)
    p.d.line([xy(*f['pose'][:2]) for f in seq],fill=BLUE,width=8,joint='curve')
    for j in (74,148,201,277):
        p.arrow(xy(*seq[j-10]['pose'][:2]),xy(*seq[j]['pose'][:2]),BLUE,5,20)
    for q in g:
        u,v=xy(*q['prefix'][:2]);p.d.rectangle((u-6,v-6,u+6,v+6),fill=TEAL,outline='white',width=2)
        p.dot(xy(*q['raw'][:2]),7,AMBER,'white',2)
    p.dot(xy(0,0),10,INK);p.label(*xy(0,-.79),'起点',23,INK,'Medium','mm')
    z=xy(*seq[-1]['pose'][:2]);p.dot(z,10,BLUE)
    p.d.line((z[0]-6,z[1]-9,z[0]-130,z[1]-128,z[0]-180,z[1]-128),fill=BLUE,width=3)
    p.label(z[0]-183,z[1]-129,'v365–391 车心',25,BLUE,'Bold','rm')
    p.dot(xy(-2.74,9.88),8,AMBER);p.label(*xy(-2.22,9.88),'TARE 原始路点',24,INK)
    p.key(*xy(-2.92,8.84),TEAL,'每五扫的 Scout 前缀终点',23)
    u,v=xy(-2.92,7.8);p.rule(u,v,u+27,BLUE,7);p.label(u+36,v,'实驶轨迹',23,INK)
    p.label(*xy(10.38,-2.55),'v81 车心离圈，v92 整车离圈',23,MUTED,'Medium','mm')
    p.label(1292,330,'开始时保留了哪一段路',29,INK,'Bold')
    for j,text in enumerate(['前 4 步等路点。v5 首次获准，v6 读回前进 4 cm。','v10、15、20 的新目标落入相同离散格。','三组重新核验后，15 步仍沿用 v5 的运动路径。','v25 读回 (0.80, 0) m，新一组换上另一条前缀。']):
        p.label(1292,391+j*49,text,24,INK)
    p.rule(1292,588,2085)
    p.label(1292,638,'历史实测面积 / m²',28,INK,'Bold')
    p.label(2085,638,'3.8112 → 107.4768',26,TEAL,'Bold','rm')
    x0=1352;x1=2066;y0=941;y1=708
    tx=lambda tt:x0+(x1-x0)*tt/39
    ty=lambda yy:y0-(y0-y1)*yy/112
    for x in (0,10,20,30,39):
        a=tx(x);p.d.line((a,y1,a,y0),fill=GRID,width=1);p.label(a,y0+27,str(x),22,MUTED,'Regular','mm')
    for y in (0,50,100):
        a=ty(y);p.rule(x0,a,x1,GRID,1);p.label(x0-11,a,str(y),21,MUTED,'Regular','rm')
    p.d.line([(tx(f['t_s']),ty(f['measured_m2'])) for f in seq],fill=TEAL,width=6,joint='curve')
    p.d.line([(tx(f['t_s']),ty(f['measured_m2'])) for f in seq[367:]],fill=RED,width=7)
    p.label(1292,1020,'末 2.3 s 无新增，红段从 v368 起。',24,RED,'Medium')
    p.label(2085,1020,'经过时间 / s',22,MUTED,'Medium','rm')
    p.rule(75,1097,2085)
    p.label(75,1155,'02   新前缀反复切换，计划中的第一步平移始终没有执行',33,INK,'Bold')
    p.label(2085,1155,'每个点均为一次实际回读    ·    0.1 s / 步',23,MUTED,'Medium','rm')
    p.label(75,1210,'车头朝向 / °',24,MUTED,'Medium')
    p.label(2085,1210,'右转组计划转至 45° 再倒行，左转组计划转至 90° 再前进。色块按五扫路点的生效区间划分。',23,INK,'Medium','rm')
    x=lambda v:164+(v-365)*71.4
    y=lambda h:1565-(h-45)*5.15
    for j,z0 in enumerate(tail):
        a=x(z0['v']);b=x(z0['until']);c=AMBER if j%2==0 else TEAL
        p.d.rectangle((a,1266,b,1586),fill='#FCF1E5' if j%2==0 else '#E2F3EF')
        if j<5:p.label((a+b)/2,1292,'右转 5 步' if j%2==0 else '左转 5 步',23,c,'Bold','mm')
        p.label(a,1621,'v'+str(z0['v']),22,INK,'Medium','mm')
    for angle in (45,56.56,75,90):
        u=y(angle);p.rule(x(365),u,x(391),'#BCCDD4',1)
        p.label(x(365)-14,u,f'{angle:g}°',22,MUTED,'Regular','rm')
    p.label(x(391)+4,1621,'391',21,INK,'Medium','mm')
    for v in range(365,391):
        f=seq[v-1];a=(x(v),y(degrees(f['pose'][2])));b=(x(v+1),y(degrees(seq[v]['pose'][2])))
        p.d.line((a,b),fill=TEAL if f['outgoing']['kind']=='left' else AMBER,width=6)
        p.dot(a,6,INK,'white',1)
    p.dot((x(391),y(degrees(seq[-1]['pose'][2]))),8,BLUE)
    p.label(75,1690,'v365、375、385   右转 5 步只到 56.56°，尚未转到 45°。v370、380   左转 5 步刚到 90°，下一组就替换了路径。',25,INK)
    p.label(75,1744,'v390   只发出 1 次左转，v391 读回 63.43° 后封存。末帧签收了新计划，未再执行。此时距末组换算目标 7.975 m。',25,INK)
    p.rule(75,1804,2085)
    p.label(75,1854,'391 对 HT / 里程原文逐包对齐。386 个许可间隔含 318 次前进、68 次转向。78 组均发布了路点，未记录目标到达。',24,MUTED)
    p.label(75,1912,'原生规划器退出码 0。两个地形进程在关停时报上下文失效，退出码均为 −6。全部进程已回收。',23,RED,'Medium')
    p.label(75,1974,'来源   sim77 / tare39_v31bsame    ·    本次 TARE 选点与 Scout 跟踪组合的单组结果。末段仍在转向，未观察到后续是否恢复平移。',23,MUTED)
    p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(map=fit,text_boxes=len(p.labels),size=p.im.size,
        png_sha256=digest(OUT/(NAME+'.png')),json_sha256=digest(OUT/(NAME+'.json'))))


if __name__=='__main__':
    if '--recheck' in sys.argv:run('same_lattice')
    draw(json.loads((OUT/(NAME+'.json')).read_bytes()))
