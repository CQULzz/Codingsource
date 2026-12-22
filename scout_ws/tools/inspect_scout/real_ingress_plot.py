"""Plot only independently checked evidence from real_ingress.py."""
from math import cos, sin, degrees, floor
import json
from draw import OUT, WS, Page, INK, MUTED, TRACK, ACCENT, BG, require, sha, font
from real_ingress import TILES as C

OPEN='#F2F6F7'
BAD=C['quality']


def timeline(p,records):
    p.label(75,224,'两份记录的接入检查  /  每格 1 帧',31,INK,'Bold')
    tips=[('never','未知'),('mixed','未知＋质量否决'),('quality','质量否决'),('history','历史硬障＋质量否决'),
          ('connector','短接入被拒'),('accepted','接入通过')]
    for (k,t),x in zip(tips,[766,939,1258,1489,1901,2166]):
        p.key(x,224,C[k],t,22)
    left,step=508,29
    for n in [1,8,16,24,32,40,42,48,54,56,64]:
        x=left+step*(n-.5)
        p.label(x,289,n,21,INK if n in (16,42,54) else MUTED,'Bold' if n in (16,42,54) else 'Regular','mm')
    for k,y,txt in [('A',349,'A   16:40:20    拒绝 40 / 64'),('B',430,'B   16:38:58    拒绝 64 / 64')]:
        p.label(75,y,txt,26,INK,'Bold')
        for n,r in enumerate(records[k]['rows'],1):
            x=left+(n-1)*step
            p.d.rectangle((x,y-24,x+step-3,y+24),fill=C[r['category']])
            if (k,n) in [('A',16),('A',42),('B',42),('A',54)]:
                p.d.rectangle((x-1,y-28,x+step-2,y+28),outline=INK,width=3)
                p.d.rectangle((x+2,y-25,x+step-5,y+25),outline='white',width=2)
        p.label(left+64*step+11,y,'帧',20,MUTED)
    p.label(75,501,'A 有 39 帧未通过停车支撑检查，另 1 帧在短接入转向时被拒。24 帧通过接入，其中 4 帧获得核准路径。',24,INK)
    p.label(75,550,'B 的 64 帧均在停车支撑检查被拒。后 29 帧同时出现当前质量否决和历史硬障，静态足迹内当帧硬障均为 0 格。',24,INK)


def panel(p,records,k,n,left,title):
    row=records[k]['rows'][n-1]
    snap=records[k]['examples'][str(n)]
    x,y,theta=row['pose']
    cx,cy=round(x/.04),round(y/.04)
    p.label(left+253,759,f'{k}  ·  第 {n} 帧',27,INK,'Bold','mm')
    p.label(left+253,807,title,25,BAD if n!=54 else C['low'],'Bold','mm')
    top=854
    side=31*16
    def xy(u,w):return (left+side/2+(u-cx)*16,top+side/2-(w-cy)*16)
    p.d.rectangle((left,top,left+side,top+side),fill=OPEN,outline='#A7BBC7',width=2)
    for u,w,c in snap['cells']:
        a,b=xy(u,w)
        require(left+7<=a<=left+side-7 and top+7<=b<=top+side-7,'crop')
        p.d.rectangle((a-7,b-7,a+7,b+7),fill=C[c])
    xx,yy=xy(x/.04,y/.04)
    outline=[xy(u/.04,w/.04) for u,w in snap['footprint']]
    p.d.line(outline+[outline[0]],fill=INK,width=2)
    for col,width,head in [('white',10,23),(INK,5,18)]:
        p.arrow((xx,yy),(xx+65*cos(theta),yy-65*sin(theta)),col,width,head)
    p.dot((xx,yy),6,INK,'white',2)
    for witness in snap['witnesses']:
        a,b=xy(*witness['world_grid'])
        if witness['kind']=='low':
            p.d.rectangle((a-7,b-7,a+7,b+7),fill=C['low'])
        if not witness.get('within_static',True):
            p.d.rectangle((a-7,b-7,a+7,b+7),fill=BAD)
        p.d.ellipse((a-15,b-15,a+15,b+15),outline='white',width=5)
        p.d.ellipse((a-16,b-16,a+16,b+16),outline=INK,width=3)
    for offset in (-10,0,10):
        a,b=xy(cx+offset,cy+offset)
        p.label(a,top+side+27,f'{(cx+offset)*.04:.2f}',19,MUTED,'Regular','mm')
        p.label(left-9,b,f'{(cy+offset)*.04:.2f}',19,MUTED,'Regular','rm')
    p.label(left+side,top+side+27,'x / m',18,MUTED,'Medium','rm')
    p.label(left-7,top+4,'y / m',18,MUTED,'Medium','rm')
    p.label(left+side/2,1435,f"停车支撑  {row['support']} / {row['cells']} 格",26,ACCENT if n==54 else INK,'Bold','mm')
    p.label(left+side/2,1482,f"车心 ({x:.3f}, {y:.3f}) m   ·   航向 {degrees(theta):.1f}°",21,MUTED,'Regular','mm')
    notes={('A',16):['475 格至此从未获得直测支撑。','另有 26 格直测，均缺有效 HT 评分。','停车因未知被拒，尚未检查方向分数。'],
           ('A',42):['仅 (0.00, 2.04) m 一格被质量否决。','该格当前硬障标记为假。','其余 499 格有直测，仍未通过停车。'],
           ('B',42):['64 格质量否决，另有 1 格历史硬障。','圈内格 (−1.92, −0.28) m 在第 18 帧被标为硬障。','本帧它已有直测，历史否决仍然生效。'],
           ('A',54):['停车足迹全部有支撑。10 个接入候选','均在首次转向被拒。圈出两处方向低分','及左下方一处转向扫体外扩的否决格。']}
    for j,t in enumerate(notes[k,n]):
        p.label(left+side/2,1544+j*44,t,22,INK,'Regular','mm')


def render(m):
    r=m['recordings']
    p=Page(2460,2110)
    p.label(72,62,'真实回放  |  哪些观测让车辆位姿无法接入路网',46,INK,'Bold')
    p.label(2380,65,'无仿真先验  /  固定轨迹',26,ACCENT,'Bold','rm')
    p.label(74,134,'先核查实测车姿下的停车足迹，支撑齐全后再检查转向和短距离接入。两份录制各取前 64 帧，帧号在各自记录内计数。',25,MUTED)
    p.rule(74,176,2380)
    timeline(p,r)
    p.rule(74,601,2380)
    p.label(75,656,'停车支撑检查  /  4 cm 栅格',29,INK,'Bold')
    for (key,s),x in zip([('support','支撑且有评分'),('unscored','支撑但缺评分'),('never','未知'),('quality','当前质量否决'),
                           ('history','历史硬障'),('low','转向评分低于门槛')],[608,937,1264,1456,1808,2079]):
        p.key(x,656,C[key],s,22)
    for spec in [('A',16,118,'未知与缺分并存'),('A',42,721,'单格质量否决'),
                 ('B',42,1324,'历史硬障仍在生效'),('A',54,1927,'停车通过，转向被拒')]:
        panel(p,r,*spec)
    p.rule(74,1685,2380)
    p.label(75,1738,'A 第 54 帧的 10 个短接入候选',29,INK,'Bold')
    p.label(75,1797,'5 个读取 (0.36, 3.92) m 的 +y 评分 0.5961，1 个读取 (0.00, 3.80) m 的−x、+y 对角方向评分 0.4131。两者均低于转向门槛 0.65。',24,INK)
    p.label(75,1849,'另外 4 个候选的转向扫体触及 (−0.08, 3.08) m 的质量否决格。这些候选动作均未下发，记录中没有实际碰撞证据。',24,INK)
    p.rule(74,1897,2380)
    p.label(75,1944,'各图中深色矩形为 0.97 × 0.74 m 导航包络，箭头指向车头。各包使用自己的 map 原点，向右 +x、向上 +y。方向低分仅标实际拒绝记录所读的格。',22,MUTED)
    p.label(75,1996,'B 第 42 帧主记录器缺 HT 摘要。图中采用同戳独立订阅栅格，64 帧均有感知输出与导航回执。历史硬障优先计数，质量否决不等于实体障碍。',22,MUTED)
    p.label(75,2048,'来源  2026-09-01  16:40:20 与 16:38:58 两次真实录制  ·  逐帧离线核验，未执行车辆控制。',22,MUTED)
    p.save('real_ingress')


if __name__=='__main__':
    m=json.loads((OUT/'real_ingress.json').read_text())
    for rel,d in m['sources_sha256'].items():
        require(sha(WS/rel)==d,'changed evidence '+rel)
    render(m)
