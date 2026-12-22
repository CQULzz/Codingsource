"""Close-up of the actual first fork, frozen at the observation before action."""
from math import degrees,dist
import json

from door_plot import (Page,GridMap,header,caption,gather,BASE,js,OUT,INK,OLD,TRACK,
                       ACCENT,MUTED,GOAL,GRAY,require,sha,point,PHYSICAL)


def render(m,maps,A,B):
    diag=js(BASE/'diagnose.json')['raw_diagnostic']
    candidates=diag['candidates']['measured_hub']['top6']
    require(len(candidates)==4 and diag['original_status']==A[44]['status'] and
            diag['reconstructed_status']==A[44]['status'],'baseline replay')
    centres=sorted(set(tuple(t['xyyaw'][:2]) for t in candidates))
    require(centres==[(0.,1.44),(.96,1.44)],'candidate geometry')
    p=Page(2390,1750)
    header(p,'第 45 帧  |  绕行先远离目标，倒车到未驶枢纽 A',
           '同一时刻的地图与位姿。基线在 (0, 1.20) m 拒绝继续，绕行轮在 8.3 s 抵达 (0.96, 1.00) m，距最终目标增加 0.157 m。','室内狭口  /  首次分叉')
    p.label(74,227,'4.5 s 决策时的直测与否决格',31,INK,'Bold')
    caption(p,287)
    v=GridMap(p,maps[45],126,355,(-21,48,-5,61),15)
    v.ticks([-.8,-.4,0,.4,.8,1.2,1.6],[0,.4,.8,1.2,1.6,2,2.4])
    v.path(B[:45],TRACK,9)
    v.path(B[44:83],ACCENT,9)
    v.box(B[44],TRACK)
    v.box(B[82],ACCENT)
    for t,c in [(B[44],TRACK),(B[82],ACCENT)]:
        p.dot(v.xy(t['x'],t['y']),10,c)
    p.arrow(v.xy(0,1.21),v.xy(0,1.37),TRACK,6,17)
    p.arrow(v.xy(.95,1.12),v.xy(.69,1.12),ACCENT,6,19)
    p.dot(v.xy(0,0),9,TRACK)
    v.text(-.07,-.01,'起点',TRACK,23,'rm')
    v.text(-.04,.57,'共同前进 1.20 m',TRACK,22,'rm')
    v.text(-.07,1.13,'分叉点',TRACK,24,'rm','Bold')
    v.text(1.03,.87,'A  ·  8.3 s',ACCENT,24,'lm','Bold')
    v.text(.63,.45,'倒车行程 1.007 m',ACCENT,24)
    v.text(.63,.32,'终点车头指向 −x',MUTED,22)
    for x,y in centres:
        px,py=v.xy(x,y)
        p.d.rectangle((px-10,py-10,px+10,py+10),fill='white',outline=OLD,width=4)
    v.text(.50,1.54,'基线尝试的两个位置',OLD,23,'mm')
    for witness in m['branch_obstacle_witnesses']:
        x,y=witness['world']
        px,py=v.xy(x,y)
        p.d.ellipse((px-6,py-6,px+6,py+6),outline='white',width=3)
        p.d.ellipse((px-7,py-7,px+7,py+7),outline=INK,width=2)
    v.text(-.36,2.08,'−0.36',INK,21,'mm')
    v.text(.58,2.08,'0.56、0.60',INK,21,'mm')
    v.text(.50,2.30,'原版离线复核的 3 个否决格  ·  y = 1.92 m',INK,24,'mm','Bold')
    v.text(1.51,1.52,'均在 3 m',MUTED,21,'mm')
    v.text(1.51,1.40,'先验圈内',MUTED,21,'mm')
    p.label(74,1460,'蓝、绿线表示先后实驶的车心轨迹。矩形为 0.93 × 0.70 m 车身，箭头为车头方向。',22,MUTED)
    p.label(74,1510,'底图只用第 45 帧及之前的证据。绿线和 A 点车身由之后的实体回读叠加。',22,MUTED)
    p.label(74,1560,'橙框为基线尝试位置。黑圈标出离线复核中阻断部分动作的硬障格。',22,MUTED)
    p.label(74,1610,'图中没有补画全路网。第 45 帧报告共 22 个枢纽，其中 19 个尚未驶过。',22,MUTED)
    x=1260
    p.label(x,227,'为什么在这里分开',31,INK,'Bold')
    p.label(x,290,'目标足迹在当前地图窗口外，475 格均未知。两轮从同一车姿出发。',24,INK)
    p.label(x,347,'基线  ·  第 45–52 帧均未找到核准的短路径',26,OLD,'Bold')
    p.label(x,401,'尝试两个位置，各有两个终端朝向。原版离线复核显示，',23,INK)
    p.label(x,446,'部分动作遇到否决格，4 次 Hybrid A* 搜索均耗尽预算。',23,INK)
    p.label(x,491,'这说明本轮搜索没有找到可执行路径，无法据此断言路径不存在。',22,MUTED)
    p.label(x,557,'绕行  ·  第 45 帧选择 A，第 83 帧实体位姿匹配',26,ACCENT,'Bold')
    p.label(x,611,'A 有直测，距历史车心最少 0.960 m，超过未驶判据 0.738 m。',23,INK)
    p.label(x,656,'该段计划扫体共 1,230 格，其中 1,150 格直测，80 格用到起点先验。',23,INK)
    p.label(x,701,'先原地转向，再倒车至 (0.40, 1.00) m。继续转向后沿 +x 倒至 A。',23,INK)
    p.label(x,746,'终点朝向 180°。当时检验过的延伸与返回方案没有随首段执行。',22,MUTED)
    p.rule(x,793,2315)
    p.label(x,841,'累计实测面积  /  m²',30,INK,'Bold')
    left,right,top,bottom=1343,2292,924,1307
    X=lambda n:left+(right-left)*(n-40)/45
    Y=lambda area:bottom-(bottom-top)*(area-18)/14
    for i in (40,45,50,55,60,65,70,75,80,85):
        px=X(i)
        p.d.line((px,top,px,bottom),fill='#D4E1E6',width=1)
        p.label(px,bottom+28,f'{i/10:.1f}',21,MUTED,'Regular','mm')
    for i in (18,20,22,24,26,28,30,32):
        p.rule(left,Y(i),right,'#D4E1E6')
        p.label(left-14,Y(i),i,21,MUTED,'Regular','rm')
    for seq,color in ((A[39:45],TRACK),(A[44:52],OLD),(B[44:83],ACCENT)):
        pts=[(X(t['frame']),Y(t['measured_m2'])) for t in seq]
        p.d.line(pts,fill=color,width=6)
        for u in pts:p.dot(u,3,color,color,1)
        p.dot(pts[-1],8,color,'white',2)
    p.dot((X(45),Y(A[44]['measured_m2'])),7,TRACK,'white',2)
    p.label(X(45),Y(21.6976)-58,'4.5 s  共同 21.6976',22,TRACK,'Bold','mm')
    p.label(X(52)+15,Y(21.7968)+28,'5.2 s  基线 21.7968',23,OLD,'Bold')
    p.label(X(83)-9,Y(30.248)-27,'8.3 s  绕行 30.2480',23,ACCENT,'Bold','rm')
    p.label(2310,1383,'仿真时间 / s',21,MUTED,'Regular','rm')
    p.label(x,1428,'到达 A 时新增直测 5,344 格，合 8.5504 m²。',26,ACCENT,'Bold')
    p.label(x,1486,'基线 5.3 s 的最后一条实体回读没有同戳导航，面积曲线止于 5.2 s。',22,MUTED)
    p.label(x,1534,'绕行第 46 帧朝向和点云改变，第 56 帧才移离基线停止位置。',22,MUTED)
    p.label(x,1582,'先验和否决格不直接计入实测面积。两轮记录时长不同。',22,MUTED)
    p.rule(74,1655,2315)
    p.label(74,1702,'来源  indoor_door_baseline01、indoor_door_detour01  ·  离线核验数据图。初次绕行端点 A 与狭口后的最终目标分别核算，两轮均未进入狭口。',22,MUTED)
    p.save('door_branch')
    return dict(baseline_trials=candidates,entity_at_A=point(B[82]),first_branch_stamp_ns=A[44]['stamp_ns'],
                measured_m2={name:[[r['frame'],r['measured_m2']] for r in seq]
                             for name,seq in [('baseline',A[39:52]),('detour',B[39:83])]},
                remaining_change_m=dist(point(B[82])[:2],m['goal'][:2])-dist(point(B[44])[:2],m['goal'][:2]),
                source_hashes=m['sources'],png_sha256=sha(OUT/'door_branch.png'))


if __name__=='__main__':
    meta=render(*gather())
    (OUT/'door_branch.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
