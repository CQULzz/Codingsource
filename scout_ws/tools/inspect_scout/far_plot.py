"""Render a same-goal comparison of actual motion, gate rejection, and prior support."""
from draw import Page, OUT, INK, MUTED, require, sha
from indoor import read_json, STOP, GO, COMMON
from far import audit

def figure(report):
    a,b=report['runs']
    A,B=a['frames'],b['frames']
    maps=read_json(OUT/'far_grid.json')['runs']
    for x,y in zip([a,b],maps):
        require(x['run']==y['run'] and x['sweep']['trajectory_sha256']==y['trajectory_sha256'],'wrong grid run')
    stop=maps[1]['frames']['82']['current_footprint']
    require(stop['total']==stop['me']==stop['scored']==475 and stop['fresh']==0 and stop['inside_prior']==131,'unexpected terminal footprint')
    require([r['frames']['54']['goal_footprint']['scored'] for r in maps]==[319,475],'unexpected common frame')
    p=Page(2220,1620)
    p.label(78,63,'Indoor  |  同一 3.20 m 目标，一轮停在 2.12 m，一轮到达',47,INK,'Bold')
    p.label(2140,63,'SCOUT  /  AEDE',29,GO,'Bold','rm')
    p.label(80,136,'目标 (3.20, 0.00) m，航向 0°  ·  起点先验半径 3 m  ·  第 1–54 帧的实体位姿和点云负载相同，第 55 帧起运动与观测分开',27,MUTED)
    p.rule(78,184,2140)
    x0,x1=157,1230
    def px(s):
        return x0+s*(x1-x0)/8.5
    def axes(y0,y1,ceiling,ticks):
        def py(v):
            return y1-v*(y1-y0)/ceiling
        for tick in ticks:
            y=py(tick)
            p.rule(x0,y,x1,'#CDD9DF')
            p.label(x0-20,y,f'{tick:g}',23,MUTED,'Regular','rm')
        for k in range(9):
            x=px(k)
            p.d.line((x,y1,x,y1+8),fill=MUTED,width=2)
            p.label(x,y1+30,k,22,MUTED,'Regular','mm')
        p.label(x1,y1+63,'仿真时间 / s',22,MUTED,'Regular','rm')
        return py
    p.label(80,250,'实体位置 x  /  m',33,INK,'Bold')
    for x,c,s in [(510,COMMON,'位置重合'),(740,STOP,'t119 停车'),(970,GO,'CMU 到达')]:
        p.rule(x,250,x+48,c,7)
        p.label(x+62,250,s,24,c,'Medium')
    py=axes(325,705,3.72,[0,1,2,3])
    for x in range(x0,x1,19):
        p.rule(x,py(3),min(x+11,x1),'#735D96',3)
    p.label(x0+9,py(3)-28,'3 m 先验边界',23,'#735D96','Medium')
    def line(rows,color,field,yfun):
        points=[(px(r['stamp_ns']/1e9),yfun(r[field])) for r in rows]
        p.d.line(points,fill=color,width=6,joint='curve')
        for pos in points:
            p.dot(pos,3,color,color,1)
        p.dot(points[-1],8,color,'white',2)
    line(A[:54],COMMON,'x',py)
    line(B[53:],GO,'x',py)
    line(A[53:],STOP,'x',py)
    p.dot((px(5.4),py(2.12)),9,'white',COMMON,4)
    p.label(px(5.4)-13,py(2.12)-26,'5.4 s',22,COMMON,'Medium','rm')
    p.label(px(6.5)+16,py(2.12)+21,'2.12 m',25,STOP,'Bold')
    p.label(px(8.3),py(3.2)-33,'3.20 m',25,GO,'Bold','rm')
    p.label(x0+6,771,'两轮均沿 +x 直行，t119 轮在 2.12 m 处原地转向。',23,MUTED)
    p.label(80,854,'刚执行一步的扫体中，仅靠先验支撑的格数',31,INK,'Bold')
    py=axes(928,1240,550,[0,100,200,300,400,500])
    line(A[:22],COMMON,'executed_prior_cells',py)
    line(A[21:-1],STOP,'executed_prior_cells',py)
    line(B[21:-1],GO,'executed_prior_cells',py)
    p.label(px(6.4)+14,py(389),'389 格',24,STOP,'Bold')
    p.label(px(3.4)+12,py(0)-33,'CMU 从 3.4 s 起为 0 格',24,GO,'Bold')
    p.label(x0,1302,'每个时间点按该步结束时的地图统计，格数不跨步累加。',23,MUTED)
    left=1320
    p.label(left,250,'直行方案为何被筛掉',32,INK,'Bold')
    p.label(left,316,'两轮开始均只获准前进 0.80 m。第 21 帧规划到最终目标。',24,INK)
    p.label(left,381,'第 54 帧的位置同为 x = 2.12 m',26,INK,'Medium')
    p.rule(left,419,2140)
    p.label(left,460,'观测与筛选',24,MUTED,'Medium')
    p.label(1893,460,'t119',25,STOP,'Bold','rm')
    p.label(2130,460,'CMU',25,GO,'Bold','rm')
    for i,(t,u,v) in enumerate([('全窗八向有效格','4,092','16,588'),('目标车体区直测格','475','475'),
                                ('其中八向有效格','319','475'),('下一步实际动作','原地左转','直行 0.04 m')]):
        y=517+56*i
        p.label(left,y,t,24,INK)
        p.label(1893,y,u,25,STOP,'Medium','rm')
        p.label(2130,y,v,25,GO,'Medium','rm')
    p.rule(left,731,2140)
    p.label(left,785,'t119  |  直行需要的 +x 评分缺失',29,STOP,'Bold')
    p.label(left,843,'第 53→54 帧，(3.00, 0.00) m 格的 s0 从 0.9999 变为无效。',24,INK)
    p.label(left,890,'该格有直测高程，格子跨出 3 m 边界，不能用先验补评分。',24,INK)
    p.label(left,937,'第 62 帧 Hybrid A* 预算耗尽，随后两帧无候选，车辆停车。',24,INK)
    p.label(left,1009,'CMU  |  车心跨过先验边界，到达固定目标',29,GO,'Bold')
    p.label(left,1065,'前 32 个运动步部分或完全依靠先验，后 48 步全由直测支撑。',24,INK)
    p.label(left,1112,'车心在 7.7 s 超过 3 m，8.1 s 到位，8.2 s 回报到达。',24,INK)
    p.label(left,1159,'停车时 475 格均有历史直测支撑，本帧新测 0 格。',24,INK)
    p.label(left,1230,'方差更新参数',24,MUTED,'Medium')
    p.label(left,1285,'t119 每 0.1 s 增加 0.01，CMU 每 0.2 s 增加 0.0001。',24,MUTED)
    p.rule(77,1354,2140)
    p.label(78,1412,'事后网格扫体核验',29,INK,'Bold')
    for x,r,c,tag in [(419,a,STOP,'t119'),(1240,b,GO,'CMU')]:
        e,g=r['sweep']['envelope'],r['sweep']['ground']
        require(e['flagged_intervals']==g['height_flags']==g['missing']==0,'sweep flag')
        p.label(x,1412,f"{tag}    {e['intervals']} 段扫体、{g['probes']:,} 个地面探点，均无异常标记",25,c,'Medium')
    p.label(78,1483,'按实际执行日志绘制。两轮最后一次实体记录均没有同帧 HT 与导航回执。轨迹包含末帧，支撑计数仅画到最后一条导航记录。',24,MUTED)
    p.label(78,1546,'离散检查中的缺分不等于实体障碍。两轮使用定高平面运动学，不含轮胎动力学或自动碰撞响应。仅凭这两次运行不能判定单项参数的因果效果。',24,MUTED)
    p.save('far_compare')

if __name__=='__main__':
    figure(audit())
