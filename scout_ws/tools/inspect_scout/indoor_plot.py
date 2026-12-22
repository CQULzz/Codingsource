"""Create a static Indoor time series comparison from verified, synchronized logs."""
from draw import Page, OUT, INK, MUTED, require
from indoor import compare, STOP, GO, COMMON

def curve(p,run_a,run_b,area=False):
    x0,x1=151,1160
    top,bottom=(853,1195) if area else (341,680)
    scale=36 if area else 1.36
    def px(t):
        return round(x0+(x1-x0)*t/3.5)
    def py(n):
        return round(bottom-(bottom-top)*n/scale)
    def point(t):
        return px(t['stamp_ns']/1e9),py(t['nav']['measured_m2'] if area else t['x'])
    ymarks=[0,10,20,30] if area else [0,.4,.8,1.2]
    p.label(76,top-80,'累计实测面积  /  m²' if area else '车辆位置 x  /  m',32,INK,'Bold')
    p.label(x1,top-80,'仅统计直测支撑格的并集' if area else '沿 +x 直行，y 和航向均为零',24,MUTED,'Regular','rm')
    for y in ymarks:
        p.rule(x0,py(y),x1,'#CCD8DD')
        p.label(x0-22,py(y),f'{y:g}',24,MUTED,'Regular','rm')
    for tick in range(8):
        x=px(tick*.5)
        p.d.line((x,bottom,x,bottom+7),fill=MUTED,width=2)
        p.label(x,bottom+30,f'{tick*.5:g}',22,MUTED,'Regular','mm')
    p.label(x1,bottom+62,'仿真时间 / s',22,MUTED,'Regular','rm')
    for y in range(top,bottom,14):
        p.d.line((px(2.3),y,px(2.3),min(y+7,bottom)),fill=MUTED,width=2)
    p.label(px(2.3),top-25,'第 23 帧',23,INK,'Medium','mm')
    for run,c in [(run_a,STOP),(run_b,GO)]:
        frames=[t for t in run['frames'] if not area or t['nav']]
        coords=[point(t) for t in frames]
        if c==STOP:
            p.d.line(coords[:23],fill=COMMON,width=7,joint='curve')
            for q in coords[:23]:
                p.dot(q,4,COMMON,COMMON,1)
        p.d.line(coords[22:],fill=c,width=7,joint='curve')
        for q in coords[23:]:
            p.dot(q,5,c,c,1)
        p.dot(coords[-1],9,c,'white',2)
        x,y=coords[-1]
        if area:
            value=frames[-1]['nav']['measured_m2']
            p.label(x+(16 if c==STOP else -12),y+(32 if c==STOP else -36),f'{value:.4f}',25,c,'Bold','lm' if c==STOP else 'rm')
        elif c==STOP:
            p.label(x+15,y+32,'0.88 m 停车',25,c,'Bold')
        else:
            p.label(x-8,y-34,'1.20 m 到达',25,c,'Bold','rm')
    p.dot(point(run_a['frames'][22]),10,'white',COMMON,4)

def figure(report):
    a,b=report['runs']
    p=Page(2110,1600)
    p.label(73,60,'Indoor  |  同一目标，两次仿真在第 23 帧作出不同决策',47,INK,'Bold')
    p.label(2030,60,'SCOUT   /   AEDE',29,GO,'Bold','rm')
    p.label(75,132,'目标 (1.20, 0.00) m，航向 0°  ·  前 23 帧的实体位姿、点云负载哈希和累计实测面积相同  ·  第 24 帧开始出现位移差异',27,MUTED)
    p.rule(74,178,2035)
    curve(p,a,b)
    curve(p,a,b,True)
    for x,c,name in [(82,COMMON,'两轮重合'),(332,STOP,'首次  indoor_a01'),(710,GO,'重跑  indoor_raw01')]:
        p.d.line((x,1312,x+52,1312),fill=c,width=7)
        p.label(x+67,1312,name,25,c,'Medium')
    left=1248
    p.label(left,260,'决策分歧  /  仿真 2.3 s',32,INK,'Bold')
    p.label(left,326,'两轮均到 x = 0.88 m，实测面积为 28.9776 m²。',25,MUTED)
    p.label(left,391,'第 22 帧至第 23 帧',25,MUTED,'Medium')
    p.label(1750,391,'首次',26,STOP,'Bold','rm')
    p.label(2026,391,'重跑',26,GO,'Bold','rm')
    p.rule(left,424,2032)
    line=0
    for label,k in [('当前直测格','measured'),('障碍或拒绝格','obstacles'),('硬障碍格','hard'),('过期格','expired'),('八向有效直测格','scored')]:
        y=468+line*60
        p.label(left,y,label,24,INK)
        for r,x,c in [(a,1750,STOP),(b,2026,GO)]:
            vals=[d['perception'][k] for d in r['frames'][21:23]]
            text='未记录' if vals[0] is None else f'{vals[0]:,} → {vals[1]:,}'
            p.label(x,y,text,24,c,'Medium','rm')
        line+=1
    p.rule(left,749,2032)
    p.label(left,808,'首次撤销 1 条边，清空路径',29,STOP,'Bold')
    p.label(left,862,'接入检查报告 (0.72, 0.28) m 格被否决。',25,INK)
    p.label(left,907,'第 24–26 帧保持停车，距目标仍有 0.32 m。',25,INK)
    p.label(left,990,'重跑通过剩余 0.32 m 的复核',29,GO,'Bold')
    p.label(left,1045,'同格已过期，无有效评分，也未标为障碍。',25,INK)
    p.label(left,1090,'余下 8 步均用了起点先验。第 31 帧到达目标位置，',25,INK)
    p.label(left,1135,'第 32 帧执行器报告 reached。',25,INK)
    p.rule(left,1192,2032)
    p.label(left,1248,'两轮都在起点半径 3 m 的先验内。先验不计入实测面积。',24,MUTED)
    p.label(left,1300,'末次实体记录均无对应导航回执，面积曲线止于上一帧。',24,MUTED)
    p.rule(74,1361,2035)
    p.label(75,1410,'离线扫体核验',28,INK,'Bold')
    for r,x,c,tag in [(a,365,STOP,'首次'),(b,1140,GO,'重跑')]:
        e=r['sweep']['envelope']
        g=r['sweep']['ground']
        require(not (g['missing'] or g['height_flags'] or e['flagged_intervals']) and
                e['length_m']==.93 and e['width_m']==.7 and r['sweep']['ok'],'sweep changed')
        p.label(x,1410,f"{tag}  {e['intervals']} 段扫体、{g['probes']:,} 个地面探点，均无异常标记",25,c,'Medium')
    p.label(75,1474,'两轮采用同一场景网格。事后按 0.93 × 0.70 m 包络核对实际轨迹。模型为定高平面运动学，无轮胎动力学和自动碰撞响应。',25,MUTED)
    p.label(75,1532,'首次只保存了感知摘要，缺少逐格 HT 原始记录。两轮的感知分类和规划复核逻辑均有变化，无法从这组记录判定单一改动的效果。',25,MUTED)
    p.save('indoor_compare')

if __name__=='__main__':
    figure(compare())
