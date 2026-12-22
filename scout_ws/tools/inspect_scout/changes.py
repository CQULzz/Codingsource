"""Review the first planning update with three co-registered map crops and all outcomes."""
from collections import Counter
import json
from draw import Page,Map,require,OUT,sha,INK,MUTED,TRACK,PATH,REVERSE,GOAL,ACCENT,UNKNOWN
from navigation import heading,history,window,note
from registered import STATUS,load,route,REJECT,HARD,LATCH,FAR,NEAR,UNSCORED

def main():
    report=json.loads((OUT/'registered_check.json').read_text())
    require(sha(OUT/'registered.jsonl')==report['navigation_sha256'],'rerun verify.py for changed records')
    require(report['verified_frames']==[35,37,38,55] and report['locked_at']==35,'review changed outcomes')
    rows=report['frames']
    e=report['withdrawal_evidence']
    require(e[0]['me'] and not e[0]['ob'] and e[1]['ob'] and not e[1]['hard'] and not e[1]['me'] and
            e[2]['ob'] and not e[2]['hard'],'different rejection type')
    p=Page(2050,1550)
    heading(p,'同一目标下，首条边撤销后重新找到路径',
            '真实 rosbag  ·  2026-09-01 16:40:20  /  registered 连续 64 帧  /  目标 (1.92, 1.92) m，朝向 26.6°  /  固定轨迹离线规划')
    origin=None
    for n,frame in enumerate((35,36,37)):
        a,h,r,z=load(frame)
        x=84+n*664
        label=['首次找到路径','撤销首条边，清空路径','从新位姿找到路径'][n]
        color=STATUS[r['status']][1]
        p.label(x,213,f'第 {frame} 帧   {label}',32,color,'Bold')
        dt=(r['stamp_ns']-rows[34]['ns'])*1e-9
        p.label(x,262,f"+{dt:.3f} s   /   "+(f"{r['path_m']:.3f} m   /   {r['path_poses']} 个规划姿态" if r['ok'] else '搜索预算耗尽   /   0 个规划姿态'),24,MUTED)
        v=Map(p,z,a['xy'],x,320,9,window(a['xy'],(.88,1.56),65))
        if origin is None:
            origin=(v.x0,v.y0)
        require(abs(origin[0]-v.x0)<1e-8 and abs(origin[1]-v.y0)<1e-8,'windows differ')
        v.axes(.5,21)
        history(v,h)
        if r['ok']:
            route(v,r)
        else:
            require(r['status']=='hybrid_budget' and not r['path'] and
                    r['changes']=={'withdrawn':1,'rechecked':1},'unexpected feedback')
            fail=next(q for q in r['feedback'] if q['status']=='withdrawn')
            require(fail['check']['key']==[-4,29] and fail['check']['cmd']=='-' and
                    fail['old_version']==35 and fail['start'][:2]==[8,34],'wrong failed action')
            v.car(r['measured_pose'],14)
            p.dot(v.pt(r['target']),10,'white',GOAL,4)
        center=v.pt(report['withdrawal_cell_m'])
        for radius,col,w in ((16,'white',5),(14,INK,3)):
            p.dot(center,radius,None,col,w)
        note(v,report['withdrawal_cell_m'],140,65,['直测支撑','质量拒绝','仍被拒绝'][n],INK)
        p.label(x,1016,['运动基元和 Hybrid A* 各连接一条边。','旧路径第一条边未通过转向扫体检查。','旧拒绝格仍在，新路径从另一位姿接入。'][n],24,INK,'Medium')
    p.rule(75,1057,1986)
    p.label(75,1100,'64 帧规划状态',31,INK,'Bold')
    p.label(1980,1100,'第 35、37、38、55 帧有核准路径。其余帧均为空路径。',25,MUTED,'Medium','rm')
    for idx,row in enumerate(rows):
        x=76+idx*29.75
        p.d.rectangle((round(x),1154,round(x+26),1196),fill=STATUS[row['status']][1])
        if row['frame'] in (1,8,16,24,32,35,38,47,55,64):
            p.label(x+13,1223,row['frame'],23,INK,'Medium','mm')
    for x,k in zip([75,430,833,1150,1510],STATUS):
        t,c=STATUS[k]
        p.key(x,1280,c,f"{t}  {report['status_counts'][k]} 帧",24)
    p.rule(75,1324,1986)
    p.label(75,1368,'圆圈为同一世界格 (−0.16, 1.16) m。第 36 帧该格因质量检查被拒绝，未标记为硬障碍。搜索预算耗尽只说明本轮未找到替代路径。',24,INK,'Medium')
    p.label(75,1416,'蓝色为实测轨迹，橙色为规划前进，紫色为规划倒车。红点为目标，空心表示该帧没有路径。三图使用相同世界窗口，向右 +x，向上 +y。',23,MUTED)
    for x,c,t in [(76,FAR,'远离轨迹的有效格'),(349,NEAR,'近轨迹的有效格'),(610,REJECT,'质量拒绝'),(800,HARD,'硬障碍判定'),(1012,LATCH,'历史否决'),(1190,UNSCORED,'直测未评分'),(1405,UNKNOWN,'缺测')]:
        p.key(x,1467,c,t,22)
    p.label(1980,1467,'map  ·  0.04 m/格',23,MUTED,'Medium','rm')
    p.label(75,1516,'回放车辆沿原记录运动，图中路径未执行。各帧彼此相关，不能把有路径的帧数当作导航任务成功率。数据图不代表 RViz 实时画面或闭环验证。',23,MUTED)
    p.save('registered_changes')

if __name__=='__main__':
    main()
