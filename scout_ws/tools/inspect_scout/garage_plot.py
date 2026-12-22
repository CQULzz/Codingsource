"""Recompute the garage audit from three native runs and a same-input offline replay."""
from math import degrees, isclose
import json
import numpy as np
from draw import WS, OUT, Page, INK, MUTED, ACCENT, TRACK, require, sha
from garage_run import audit as run_audit
from garage_hits import audit as hit_audit

OLD,NEW,SHARED,GREY,HALT,PALE,PRIOR='#B34911',ACCENT,TRACK,'#CDDCE3','#AC214F','#E5EDF1','#76599F'
PER=WS/'evidence/perception'
GAR=WS/'evidence/garage'


def read(path):
    return json.loads(path.read_text())


def check():
    runs=run_audit()
    h=hit_audit()
    for tag,doc in [('garage_runs',runs),('garage_hits',h)]:
        (OUT/(tag+'.json')).write_text(json.dumps(doc,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    base,repeat,fixed=[runs['runs'][f'nav36_0{i}'] for i in (1,2,3)]
    A,B,C=[r['frames'] for r in (base,repeat,fixed)]
    require([len(x) for x in (A,B,C)]==[160,20,91] and
            [r['result']['mission_passed'] for r in (base,repeat,fixed)]==[False,False,True],
            'review changed closed-loop outcomes')
    require(A[17]['why']==B[17]['why']==['hard_obstacle',[-1,97]] and
            all(not s['ok'] and not s['path_poses'] for s in A[17:]) and
            all(s['state']=='stopped' for s in A[18:]),'original stop changed')
    require(C[17]['path_m']==.12 and C[20]['path_m']==2.8 and C[20]['planned_end']==fixed['result']['target']
            and C[-1]['state']=='tracking' and C[-1]['at_final_goal'] and fixed['finish']['at_final_goal']
            and fixed['result']['remaining_m']<1e-7 and fixed['result']['remaining_yaw_rad']<1e-7,
            'repaired run changed')
    require(all(s['executed_prior_cells'] for s in C[1:33]) and
            all(s['executed_measured_cells']==s['executed_support_cells']==494 for s in C[33:]) and
            fixed['checks']['centre_first_outside_ns']==7700000000 and
            fixed['checks']['whole_prism_first_outside_ns']==8900000000,'support changes')
    files=[PER/'nav36_diagnosis.json',PER/'nav36_online_offline.json',GAR/'nav36_02/refusal_geometry.json',
           GAR/'nav36_03/compare.json',PER/'nav36_source_parity.json']
    diag,parity,geometry,trial,code=map(read,files)
    require(trial['equal_input_prefix_frames']==18 and
            h['db3_sha256']==diag['source_sha256']==geometry['db3_sha256'] and
            h['exact_cell_hits_by_frame']==[2]+[0]*19 and h['hits_3x3_by_frame'][16:18]==[0,11],
            'raw probe evidence')
    require([t['beam_id'] for t in h['exact_hits']]==[498,530] and len(set(
             r['plane_rules_sha256'] for r in code.values()))==1, 'probe or threshold source changed')
    for k,rows,matched in [('before',B,20),('after',C,18)]:
        d=parity['nav36_'+k]
        require(d['matches']==matched and
                all(f['pointcloud_identical'] and f['byte_equal'] and f['online_serialized_sha']==r['ht_sha256']
                    for f,r in zip(d['frames'][:matched],rows[:matched])),'online vs offline grid')
        for i,(q,z) in enumerate(zip(h[k],diag['nav36_'+k]),1):
            require(i==q['frame']==z['frame'] and q['h']==z['probe_h_m'] and q['residual']==z['probe_residual_m']
                    and q['s2']==z['probe_s2'],'probe values')
    require(diag['nav36_before'][17]['goal_hard_cells']==[[-1,97],[1,97]] and
            not any(t['goal_hard_cells'] for t in diag['nav36_after']) and
            diag['nav36_after'][17]['planned_end']==[0.,.8,np.pi/2] and
            h['before'][16]['residual']>-.02>h['before'][17]['residual'] and
            h['before'][16]['h']==h['before'][17]['h'] and h['before'][17]['s2'] is None and
            not h['after'][17]['hard'] and h['after'][17]['me'],'classification or plan')
    raw=[q['xyz_m'][2] for q in h['exact_hits']]
    require(abs(sum(raw)/2-h['after'][0]['h'])<1e-7 and
            isclose(h['before'][0]['h']-sum(raw)/2,diag['initial_bias_m'],abs_tol=1e-7),'raw height')
    grids={}
    for key,i in [('before',17),('before',18),('after',18)]:
        name='nav36_'+key
        path=PER/name/f'frame_{i:04d}.npz'
        require(h[key][i-1]['npz_sha256']==sha(path),'grid archive')
        with np.load(path,allow_pickle=False) as ar:
            X,Y=np.meshgrid(np.arange(-9,10),np.arange(102,77,-1))
            x0,y0=120+np.rint(ar['xy'][:2]/.04).astype(int)
            ij=(x0-X,y0-Y)
            me,hard,ob=(ar[q][ij] for q in ('me','hard','ob'))
            expected=diag[name][i-1]
            require(int(me.sum())==expected['goal_measured'] and np.array_equal(ob,hard) and
                    sorted(map(list,zip(X[hard],Y[hard])))==expected['goal_hard_cells'],'goal grid')
            grids[key+str(i)]=np.where(hard,2,np.where(me,1,0)).tolist()
    meta=dict(scope='Native Garage DAE, ROS 2 closed loops 01/02/03. Offline nav36_after has no motion. '
                    'First cell reported by the goal check is (-1,97). At v18 its mirror also fails.',
              checked_files={str(f.relative_to(WS)):sha(f) for f in files+[OUT/'garage_runs.json',OUT/'garage_hits.json']},
              probe_index=[-1,97],raw_z_m=raw,cell_mean_z_m=sum(raw)/2,bias_m=diag['initial_bias_m'],
              footprint_axes='25 rows from world y index 102 down to 78, 19 columns from x=-9 to 9. 4 cm grid.',
              footprint_values={'0':'no direct support','1':'direct','2':'hard'},footprints=grids,
              source_rows={k:[diag['nav36_'+k][i-1] for i in (1,16,17,18,19,20)] for k in ['before','after']},
              closed_loop_summary={r['name']:r['checks'] for r in [base,repeat,fixed]},
              online_offline_matching_frames={k:v['matches'] for k,v in parity.items()},
              same_input=runs['comparisons'],native_geometry=geometry['native_geometry'])
    return meta,h,A,B,C


def chart(p,A,C):
    x0,x1,top,base=155,1325,327,740
    X=lambda s:x0+(x1-x0)*s/16
    Y=lambda y:base-(base-top)*y/4
    p.label(79,228,'车心沿坡道的水平位移  /  m',31,INK,'Bold')
    for x,c,s in [(621,SHARED,'共同轨迹'),(853,OLD,'原版 01'),(1084,NEW,'修后 03')]:
        p.rule(x,228,x+48,c,7)
        p.label(x+60,228,s,24,c,'Medium')
    for i in range(0,17,2):
        x=X(i)
        p.d.line((x,top,x,base),fill=GREY,width=1)
        p.label(x,base+30,i,23,MUTED,'Regular','mm')
    for i in [0,1,2,3,3.6]:
        y=Y(i)
        p.rule(x0,y,x1,GREY)
        p.label(x0-15,y,f'{i:g}',23,MUTED,'Regular','rm')
    for x in range(x0,x1,23):
        p.rule(x,Y(3),min(x+13,x1),PRIOR,3)
    p.label(x0+12,Y(3)-24,'起点先验边界 3 m',23,PRIOR,'Medium')
    def plot(rows,c):
        pts=[(X(r['stamp_ns']/1e9),Y(r['map_y'])) for r in rows]
        p.d.line(pts,fill=c,width=6)
        for pt in pts:
            p.dot(pt,3,c,c,1)
        p.dot(pts[-1],8,c,'white',2)
    plot(A[:18],SHARED)
    plot(A[17:],OLD)
    plot(C[17:],NEW)
    p.dot((X(1.8),Y(.68)),9,'white',SHARED,4)
    p.label(X(9.1)+20,Y(3.6)-13,'9.1 s  到达 3.60 m',25,NEW,'Bold')
    p.label(X(16)-13,Y(.68)-31,'16.0 s  仍停在 0.68 m',25,OLD,'Bold','rm')
    p.label(X(1.8)+22,Y(.68)+31,'1.8 s  同位置，决策不同',23,SHARED,'Medium')
    for i,text,dx,dy in [(76,'7.7 s  车心出圈',-27,-34),(88,'8.9 s  整车出圈',35,23)]:
        x,y=X(C[i]['stamp_ns']/1e9),Y(C[i]['map_y'])
        p.d.line((x,y,x+dx*.75,y+dy*.8),fill=PRIOR,width=2)
        p.dot((x,y),6,PRIOR,'white',2)
        p.label(x+dx,y+dy,text,22,PRIOR,'Medium','rm' if dx<0 else 'lm')
    p.label(x1,base+66,'仿真时间 / s',22,MUTED,'Regular','rm')
    p.label(80,805,'每点取自仿真实体回读。从第 19 帧起，原版与修后的位置及点云不同。',23,MUTED)


def summary(p,A,C,m):
    x=1420
    p.label(x,228,'目标与车体姿态',31,INK,'Bold')
    p.label(x,293,'目标位于 map (0, 3.60) m，车头朝 +y，航向 90°。',24,INK)
    p.label(x,342,f"沿坡下行，俯仰 {degrees(C[0]['pitch']):+.3f}°，横滚约 0°。起点 z = {C[0]['z']:.6f} m。",23,MUTED)
    p.rule(x,381,2320)
    cols=[x,2028,2311]
    for xx,txt,c in zip(cols,['实体回读','原版 01','修后 03'],[MUTED,OLD,NEW]):
        p.label(xx,424,txt,25,c,'Bold','lm' if xx==x else 'rm')
    checks=[m['closed_loop_summary'][name] for name in ('nav36_01','nav36_03')]
    for i,(name,a,b) in enumerate([
            ('终点高程 z / m',f"{A[-1]['z']:.6f}",f"{C[-1]['z']:.6f}"),
            ('累计下降 / m',*(f"{-d['delta_z_m']:.6f}" for d in checks)),
            ('三维行程 / m',*(f"{d['xyz_path_m']:.6f}" for d in checks)),
            ('实际前进步数',*(sum(r['signed_m']>0 for r in run) for run in [A,C])),
            ('剩余水平距离 / m',*(f"{run[-1]['remaining_goal_m']:.2f}" for run in [A,C])),
            ('导航终态','目标区被拒绝','确认到达')]):
        y=482+55*i
        p.label(x,y,name,24,INK)
        p.label(cols[1],y,a,24,OLD,'Medium','rm')
        p.label(cols[2],y,b,24,NEW,'Medium','rm')
    p.label(x,806,'坐标换算为原生场景 (x, y, z) = map + (40, 39, 0) m。',22,MUTED)


def grids(p,m):
    p.label(78,916,'目标停车足迹  /  每格 4 cm',31,INK,'Bold')
    for x,col,s in [(558,'#488D86','直测'),(735,HALT,'硬障判定'),(956,PALE,'无直测支撑')]:
        p.key(x,915,col,s,22)
    names=['原版  ·  第 17 帧','原版  ·  第 18 帧','修后  ·  第 18 帧']
    for j,(name,grid) in enumerate(m['footprints'].items()):
        x=146+j*425
        top=1044
        s=15
        p.label(x+142,987,names[j],25,INK,'Bold','mm')
        for v,row in enumerate(grid):
            for u,k in enumerate(row):
                px,py=x+s*u,top+s*v
                p.d.rectangle((px,py,px+s-2,py+s-2),fill=[PALE,'#488D86',HALT][k])
        p.d.rectangle((x-1,top-1,x+s*19,top+s*25),outline='#BBCBD4',width=2)
        for i in [0,9,18]:
            p.label(x+s*(i+.5),top+25*s+26,f'{(i-9)*.04:g}',19,MUTED,'Regular','mm')
        for i in [2,7,12,17,22]:
            p.label(x-12,top+s*(i+.5),f'{(102-i)*.04:.1f}',19,MUTED,'Regular','rm')
        p.label(x-11,top-22,'y / m',19,MUTED,'Medium','rm')
        p.label(x+309,top+25*s+26,'x / m',19,MUTED,'Medium')
        cx=x+8*s+7
        cy=top+5*s+7
        p.d.ellipse((cx-14,cy-14,cx+14,cy+14),outline='white',width=5)
        p.d.ellipse((cx-15,cy-15,cx+15,cy+15),outline=INK,width=3)
        p.arrow((x+142,top+187),(x+142,top+151),'white',4,13)
        g=np.asarray(grid)
        p.label(x+142,1496,f"直测 {int((g==1).sum())} 格   ·   硬障 {int((g==2).sum())} 格",22,OLD if j==1 else NEW,'Medium','mm')
    p.label(79,1568,'黑圈标出首个拒绝格 (−0.04, 3.88) m。原版第 18 帧还拒绝了其对称格 (+0.04, 3.88) m。',22,MUTED)
    p.label(79,1611,'同一停车姿态共 475 格，白箭头指向车头。前两图对应复采 02，右图与新闭环 03 同帧匹配。',22,MUTED)


def probe(p,m,h):
    left,right=1420,2320
    p.label(left,916,'首个拒绝格为什么改变判定',30,INK,'Bold')
    p.label(left,986,'复采 02 第 1 帧有两束端点落入此格，第 2–20 帧均无新端点。',24,INK)
    z0,z1=m['raw_z_m']
    p.label(left,1036,f"原始 z 为 {z0:.6f} 和 {z1:.6f} m，均值 {m['cell_mean_z_m']:.6f} m。",24,INK)
    p.label(left,1086,'第 18 帧邻近 3 × 3 区域新增 11 束，均落在其他格。',23,MUTED)
    p.rule(left,1126,right)
    p.label(left,1169,'局部平面法向残差',24,MUTED,'Medium')
    p.label(2031,1169,'原版',25,OLD,'Bold','rm')
    p.label(2311,1169,'修后',25,NEW,'Bold','rm')
    before,after=h['before'],h['after']
    for i,(name,a,b) in enumerate([
            ('地图 h / m，17–18 帧',f"{before[17]['h']:.6f}",f"{after[17]['h']:.6f}"),
            ('第 17 帧残差 / mm',f"{before[16]['residual']*1000:.4f}",f"{after[16]['residual']*1000:.4f}"),
            ('第 18 帧残差 / mm',f"{before[17]['residual']*1000:.4f}",f"{after[17]['residual']*1000:.4f}"),
            ('第 18 帧 +y 方向评分','无效',f"{after[17]['s2']:.6f}")]):
        y=1227+i*54
        p.label(left,y,name,24,INK)
        p.label(2031,y,a,25,HALT if i==2 else OLD,'Bold' if i==2 else 'Medium','rm')
        p.label(2311,y,b,25,NEW,'Medium','rm')
    p.rule(left,1431,right)
    p.label(left,1480,'原版残差低于 −20 mm，触发硬障判定。',26,HALT,'Bold')
    p.label(left,1535,'原版空格初值使 h 比首批回波均值低 18.354 mm。',23,INK)
    p.label(left,1581,'修后以首批有效回波初始化，残差门槛保持不变。',23,INK)
    p.label(left,1627,'两帧间该格 h 不变，邻域拟合平面随观测更新。',23,MUTED)


def render(m,h,A,B,C):
    p=Page(2400,2120)
    p.label(75,63,'Garage  |  原版停在 0.68 m，修后沿坡到达 3.60 m 目标',47,INK,'Bold')
    p.label(2320,66,'原生场景  /  闭环核验',28,NEW,'Bold','rm')
    p.label(78,137,'目标沿 +y 下坡，起点先验半径 3 m。三次独立运行在前 18 帧的点云负载哈希和里程计位姿一致。图中时间为仿真时钟。',26,MUTED)
    p.rule(78,181,2320)
    chart(p,A,C)
    summary(p,A,C,m)
    p.rule(78,860,2320)
    grids(p,m)
    probe(p,m,h)
    p.rule(78,1671,2320)
    for i,(tag,c,text) in enumerate([
        ('首次闭环  01',OLD,'第 18 帧拒绝目标并清空路径。第 19 帧起停车，直到第 160 帧结束。后续 142 个执行间隔均无位移。'),
        ('复采闭环  02',OLD,'前 20 帧复现了 01 的输入和动作。第 18 帧同样拒绝目标，停止于 0.68 m。保留原始点云和里程计。'),
        ('同输入离线重算',SHARED,'nav36_after 使用 02 的 20 帧输入。第 18 帧保留到 0.80 m 的剩余 0.12 m 路径，仅验证规划，未执行动作。'),
        ('修后闭环  03',NEW,'第 19 帧前进到 0.72 m，第 21 帧获得剩余 2.80 m 完整路径。91/91 帧同步，末帧位姿吻合，导航与结束记录均确认 at_final_goal。')]):
        y=1725+58*i
        p.label(78,y,tag,25,c,'Bold')
        p.label(365,y,text,23,INK)
    p.rule(78,1947,2320)
    p.label(78,1995,'03 前 32 个运动步用到起点先验，后 58 步全由直测支撑，含历史观测。末步扫体 494 格均有直测。末条执行器状态仍为 tracking，未另记 reached。',22,MUTED)
    p.label(78,2043,'03 的事后网格核验覆盖 270 个扫体区间、3,252 个地面采样点，未见异常标记。越界按带 2 cm 水平余量的倾斜车体包络判定。未验证接触动力学。',22,MUTED)
    p.label(78,2090,'来源  evidence/garage/nav36_01、02、03  与  evidence/perception/nav36_before、nav36_after    ·    离线数据图，非 RViz 截图。',21,MUTED)
    p.save('garage_compare')


if __name__=='__main__':
    m,h,A,B,C=check()
    render(m,h,A,B,C)
    m['png_sha256']=sha(OUT/'garage_compare.png')
    (OUT/'garage_compare.json').write_text(json.dumps(m,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
