"""Read the sealed navigation trial; plot measured poses and a separate offline necessary condition."""
from pathlib import Path
from math import dist,pi
from zipfile import ZipFile
import json,sys,subprocess
import numpy as np
from PIL import Image
from draw import WS,OUT,require,INK,MUTED,BG,rgb
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME,near
from frontier_plot import equal_xy_transform,check_xy_fit
from door_hubs import grid
from door_run import digest
from sensor_geometry import corners,BODY

P=Path('/mnt/data/scout_research_20261219/sim77/indoor_door_recovery01')
D=WS/'evidence/perception/door_strip'
SRC={}
def read(p):
    SRC[str(p.relative_to(WS) if p.is_relative_to(WS) else p)]=digest(p)
    return json.loads(p.read_bytes())


def map_frame(p,xb,yb,box,pts,xt,yt):
    xy,(l,t,r,b),s=equal_xy_transform(xb,yb,*box)
    valid=check_xy_fit(pts,xb,yb,(l,t,r,b),xy,10)
    for x in xt:
        a=xy(x,0)[0];p.d.line((a,t,a,b),fill=GRID,width=1);p.label(a,b+26,f'{x:g}',21,MUTED,anchor='mm')
    for y in yt:
        a=xy(0,y)[1];p.rule(l,a,r,GRID,1);p.label(l-14,a,f'{y:g}',21,MUTED,anchor='rm')
    p.d.rectangle((l,t,r,b),outline=FRAME,width=2)
    p.label(l-12,t-24,'y / m',21,MUTED,'Medium','rm')
    p.label(r+5,b+26,'x / m',21,MUTED,'Medium')
    return xy,valid


def marker(p,z,label,offset,col=INK,size=22):
    x,y=z;u,v=x+offset[0],y+offset[1]
    p.d.line((x,y,u,v),fill=col,width=2);p.dot((x,y),9,col,BG,2)
    p.label(u,v+(-23 if offset[1]<0 else 23),label,size,col,'Bold','mm')


def audit():
    m=read(OUT/'recovery_motion.json');g=read(OUT/'recovery_geometry.json')
    c=m['candidate']; rows=c['frames']; s={z['v']:z for z in c['segments']}
    ref=read(P/'branch_review.json')
    require(len(rows)==1098 and g['archive']['raw_pairs']==1095 and
            g['archive']['raw_pair_prefix']==350 and g['archive']['missing_raw_controls']==[351,553]
            and g['center']['ranges']==[[775,777]] and g['body']['positive_overlap_ranges']==[[711,732],[764,788]]
            and not g['body']['passed'] and not g['planning']['passed'] and
            not g['terminal']['registered_arrival'] and near(g['terminal']['error_m'],2.38025208749)
            and c['checks']['first_rejection_ns']==109000000000 and m['comparison']['raw_complete_across_v776_to_v1097']
            and ref['confirmed_anchors']==2 and ref['raw_coverage']['paired_count']==350,'trial status')
    for k in ('trajectory.jsonl','receipts.jsonl','rejection_cdr.json','wire.json','audit.jsonl','result.json','released.json'):
        require(digest(P/k)==g['archive']['sources'][k]==c['sha256'][k],k)
    for e,a in zip(ref['events'],m['retreats'],strict=True):
        require(e['anchor_readback']==a['arrival'] and e['retreat_source']==a['begin'] and
                e['preview_vs_first_accepted']['common_edges']==a['preview_permit_common_edges'] and
                e['preview_motion_coincidence']['endpoint_read_back']==bool(a['preview_endpoint_readback']),'branch binding')
    require(s[798]['first_entity_at_target']==900 and s[931]['first_entity_at_target']==968 and
            s[968]['first_entity_at_target']==1027 and s[1055]['first_entity_at_target']==1090 and
            all(r['has_pair'] and r['executed_prior_cells']==0 and r['executed_measured_cells']>0 for r in rows[775:1097])
            and rows[802]['command'][0]>0 and all(r['command'][0]==0 for r in rows[797:801])
            and rows[801]['command'][0]>0 and near(s[798]['distance_m'],3.212072,1e-6),
            'realized target and first post-retreat motion')
    return m,g


def recovery(m,g):
    p=Sheet(2160,2020)
    header(p,'退离后绕至东侧再探，未穿越也未到达',
           '固定目标 (1.16, 16.36) m，航向 +90°。车心轨迹取实体回读，入口和出口按事后场景网格标示，未作为导航输入。',
           'Indoor 闭环仿真   /   恢复试验',TEAL)
    run=m['candidate'];rows=run['frames']
    opening=g['opening']; (a,b),(y0,y1)=opening['x_m'],opening['y_m']
    p.label(76,260,'01   入口附近的实际行迹',34,INK,'Bold')
    p.label(76,311,'v754–1098  ·  等比例世界坐标  ·  入口朝 +y 方向',24,MUTED)
    pos=lambda v:rows[v-1]['pose'][:2]
    target=g['terminal']['goal'][:2]
    pts=[q['pose'][:2] for q in rows[753:]]+[target,[a,y0],[b,y1]]
    xy,check=map_frame(p,(.10,4.60),(13.05,16.87),(150,392,1120,939),pts,
                  (.5,1,1.5,2,2.5,3,3.5,4,4.5),(13.5,14,14.5,15,15.5,16,16.5))
    p.d.rectangle([xy(a,y1),xy(b,y0)],fill='#E2F1F0',outline='#6B9E98',width=2)
    for x in (a,b):p.d.line([xy(x,y0),xy(x,y1)],fill='#385260',width=6)
    for y,txt in [(y0,'入口'),(y1,'出口')]:
        p.label(*xy(.42,y),txt,22,MUTED,'Bold','mm')
    p.label(*xy(1.18,15.46),'狭口',25,TEAL,'Bold','mm')
    p.label(*xy(1.18,15.28),'宽 1.061 m',21,TEAL,'Medium','mm')
    u,v=xy(*target);p.d.polygon([(u,v-14),(u+14,v),(u,v+14),(u-14,v)],outline=RED,width=4)
    p.label(u+28,v,'任务目标',23,RED,'Bold')
    for va,vb,col,w in [(754,776,BLUE,12),(798,968,TEAL,8),(968,1027,PURPLE,13),
                         (776,798,AMBER,5),(1027,1055,AMBER,5),(1055,1090,BLUE,6)]:
        p.d.line([xy(*pos(k)) for k in range(va,vb+1)],fill=col,width=w,joint='curve')
    for va,vb,col in [(780,785,AMBER),(851,857,TEAL),(925,930,TEAL),(1030,1035,AMBER),(1082,1087,BLUE)]:
        p.arrow(xy(*pos(va)),xy(*pos(vb)),col,5,18)
    for v,d,l,col in [(776,(222,-55),'v776 探入',AMBER),(798,(-110,44),'v798 退回',AMBER),
                      (900,(95,63),'v900',TEAL),(1027,(-79,-91),'v1027 东侧探测',PURPLE),
                      (1055,(-105,53),'v1055 退回',AMBER),(1098,(-145,-43),'v968 与末态',BLUE)]:
        marker(p,xy(*pos(v)),l,d,col)
    p.label(*xy(2.30,13.22),'绕行至东侧',23,TEAL,'Bold','mm')
    p.label(1380,259,'02   从退离到重试',33,INK,'Bold')
    lines=[(356,'v776 → 798   第一次退离',AMBER,28),(414,'车头朝南，前进 22 步，沿来路退离 0.88 m。',INK,24),
      (465,'v798 回到 v754 的位置和航向。',MUTED,24),(554,'v798 → 900   换路行驶',TEAL,28),
      (612,'v803 恢复平移。v805 距旧车心轨迹 6 cm，',INK,24),
      (662,'首次离开此前所有车心线段。',INK,24),(714,'实走 3.212 m，抵达中间点 (3.84, 14.40) m。',MUTED,23),
      (803,'v968 → 1055   东侧再探与退离',PURPLE,28),(861,'v1027 车心为 (3.16, 15.80) m。',INK,24),
      (911,'纵坐标超过出口，横向已在狭口以外。',INK,24),(961,'倒行 28 步、1.12 m，回到 v999 的姿态。',MUTED,24),
      (1053,'v1090 → 1098   在旧枢纽停住',RED,28),(1110,'回到 v968 的姿态 (3.32, 15.36, +90°)。',INK,24),
      (1160,'连续 8 次未找到可核准前缀，8 步静止。',INK,24),(1210,'末态距目标 2.380 m，航向误差 0°。',RED,25),
      (1290,'两个退离段的扫体支撑均来自实测。',MUTED,23)]
    for y,t,c,size in lines:p.label(1380,y,t,size,c,'Bold' if size>=25 else 'Regular')
    p.label(75,1447,'03   入口与实际分支',31,INK,'Bold')
    p.label(76,1510,'车心仅在 v775–777 位于狭口，最深进入 4.257 cm。v789 实体矩形完全退出，第二次探测未再进入该狭口。',26,INK,'Medium')
    p.label(76,1566,'首次分支预览 +FFF 的四条边与后续许可一致，v808 到达预览终点。第二次预览 −RRR 只匹配前两条边 −R，未到预览终点。',24,MUTED)
    p.label(76,1620,'末 8 帧决策均未获得可用前缀，候选记录共 52 次 hybrid_budget。它们只说明预算内搜索失败。',24,MUTED)
    p.rule(76,1673,2080)
    p.label(76,1731,'可复核范围',29,INK,'Bold')
    p.label(76,1788,'旧轮在 v776 拒绝，新轮开始退离。v777 实姿、点云与可核地图首次不同。前 776 帧中，774 对原始地图与里程消息相同。',24,INK)
    p.label(76,1843,'恢复轮有 1,098 次实体回读、1,097 份授权或拒绝回执。原始 HT 缺 v351、553，连续核验止于 v350。主订阅另缺 v349 的 HT 摘要。',23,MUTED)
    p.label(76,1896,'v1098 仅有末次回读，无同戳地图和导航。未填补缺失帧，未用后续回执推算全程观测增量。',23,MUTED)
    p.rule(76,1940,2080)
    p.label(76,1982,'来源   indoor_door_sensor01 与 indoor_door_recovery01  ·  车体 0.93 × 0.70 m  ·  控制间隔 0.1 s  ·  运动学仿真离线核验',21,MUTED)
    p.save('door_recovery')
    return dict(map=check,labels=len(p.labels),sha256=digest(OUT/'door_recovery.png'))


def far(mask):
    # Integer offsets exactly cover a 0.25 m disk on the 4 cm lattice.
    z=np.zeros((51,51),bool)
    for a in range(-6,7):
        for b in range(-6,7):
            if 16*(a*a+b*b)<=625:
                z|=mask[6+a:57+a,6+b:57+b]
    return ~z


def conditions(g):
    bound=read(D/'bound.json');local=read(D/'recovery01.local.json')
    nominal=read(D/'sensor01.terminal.json')
    sources=read(P/'sources.json')
    require(all(sources[f'src/scout_navigation/scout_navigation/{k}.py']==v
                for k,v in nominal['motion_hashes'].items()),'changed gate geometry')
    act=nominal['headings'][4]['actions']
    require(nominal['goal']==g['terminal']['goal'] and nominal['goal_key']==[29,409,4] and
            {q['action'] for q in act}==set('SFR+-') and
            all([29,421,2,50 if q['action'] in 'FR' else 65] in q['gates'] if q['action']!='S'
                else not q['gates'] for q in act),'necessary motion gates')
    mesh=Path(read(P/'location.json')['mesh'])
    require(digest(mesh)==bound['mesh_sha256']==g['archive']['sources']['mesh_sha256'],'scene digest')
    tri=np.fromfile(mesh,'<f8').reshape(-1,3,3);lo=tri.min(1);hi=tri.max(1)
    centers=(np.arange(-31,32)[:,None]+np.array([29,421]))*.04
    h=.02+bound['per_axis_error_assumption_m']+1e-9
    ok=np.all((lo[:,:2]<=centers[-1]+h)&(hi[:,:2]>=centers[0]-h),axis=1)
    possible=np.zeros((63,63),bool)
    for a,b in zip(lo[ok],hi[ok]):
        m=(centers>=a[:2]-h)&(centers<=b[:2]+h)
        possible |= np.outer(m[:,0],m[:,1])
    lower=far(possible)
    require(near(h,.03) and lower.sum()==bound['channels'][2]['min_far']==663 and
            bound['channels'][2]['reader']==[29,421] and bound['channels'][2]['excluded'] and
            bound['rows_y_far'][7]==[421,612] and lower[:,-12:].all(),'optimistic geometry bound')
    ht={r['stamp_ns']//100000000:r for r in map(json.loads,(P/'audit.jsonl').read_text().splitlines()) if r['topic']=='ht'}
    meta=read(P/'rejection_cdr.json')
    require(local['archive_sha256']==meta['sha256']==g['archive']['sources']['rejection_cdr.zip'] and
            local['missing_ht']==[351,553] and local['current_only'],'input version')
    reader=next(z for z in local['readers'] if z['xy']==[29,421])
    require(reader['k']==2 and reader['ranges']['full_context']==[[658,1097]] and
            reader['ranges']['measured']==[[655,1097]] and reader['counts']['finite']==0 and
            reader['counts']['hard']==reader['counts']['obstacle']==0,'reader history')
    windows=local['original_full_windows_v_far_expired']
    require(len(windows)==440 and [r[0] for r in windows]==list(range(658,1098)) and
            min(r[1] for r in windows)==1083 and max(r[1] for r in windows)==1371 and
            all(not r[2] for r in windows),'window audit')
    checks=[]
    with ZipFile(P/'rejection_cdr.zip') as z:
        for v in [658,776,798,900,1027,1055,1097]:
            a,valid,flags,hsh=grid(z,meta,ht[v])
            ix,iy=[120+round(coord/.04)-q for coord,q in zip(ht[v]['center'],(29,421))]
            require(not valid[ix,iy] and a['me'][ix,iy] and not a['ob'][ix,iy] and
                    not a['hard'][ix,iy] and np.isnan(a['s2'][ix,iy]),'measured but unscored')
            region=np.s_[ix-31:ix+32,iy-31:iy+32]
            origin=((a['me']==1)|((a['ob']==1)&np.isfinite(a['h'])))[region][::-1,::-1]
            actual=far(origin)
            require(actual.sum()==windows[v-658][1] and not a['expired'][ix-25:ix+26,iy-25:iy+26].any()
                    and np.all(actual[lower]),'far count in HT')
            checks.append(dict(v=v,uncovered=int(actual.sum()),ht_sha256=hsh['sha256']))
    require(checks[-1]['uncovered']==1083,'last frame')
    return dict(window='51x51, 4 cm grid, source radius 25 cm',axes='rows descending world y, columns increasing x',
        measured=reader,actual_far_1097=actual.T[::-1].astype(int).tolist(),optimistic_far=lower.T[::-1].astype(int).tolist(),
        observed_sample_checks=checks,max_far=260,bound_far=663,axis_error_assumption_m=.01,
        original_action_gates=[dict(action=a['action'],gates=a['gates']) for a in act],full_windows=windows)


def support_plot(q):
    p=Sheet(2160,1740)
    header(p,'目标前缘有实测支撑，为什么仍然没有方向分',
           '固定终姿为 (1.16, 16.36) m、朝 +y。前缘读取世界格 (29, 421) 的 s2，位置为 (1.16, 16.84) m，距背墙 7 cm。',
           'Indoor 闭环仿真   /   事后核验',TEAL)
    for j,(key,col,title,sub) in enumerate([
        ('actual_far_1097','#B66839','01   v1097 实际观测','原始 HT 局部图中，1,083 格离最近有效高程源超过 25 cm。'),
        ('optimistic_far','#7359A8','02   场景几何给出的下界','允许全部高度的潜在回波，仍至少有 663 格超出 25 cm。')]):
        u=75+1055*j
        p.label(u,259,title,33,INK,'Bold');p.label(u,315,sub,23,MUTED)
        x=u+116;y=412;s=13;side=51*s
        mask=np.array(q[key],bool)
        pal=np.array([rgb('#E4EBEF'),rgb(col)],dtype=np.uint8)
        p.im.paste(Image.fromarray(pal[mask.astype(int)]).resize((side,side),getattr(Image,'Resampling',Image).NEAREST),(x,y))
        p.d.rectangle((x,y,x+side,y+side),outline=FRAME,width=2)
        xy=lambda xx,yy:(x+(xx/.04-3.5)*s,y+(446.5-yy/.04)*s)
        for t in [.4,.8,1.2,1.6,2.0]:
            a=xy(t,0)[0];p.label(a,y+26+side,f'{t:.1f}',20,MUTED,'Medium','mm')
        for t in [16.,16.4,16.8,17.2,17.6]:
            b=xy(0,t)[1];p.label(x-17,b,f'{t:.1f}',20,MUTED,'Medium','rm')
        p.label(x-12,y-27,'y / m',20,MUTED,'Medium','rm')
        p.label(x+side+4,y+side+26,'x / m',20,MUTED,'Medium')
        if j==1:
            wall=xy(0,16.91)[1];p.rule(x,wall,x+side,INK,3)
            p.label(x+side+17,wall,'背墙',22,INK,'Bold')
            p.label(x+side+17,wall+35,'16.91 m',21,MUTED)
        a,b=xy(1.16,16.84)
        p.dot((a,b),10,RED,BG,2)
        p.d.line((a,b,a+58,b+40),fill=RED,width=2)
        p.label(a+69,b+40,'前缘读格',23,RED,'Bold')
        a,b=xy(1.16,16.36);p.dot((a,b),10,BLUE)
        p.label(a+20,b,'目标车心',23,BLUE,'Bold')
        p.d.rectangle((u+87,1162,u+119,1186),fill=col)
        p.label(u+134,1174,'超距格' if not j else '必然超距格',24,INK,'Medium')
        p.d.rectangle((u+383,1162,u+415,1186),fill='#E4EBEF',outline=FRAME)
        p.label(u+433,1174,'其余格' if not j else '未排除有回波支撑的格',23,MUTED)
    p.rule(75,1231,2085)
    p.label(75,1291,'51 × 51 格窗口最多允许 260 格超距，且不能有过期格。两幅图都超过该上限。',30,INK,'Bold')
    p.label(76,1355,'v655–1097 前缘读格共 443 帧具备实测支撑。v658 起有 440 个完整窗口，实际超距 1,083–1,371 格，过期格为 0。',25,INK)
    p.label(76,1411,'前进、倒行或转向进入指定终姿都要读该格。此处没有有效分数，无法与平移 0.50 或转向 0.65 的门槛比较。静止不读取方向分。',24,MUTED)
    p.label(76,1467,'下界按固定场景三角形的水平包围盒计算，假设每个坐标轴的端点误差不超过 1 cm。右图仅作离线解释，未向导航提供真值。',24,MUTED)
    p.label(76,1523,'该条件只适用于本场景、当前地图规则和指定离散终姿。它不能证明物理上无法穿越，也不能代替末次搜索失败的日志。',24,MUTED)
    p.rule(75,1585,2085)
    p.label(76,1644,'来源   indoor_door_recovery01  ·  末张 HT 为 v1097  ·  感知组 door_strip 的局部计数和几何界  ·  两图均为 4 cm 世界格，+y 向上',22,MUTED)
    p.save('door_recovery_gate')
    return dict(labels=len(p.labels),sha256=digest(OUT/'door_recovery_gate.png'))


def main():
    if '--recheck' in sys.argv:
        for name in ('recovery_motion','recovery_geometry'):
            subprocess.run([sys.executable,'-B',str(Path(__file__).with_name(name+'.py'))],check=True)
    m,g=audit()
    a=recovery(m,g)
    q=conditions(g)
    b=support_plot(q)
    out=dict(scope='Measured simulation motion, local map sampling and independent post-hoc geometry only.',
        source_sha256=SRC,comparison=m['comparison'],retreats=m['retreats'],terminal=g['terminal'],
        contact_ranges=g['body']['positive_overlap_ranges'],gate=q,figures=dict(door_recovery=a,door_recovery_gate=b))
    (OUT/'recovery_plot.json').write_text(json.dumps(out,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(out['figures'])


if __name__=='__main__':main()
