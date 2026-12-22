"""Reconstruct first measured world cells from every recorded indoor_explorewire01 GridMap.
Run offline from scout_ws. No ROS context, inference, simulator or ground-truth map.
"""
import hashlib
import json
from math import dist, isclose, hypot, cos, sin
import sqlite3
from pathlib import Path

import numpy as np
from PIL import Image
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from draw import WS, OUT, Page, INK, MUTED, ACCENT, TRACK, GOAL, S, require, sha, rgb

ROOT=WS/'evidence/sim/indoor_explorewire01'
DB=ROOT/'observations/observations_0.db3'
DEST='coverage_indoor_explorewire01'
STEP=100_000_000
PREV,NEW,EMPTY,PRIOR='#9DB6C5','#00766A','#F2F5F7','#7B4D98'
STOPS=(1,22,42,79)
# Grids in integer world coordinates, including every cell of every recorded window.
XMIN,YMAX,N=-120,133,279
SIZE=N*3

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(262144),b''):
            h.update(b)
    return h.hexdigest()

def stream(db,topic,cls):
    sql="""SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id
           WHERE t.name=? AND t.serialization_format='cdr' ORDER BY m.id"""
    for (blob,) in db.execute(sql,(topic,)):
        yield deserialize_message(blob,cls)

def read():
    traj=[json.loads(l) for l in (ROOT/'trajectory.jsonl').read_text().splitlines()]
    sweep=json.loads((ROOT/'sweep.json').read_text())
    require(sweep['trajectory_sha256']==sha(ROOT/'trajectory.jsonl') and sweep['poses']==len(traj)==80,'sweep source')
    require(all(t['stamp_ns']==k*STEP and (k==1 or t['source_plan_ns']==t['nav_ack_ns']==(k-1)*STEP)
                for k,t in enumerate(traj,1)),'execution stamps')
    log=[json.loads(l) for l in (ROOT/'audit.jsonl').read_text().splitlines()]
    audit={x['stamp_ns']:x for x in log if x['topic']=='ht'}
    reported=[x['result'] for x in log if x['topic']=='navigation_status']
    first=np.zeros((N,N),dtype='uint8')
    frames=[]
    with sqlite3.connect(DB.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA query_only=ON')
        nav=[json.loads(m.data) for m in stream(db,'/scout/navigation_status',String)]
        require(len(nav)==len(reported)==len(audit)==79 and nav==reported, 'navigation wire/audit mismatch')
        for i,g in enumerate(stream(db,'/scout/ht',GridMap),1):
            stamp=g.header.stamp.sec*10**9+g.header.stamp.nanosec
            p,q=g.info.pose.position,g.info.pose.orientation
            r,t=nav[i-1],traj[i-1]
            require(stamp==i*STEP==r['stamp_ns']==r['map_ns']==t['stamp_ns'] and r['version']==i,'sync')
            require(dist(t['odom_xyyaw'],r['measured_pose'][:3])<1e-6,'entity/plan pose')
            require(g.header.frame_id=='map' and (q.x,q.y,q.z,q.w)==(0.,0.,0.,1.) and
                    (g.outer_start_index,g.inner_start_index)==(0,0) and g.info.resolution==S,'map geometry')
            x,y=round(p.x/S),round(p.y/S)
            require(max(abs(x*S-p.x),abs(y*S-p.y))<1e-7 and max(abs(p.x-t['x']),abs(p.y-t['y']))<=S/2+1e-6,'map registration')
            layer=g.data[g.layers.index('me')]
            require([(d.label,d.size,d.stride) for d in layer.layout.dim]==
                    [('column_index',241,241**2),('row_index',241,241)] and layer.layout.data_offset==0,'wire layout')
            mask=np.asarray(layer.data).reshape((241,241),order='F')
            require(((mask==0)|(mask==1)).all() and int(mask.sum())==audit[stamp]['me'],'me count')
            ii,jj=np.nonzero(mask)
            col=x+120-ii-XMIN
            row=YMAX-(y+120-jj)
            require(col.min()>=0 and row.min()>=0 and max(row.max(),col.max())<N,'outside canvas')
            new=first[row,col]==0
            first[row[new],col[new]]=i
            count=int(np.count_nonzero(first))
            area=round(count*S**2,4)
            require(count==r['measured_cells'] and isclose(area,r['measured_m2'],abs_tol=1e-7),'union mismatch')
            require(r['prior_cells']==17393 and r['continuation_trials']==0 and not r['verified_continuations'],'strategy changed')
            frames.append(dict(frame=i,stamp_ns=stamp,grid_center_xy_m=[p.x,p.y],me=int(mask.sum()),
                               newly_measured=int(new.sum()),union_cells=count,measured_m2=area,
                               reported_measured_m2=r['measured_m2'],decision_id=r['decision_id']))
    require(len(frames)==79 and traj[79]['state']=='reached','recording bounds')
    segments=[]
    for idx,(start,end) in enumerate(zip(STOPS,STOPS[1:]),1):
        goal=nav[start-1]['target']
        arrival=(22,42,80)[idx-1]
        require(all(q['decision_id']==idx and q['target']==goal for q in nav[start-1:arrival-1]),'goal interval')
        require(traj[arrival-1]['state']=='reached' and dist(traj[arrival-1]['odom_xyyaw'],goal)<1e-6,'arrival')
        added=int(((first>start)&(first<=end)).sum())
        require(added==frames[end-1]['union_cells']-frames[start-1]['union_cells'],'segment difference')
        segments.append(dict(id=idx,selected_s=start/10,ht_end_s=end/10,reached_s=arrival/10,
                             target_m_rad=goal,bootstrap=nav[start-1]['bootstrap'],
                             unvisited=nav[start-1]['exploration_choice']['unvisited'],
                             added_cells=added,added_m2=round(added*S*S,4),total_m2=frames[end-1]['measured_m2']))
    report=dict(trial=ROOT.name,sqlite_sha256=digest(DB),source=str(DB.relative_to(WS)),
                script_sha256=sha(Path(__file__)),trajectory_sha256=sweep['trajectory_sha256'],
                audit_sha256=sha(ROOT/'audit.jsonl'),verified_frames=len(frames),frames=frames,segments=segments,
                metric='Union of measured support (me) in integer world XY. No prior or predicted cells added.',
                map_ij='world cell = (round(cx/0.04)+120-i, round(cy/0.04)+120-j); CDR index j*241+i',
                area_m2_per_cell=S*S,extent_cell_centers=[XMIN,XMIN+N-1,YMAX-N+1,YMAX],
                initial_m2=frames[0]['measured_m2'],final_m2=frames[-1]['measured_m2'],
                new_m2=round(sum(d['added_m2'] for d in segments),4),
                max_radius_m=max(hypot(t['x'],t['y']) for t in traj),
                prior_radius_m=3,continuation_trials=0,actual_distance_m=sweep['distance_m'],
                note='No HT or navigation status at 8.0 s. Third interval measured through 7.9 s only.')
    return first,traj,report

def render(first,traj,report):
    p=Page(2860,1835)
    p.label(78,70,'Indoor  |  连续三个探索目标带来了哪些新增观测？',55,INK,'Bold')
    p.label(2780,74,'SCOUT   /   indoor_explorewire01',35,ACCENT,'Bold','rm')
    p.label(80,151,'Gazebo 实体轨迹与原始 GridMap 逐帧对齐，按世界格首次直测时间着色。三图使用同一窗口，面积按 0.04 m × 0.04 m 的格子去重。',32,MUTED)
    p.rule(80,204,2780)
    p.key(81,258,NEW,'本段首次直测',30)
    p.key(415,258,PREV,'本段开始时已测',30)
    p.key(789,258,EMPTY,'截至该时刻无直测支撑记录',30)
    for i in range(3):
        p.rule(1367+26*i,258,1381+26*i,PRIOR,5)
    p.label(1456,258,'起点 3 m 先验边界',30,MUTED)
    p.rule(1905,258,1971,TRACK,7)
    p.label(1993,258,'已执行轨迹',30,MUTED)
    p.dot((2316,258),16,GOAL,'white',3)
    p.label(2347,258,'本段目标与终向',30,MUTED)
    for idx,(start,end,left,s) in enumerate(zip(STOPS,STOPS[1:],(106,1034,1962),report['segments']),1):
        top=450
        def pixel(x,y):
            return (left+round(3*(x/S-XMIN))+1,top+round(3*(YMAX-y/S))+1)
        canvas=np.full((N,N,3),rgb(EMPTY),dtype='uint8')
        canvas[(first>0)&(first<=start)]=rgb(PREV)
        canvas[(first>start)&(first<=end)]=rgb(NEW)
        p.label(left,342,f'目标 {idx}   /   {start/10:.1f}–{end/10:.1f} s',38,INK,'Bold')
        p.label(left+SIZE,342,f"新增 {s['added_m2']:.4f} m²",36,ACCENT,'Bold','rm')
        p.label(left,407,f"累计 {s['total_m2']:.4f} m²",29,MUTED,'Medium')
        p.label(left+SIZE,407,f"本段新增 {s['added_cells']:,} 格",28,MUTED,'Medium','rm')
        p.im.paste(Image.fromarray(canvas).resize((SIZE,SIZE),getattr(Image,'Resampling',Image).NEAREST),(left,top))
        p.d.rectangle((left-1,top-1,left+SIZE,top+SIZE),outline='#9BAEB9',width=2)
        for tick in range(-4,7,2):
            x,y=pixel(tick,0)
            p.d.line((x,top+SIZE,x,top+SIZE+8),fill=MUTED,width=2)
            p.label(x,top+SIZE+31,tick,25,MUTED,'Regular','mm')
        for tick in range(-4,5,2):
            x,y=pixel(0,tick)
            p.rule(left-9,y,left,MUTED)
            p.label(left-16,y,tick,25,MUTED,'Regular','rm')
        p.label(left+SIZE/2,top+SIZE+70,'x / m',26,MUTED,'Medium','mm')
        p.label(left-12,top-21,'y / m',24,MUTED,'Medium','rm')
        box=pixel(-3,3)+pixel(3,-3)
        for angle in range(0,360,6):
            p.d.arc(box,angle,angle+3.7,fill=PRIOR,width=4)
        route=[pixel(t['x'],t['y']) for t in traj[:end]]
        for c,width in [('white',13),(TRACK,7)]:
            p.d.line(route,fill=c,width=width,joint='curve')
        p.dot(route[0],8,'white',TRACK,4)
        for past in report['segments'][:idx-1]:
            p.dot(pixel(*past['target_m_rad'][:2]),8,TRACK,'white',2)
        gx,gy,yaw=s['target_m_rad']
        x,y=pixel(gx,gy)
        for c,w,head in [('white',10,22),(GOAL,6,18)]:
            p.arrow((x,y),(x+48*cos(yaw),y-48*sin(yaw)),c,w,head)
        p.dot((x,y),14,GOAL,'white',4)
        p.label(left,1426,f'目标位置  ({gx:.2f}, {gy:.2f}) m',30,INK,'Medium')
        p.label(left+SIZE,1426,f"{s['reached_s']:.1f} s 到达",30,INK,'Medium','rm')
    p.rule(80,1493,2780)
    p.label(80,1557,'首帧已测 3.8112 m²，后续新增 32.6736 m²。79 帧直测并集均与导航记录吻合。',37,INK,'Bold')
    p.label(80,1633,'每段新增按结束与开始时的累计直测格数之差计算。前两段的结束帧也是下一次选点帧。第 80 帧仅确认到达，实测面积截至 7.9 s。',30,MUTED)
    p.label(80,1700,f"车心距起点最远 {report['max_radius_m']:.3f} m，始终位于 3 m 先验内。先验本身不计入实测面积。未尝试后继规划，无法判断双目标策略的收益。",30,MUTED)
    p.label(80,1770,'横轴向右为 +x，纵轴向上为 +y。蓝线连接实测位姿，红色箭头表示目标朝向。首次观测图不表示当前可通行区域。',28,MUTED)
    p.label(2780,1770,'离线数据图  ·  非 RViz 截图',27,INK,'Medium','rm')
    p.save(DEST)

if __name__=='__main__':
    first,traj,report=read()
    render(first,traj,report)
    report['png_sha256']=sha(OUT/(DEST+'.png'))
    (OUT/(DEST+'.json')).write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(report['segments'])
