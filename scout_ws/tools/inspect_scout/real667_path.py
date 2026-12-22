"""Recover the geometry of the sole published route in a fixed real sensor replay.

From scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/real667_path.py
audit() is read-only. No new planning, ROS, controller, simulated motion or inference.
"""
from collections import Counter
import gzip
from hashlib import sha256
import json
from math import atan2, dist, pi, remainder, tau
from pathlib import Path
import sys

import numpy as np
from garage_hits import CDR, check, digest
from door_run import aligned

WS=Path(__file__).resolve().parents[2]
ROOT=WS/'evidence/perception/real_second_full.vX2DyW3E'
OUT=WS/'evidence/visual/real667_path.json'
sys.path.insert(0,str(WS/'src/scout_navigation'))
from scout_navigation import lattice as T
from scout_navigation.motion import geometry, template, centre
from scout_navigation.terrain import world
sys.path.pop(0)


def recorded(name):
    return json.loads((ROOT/name).read_text())


def provenance():
    ledger=recorded('completed.json')
    input_hashes=ledger['raw_transcript_sha256'].copy()
    for file,h in input_hashes.items():
        check(digest(ROOT/file)==h,'source mismatch '+file)
    saved=recorded('sources.json')
    used={}
    for key in ('motion','terrain','lattice','roadmap','engine','connect','node','storage'):
        rel=f'src/scout_navigation/scout_navigation/{key}.py'
        src=ROOT/'nav_03e7c3b'/rel
        check(digest(src)==saved[rel],'archived source mismatch '+key)
        if key in ('motion','terrain','lattice'):
            check(digest(Path(sys.modules['scout_navigation.'+key].__file__))==saved[rel],
                  'imported geometry mismatch '+key)
        used[rel]=saved[rel]
    for key in ('completed.json','grid_0198.cdr.gz','grid_0199.cdr.gz','withdrawal.json'):
        input_hashes[key]=digest(ROOT/key)
    return ledger,input_hashes,used


def snapshot(capture,ht):
    """Read a saved little-endian GridMap directly, with native [-x,-y] axes."""
    raw=gzip.decompress((ROOT/f"grid_{capture['frame']:04}.cdr.gz").read_bytes())
    check(sha256(raw).hexdigest()==capture['sha256'],'GridMap SHA')
    c=CDR(raw,capture['ns'])
    dims=[c.number('d') for _ in range(10)]
    check(dims==[.04,9.64,9.64,*ht['center'],0.,0.,0.,1.],'grid geometry')
    keys=[c.string() for _ in range(c.number('I'))]
    basic=[c.string() for _ in range(c.number('I'))]
    check(keys==ht['layers'] and basic==['h'] and c.number('I')==len(keys)==15,'layer metadata')
    layers={}
    for key in keys:
        layout=[(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
        check(layout==[('column_index',241,58081),('row_index',241,241)] and
              c.number('I')==0 and c.number('I')==58081,'layer layout')
        layers[key]=np.frombuffer(c.take(58081*4),dtype='<f4').reshape(241,241).T
    check(c.number('H')==c.number('H')==0 and c.at==len(c.data),'grid buffer offset')
    for key in ('me','ph','v','ob','hard','fresh'):
        a=layers[key]
        check(np.all((a==0)|(a==1)) and int(a.sum())==ht[key],'map flag '+key)
    check(np.array_equal(layers['me'],layers['ph']),'physical mask')
    valid=(layers['me']==1)&(layers['ph']==1)&(layers['v']==1)&(layers['ob']==0)
    check(int(valid.sum())==capture['scored']==ht['all_eight_valid'],'validity count')
    for i in range(8):
        a=layers['s'+str(i)]
        check(np.array_equal(np.isfinite(a),valid) and np.all((a[valid]>=0)&(a[valid]<=1)),'invalid channel')
    cx,cy=[120+round(t/T.S) for t in ht['center'][:2]]
    def index(q):
        i,j=cx-q[0],cy-q[1]
        check(0<=i<241 and 0<=j<241,'reader outside current crop')
        return i,j
    def support(q):
        ij=index(q)
        return bool(layers['me'][ij] and not layers['ob'][ij] and not layers['hard'][ij])
    def read(g):
        ij=index(g)
        return (float(layers['s'+str(g[2])][ij]) if valid[ij] else None,
                bool(layers['fresh'][ij]))
    def flags(q):
        ij=index(q)
        return [int(layers[k][ij]) for k in ('me','ph','v','ob','hard','fresh')]
    return support,read,flags


def ingress(n):
    """The logged three-symbol connectors each have a single, short pivot at either end."""
    p=n['measured_pose'][:3]
    x,y,yaw=p
    end=list(world(n['grid_root']))
    w=n['ingress']
    check(w in ('+F+','-R+'),'unrecognized measured connector')
    dx,dy=end[0]-x,end[1]-y
    course=remainder(atan2(dy,dx)+(pi if w[1]=='R' else 0.),tau)
    angles=[remainder(course-yaw,tau),remainder(end[2]-course,tau)]
    for sign,a in zip(w[::2],angles):
        check(0<abs(a)<=pi/2 and sign==('+' if a>0 else '-'),'signed turn')
    return dict(word=w,path=[p,[x,y,course],[*end[:2],course],end],rotation_rad=angles,
                signed_m=dist(p[:2],end[:2])*(1 if w[1]=='F' else -1),
                grid_root=n['grid_root'],published_in_local_path=bool(n['path_poses']))


def expand(n,local,coarse):
    bridge=ingress(n)
    path=bridge['path'].copy()
    word=n['word']
    check(word.startswith(bridge['word']) and not n['terminal_word'] and
          n['connectors']==['primitives','primitives'] and not n['revalidated'],'route decomposition')
    u=tuple(n['grid_root'])
    check(aligned(world(u),path[-1]),'ingress root')
    keys=[]
    bodies=[]
    for i,s in enumerate(word):
        if i<3:
            a,b=path[i:i+2]
            action=(dist(a[:2],b[:2]),remainder(b[2]-a[2],tau))
            body,gates=geometry((0.,0.),(*a,0),action)
        else:
            x,y,h,_=u
            stencil,readers,_=template(h,s)
            body={(x+dx,y+dy) for dx,dy in stencil}
            gates={(x+dx,y+dy,k,z) for dx,dy,k,z in readers}
            u=T.next_state(u,s)
            path.append(list(world(u)))
        keys.append(gates)
        bodies.append(body)
    length=sum(dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
    check(len(path)==local['poses']==n['path_poses']==len(word)+1==46
          and abs(length-local['length_xy_m'])<1e-10 and round(length,5)==n['path_m']
          and aligned(path[-1],n['planned_end']),'local path replay')
    for event,start in [(local,0),(coarse,3)]:
        check(aligned([*event['start'][:2],event['start_yaw']],path[start]) and
              aligned([*event['end'][:2],event['end_yaw']],path[-1]),'recorded endpoints')
    check(coarse['poses']==3 and n['good_arcs']==2,'two materialized segments')
    # Each global waypoint is a segment end of the same lattice word. The
    # global Path is a chord polyline, not the travelled primitive length.
    candidates=[]
    for i in range(4,len(path)-1):
        total=dist(path[3][:2],path[i][:2])+dist(path[i][:2],path[-1][:2])
        if abs(total-coarse['length_xy_m'])<1e-9:
            candidates.append(i)
    check(candidates==[18,19,20] and len({tuple(path[j][:2]) for j in candidates})==1,'global XY ambiguous')
    return path,keys,bodies,bridge,candidates


def audit():
    ledger,hashes,sources=provenance()
    with (ROOT/'capture.jsonl').open() as f:
        header,*captures=map(json.loads,f)
    with (ROOT/'replay.jsonl').open() as f:
        events=list(map(json.loads,f))
    by_topic={name:[e for e in events if e['topic']==name]
              for name in ('odom','path','global_path','navigation_status','ht','roadmap')}
    nav=[e['result'] for e in by_topic['navigation_status']]
    check(len(nav)==len(captures)==header['count']==ledger['same_stamp_acks']==667
          and all(len(group)==667 for group in by_topic.values()),'stream length')
    check(not any(e['topic']=='execution_status' for e in events),'unexpected controller data')
    rows=[]
    for i,(n,c) in enumerate(zip(nav,captures,strict=True),1):
        t=c['ns']
        od,p,g,ht=(by_topic[k][i-1] for k in ('odom','path','global_path','ht'))
        check(all(e['stamp_ns']==t and e['frame']=='map' for e in (od,p,g,ht))
              and n['version']==c['frame']==i and t==n['stamp_ns']==n['map_ns']==n['plan_ns']
              and n['prior_cells']==0 and n['status']==c['state'] and n['ok']==c['ok']==bool(p['poses'])==bool(g['poses'])
              and n['path_poses']==p['poses']==c['poses'] and n['path_m']==c['path_m'],'cross-topic frame mismatch')
        check(aligned(n['measured_pose'],[*od['xyz'][:2],od['yaw']]) and
              dist(od['xyz'],[line[3] for line in c['base'][:3]])<1e-8,'measured and captured odometry')
        rows.append(dict(frame=i,stamp_ns=t,pose=n['measured_pose'][:3],odom_xyz=od['xyz'],
                         status=n['status'],ingress_accepted=c['ingress'],body_cells=c['body'],
                         missing=c['missing'],locked=c['locked'],ok=n['ok']))
    check([r['frame'] for r in rows if r['ok']]==[198],'unexpected extra path')
    old,new=nav[197:199]
    check(old['auto_locked'] and not nav[196]['auto_locked'] and old['requested_goal']==new['requested_goal']
          and new['status']=='hybrid_budget' and new['stats']['hybrid_calls']==5 and new['why'] is None
          and new['changes']=={'rechecked':1,'withdrawn':1} and not new['word']
          and captures[198]['ingress'] and not captures[198]['missing'],'transition')
    wire={k:by_topic[k][197:199] for k in ('path','global_path')}
    path,readers,bodies,bridge,candidates=expand(old,wire['path'][0],wire['global_path'][0])
    gates=set.union(*readers)
    body=set.union(*bodies)
    required=body|{g[:2] for g in gates}|{centre(g) for g in gates}
    check(len(body)==len(required)==old['swept_measured_cells']==old['swept_support_cells']==2061 and
          len(gates)==old['scored_gates']==old['directional_gates']==116,'published geometry')
    first,last=[snapshot(captures[i],by_topic['ht'][i]) for i in (197,198)]
    check(all(first[0](q) and last[0](q) for q in required),'support gap on old path')
    body_xy=[list(q) for q in sorted(body)]
    body_flags=dict(columns=['me','ph','v','ob','hard','fresh'],
                    frame198=[first[2](q) for q in body_xy],frame199=[last[2](q) for q in body_xy],
                    order='与 body_cells_xy 逐行对应。按世界格 x、y 升序排列，乘 0.04 为格心位置（米）。')
    body_index={tuple(q):j for j,q in enumerate(body_xy)}
    records=[]
    lost=set()
    for key in sorted(gates):
        x,y,k,z=key
        a,b=first[1](key),last[1](key)
        check(a[0] is not None and b[0] is not None and a[0]>=z/100,'missing or invalid original gate')
        changed=b[0]<z/100
        if changed:
            lost.add(key)
        records.append(dict(key=list(key),xy_m=[x*T.S,y*T.S],threshold=z/100,
                            score198=a[0],score199=b[0],fresh198=a[1],fresh199=b[1],failed199=changed,
                            actions_1based=[i+1 for i,s in enumerate(readers) if key in s]))
    margin=min(r['score198']-r['threshold'] for r in records)
    check(abs(margin-old['gate_margin'])<1e-9,'minimum score margin')
    failed=[i+1 for i,r in enumerate(readers) if lost&r]
    check(len(lost)==30 and failed==list(range(19,31)),'old actions failing on new map')
    # Check the separate perception audit only after deriving the findings.
    ext=recorded('withdrawal.json')
    check(ext['wire']==wire and ext['unsupported_cells']==0 and ext['gate_count']==len(records)
          and ext['failing_gate_count']==len(lost) and
          [v['index_1based'] for v in ext['failed_old_actions']]==failed,'separate audit disagreement')
    for e in ext['gate_losses']:
        before=e['before']
        k=(*before['cell'],before['k'],round(before['threshold']*100))
        check(k in lost and first[1](k)[0]==before['score'] and last[1](k)[0]==e['after']['score'],
              'other audit reader mismatch')
    # Only a retrospective restriction on the heading. This does not feed
    # frame 199 information back into the reconstructed frame 198 path.
    split=[]
    for j in candidates:
        denied=[any(3<i<=j for i in failed),any(i>j for i in failed)]
        split.append(dict(after_action=j,pose=path[j],edges_with_low_gate=denied,
                          consistent_with_one_withdrawal=sum(denied)==1))
    unique,=[s for s in split if s['consistent_with_one_withdrawal']]
    v=unique['after_action']
    actions=[]
    for i,s in enumerate(old['word']):
        a,b=path[i:i+2]
        actions.append(dict(index_1based=i+1,cmd=s,segment='ingress' if i<3 else 'lattice',
                            from_pose=a,to_pose=b,translation_m=dist(a[:2],b[:2]),
                            rotation_rad=remainder(b[2]-a[2],tau),body_cells=len(bodies[i]),
                            body_indices_0based=sorted(body_index[q] for q in bodies[i]),
                            failed_gates_199=[list(key) for key in sorted(lost&readers[i])]))
    return dict(run=ROOT.name,frame_id='map',pose_units=['m','m','rad'],resolution_m=T.S,
                recorded=dict(wire=wire,nav198=old,nav199=new,
                              original_path_interior_poses_saved=False,original_global_midpoint_saved=False,
                              original_roadmap_marker_coordinates_saved=False),
                rows=rows,path=path,actions=actions,global_xy=[path[i][:2] for i in (3,candidates[0],-1)],
                body_cells_xy=body_xy,body_masks=body_flags,
                ingress198=bridge,ingress199=ingress(new),goal=old['requested_goal'],
                geometry=dict(local_poses=len(path),length_xy_m=wire['path'][0]['length_xy_m'],
                              global_length_xy_m=wire['global_path'][0]['length_xy_m'],
                              ingress_actions=3,lattice_actions=42,scored_gates=len(gates),
                              measured_body_cells=len(body),min_margin_198=margin),
                global_midpoint=dict(xy_m=path[candidates[0]][:2],
                    candidates_from_198=[dict(after_action=j,pose=path[j]) for j in candidates],
                    scope='第198帧局部路径展开点中，满足全局三点折线长度的中间位置唯一，但该位置有三个候选航向。原始全局中间路点未保留。'),
                retrospective_only=dict(split_checks=split,inferred_pose_using_199=unique['pose'],
                    after_action_using_199=v,
                    assumptions=['运行时采用散列一致的冻结版 Roadmap.refresh 与 Layer.replay 规则。',
                                 '第198帧的两个有效图边正是已选路径的两个连续原语段，且各复核一次。',
                                 '第199帧以同一地图和原门限完整复核旧边，任一方向低分足以撤回该边。'],
                    scope='若上述条件成立，后两个分界均会使两条边出现低分，与只撤回一条的记录矛盾，可事后推定分界在第18个动作后。原日志未保存撤回边的编号。此推断不参与第198帧路径展开或门限检查。'),
                failure_actions=failed,readers=records,
                next_frame=dict(elapsed_ms=(new['stamp_ns']-old['stamp_ns'])/1e6,
                  measured_displacement_m=dist(path[0][:2],new['measured_pose'][:2]),
                  old_required_cells=len(required),lost_support=0,lost_score=0,
                  low_gates=len(lost),low_distinct_cells=len({q[:2] for q in lost}),
                  low_by_threshold=dict(Counter(str(g[3]/100) for g in lost)),
                  first_failed_action=actions[failed[0]-1],status=new['status'],changes=new['changes'],stats=new['stats'],
                  scope='两次停车支撑和接入均通过。低分使旧路线无法沿用。第199帧另从新实姿接入后搜索，达到混合搜索调用上限，局部与全局路径均清空。原日志没有给出每条新候选边的失败原因。'),
                inputs=hashes,geometry_sources=sources,
                scope='同一实录轨迹的离线核验。rows 为实录位姿，recorded.wire 为发布路径摘要。path 按第198帧实姿、接入、离散动作及当时几何规则复算。第199帧仅复核旧动作的条件和中间航向，不补写历史。未执行规划或控制。')


if __name__=='__main__':
    data=audit()
    OUT.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(OUT)
