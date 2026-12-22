"""Read-only control audit for the four pinned Garage runs. No ROS or planner.

From scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/grade_control.py
Only the main program writes the report. audit() can be called again after closure.
"""
from collections import Counter
from math import atan2, ceil, copysign, cos, dist, hypot, pi, remainder, sin, tau
from pathlib import Path
import json
import shlex

from grade_run import ROOT, NEW, TICK, FILES, check, digest, read, protocol, load, topics, release

OUT=ROOT.parent/'visual/grade_control.json'
WS=ROOT.parents[1]
CONTROL='src/scout_sim/scripts/execute_path.py'
TRACKER='experiments/garage/tracker.py'
XY_EPS,YAW_EPS,ACCEPT_EPS=1e-5,1e-6,1e-5
V=((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
   (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
HEAD=tuple(atan2(y,x) for x,y in V)
WRAP=lambda a:remainder(a,tau)


def close(a,b,eps=1e-7):
    return dist(a[:2],b[:2])<=eps and abs(WRAP(a[2]-b[2]))<=eps


def pose(t):
    return [t['map_x'],t['map_y'],t['yaw']]


def world(u):
    return [u[0]*.04,u[1]*.04,HEAD[u[2]]]


def ingress(start,goal,word):
    """Decode only the already selected direct turn/translation/turn word."""
    z=[list(start)]
    if not word:
        check(close(start,goal,1e-9),'non-lattice start with no bridge')
        return z
    def pivot(target,symbols):
        p=z[-1]
        delta=WRAP(target-p[2])
        if not symbols:
            check(abs(delta)<1e-12,'missing pivot')
            return
        check(len(set(symbols))==1 and symbols[0] in '+-','invalid pivot symbols')
        if (delta>0)!=(symbols[0]=='+'):
            delta-=copysign(tau,delta)
        check(len(symbols)==ceil(abs(delta)/(pi/2)),'split pivot length')
        for _ in symbols:
            z.append([*p[:2],WRAP(z[-1][2]+delta/len(symbols))])
    travel=[i for i,c in enumerate(word) if c in 'FR']
    if travel:
        i,=travel
        dx,dy=goal[0]-start[0],goal[1]-start[1]
        course=WRAP(atan2(dy,dx)+(pi if word[i]=='R' else 0.))
        pivot(course,word[:i])
        d=copysign(hypot(dx,dy),-1 if word[i]=='R' else 1)
        a=z[-1][2]
        z.append([start[0]+d*cos(a),start[1]+d*sin(a),a])
        pivot(goal[2],word[i+1:])
    else:
        pivot(goal[2],word)
    check(close(z[-1],goal,1e-8) and len(z)==len(word)+1,'connector endpoint')
    return z


def decode(n,wire,old,old_word):
    """Decode an issued path. Revalidation drops at most the first old action."""
    w=n['word']
    if not n['ok']:
        check(not w and n['path_poses']==wire['poses']==0,'stale path')
        return [],'empty'
    start=n['measured_pose'][:3]
    if n['revalidated']:
        check(len(old)>=2 and not n['ingress'],'missing predecessor')
        drop=int(close(start,old[1],YAW_EPS))
        check(w==old_word[drop:],'revalidation trim')
        path=[start]+old[1+drop:]
        source='carried_drop_one' if drop else 'carried_same_first'
    else:
        check(not n['terminal_word'] and w.startswith(n['ingress']),'unexpected terminal or ingress')
        x,y,h,_=n['grid_root']
        path=ingress(start,world((x,y,h)),n['ingress'])
        for c in w[len(n['ingress']):]:
            if c in '+-':
                h=(h+(1 if c=='+' else -1))%16
            else:
                check(c in 'FR','invalid direction')
                f=1 if c=='F' else -1
                x+=f*V[h][0]
                y+=f*V[h][1]
            path.append(world((x,y,h)))
        source='new_with_ingress' if n['ingress'] else 'new_lattice'
    length=sum(dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
    check(len(path)==wire['poses']==n['path_poses']==len(w)+1 and
          abs(length-wire['length_xy_m'])<1e-8 and abs(length-n['path_m'])<5.1e-6,'path length and count')
    check(close(path[0],[*wire['start'][:2],wire['start_yaw']],1e-10)
          and close(path[-1],[*wire['end'][:2],wire['end_yaw']],1e-9)
          and close(path[-1],n['planned_end'],1e-9),'published endpoints')
    if len(path)>1:
        check(close(path[1],[*wire['next_xy'],wire['next_yaw']],1e-10),'published first waypoint')
    return path,source


def controller(t,path,word,initial):
    """Reproduce scalar skip tests. No actuation. Points after index one are reconstructed."""
    x,y,yaw=t['odom_xyyaw']
    cy=cos(t['pitch'])
    tested=[]
    for ix in range(initial,len(path)):
        tx,ty,heading=path[ix]
        # Same planar quaternion encoding as the frozen path publisher.
        heading=WRAP(2*atan2(sin(heading/2),cos(heading/2)))
        gap=hypot(tx-x,ty-y)
        target_error=WRAP(heading-yaw)
        d=turn=0.
        skip=False
        if gap>XY_EPS:
            bearing=atan2(ty-y,tx-x)
            reverse=cos(heading-bearing)<0
            error=WRAP(bearing-yaw+(pi if reverse else 0.))
            if abs(error)<YAW_EPS:
                d=(-1 if reverse else 1)*min(.6*cy*.1,gap)/cy
            else:
                turn=copysign(min(.12,abs(error)),error)
        else:
            error=target_error
            skip=abs(error)<YAW_EPS
            if not skip:
                turn=copysign(min(.12,abs(error)),error)
        tested.append(dict(index=ix,symbol=word[ix-1] if ix else None,pose=path[ix],
                           waypoint_source='recorded_and_reconstructed' if ix<=1 or ix==len(path)-1 else 'reconstructed',
                           xy_gap_m=gap,target_yaw_error_rad=target_error,control_error_rad=error,skip=skip))
        if not skip:
            return dict(initial_index=initial,tests=tested,selected=ix,signed_m=d,turn_rad=turn)
    return dict(initial_index=initial,tests=tested,selected=None,signed_m=0.,turn_rad=0.)


def summarize(rows):
    """Intervals are labelled by decision frame. Position change includes the final readback."""
    items=[r for r in rows if r['feedback'] is not None]
    if not items:
        return None
    feedback=[r['feedback'] for r in items]
    start,end=items[0]['pose'],feedback[-1]['pose']
    return dict(first_decision=items[0]['frame'],last_decision=items[-1]['frame'],
                first_feedback=feedback[0]['frame'],last_feedback=feedback[-1]['frame'],intervals=len(items),
                actions=dict(Counter(q['action'] for q in feedback)),start_pose=start,end_pose=end,
                net_xy_m=dist(start[:2],end[:2]),signed_translation_m=sum(q['signed_m'] for q in feedback),
                xy_polyline_m=sum(dist(r['pose'][:2],r['feedback']['pose'][:2]) for r in items),
                surface_path_m=sum(abs(q['signed_m']) for q in feedback),
                xyz_polyline_m=sum(q['xyz_step_m'] for q in feedback),
                abs_turn_rad=sum(abs(q['turn_rad']) for q in feedback),
                signed_turn_rad=sum(q['turn_rad'] for q in feedback),
                net_yaw_rad=WRAP(end[2]-start[2]),
                turn_extrema_rad=[min(q['turn_rad'] for q in feedback),max(q['turn_rad'] for q in feedback)],
                skipped_waypoints=sum(len(r['control']['tests'])-int(r['control']['selected'] is not None) for r in items),
                selected_indices=dict(Counter(str(r['control']['selected']) for r in items)),
                max_recomputed_command_error_m=max(q['command_error_m'] for q in feedback),
                max_recomputed_turn_error_rad=max(q['command_error_rad'] for q in feedback),
                max_readback_error_m=max(q['pose_error_m'] for q in feedback),
                max_readback_yaw_error_rad=max(q['yaw_error_rad'] for q in feedback))


def alternating(rows):
    """Find maximal consecutive pivot runs with sign reversal at every tick."""
    groups=[]
    active=[]
    def finish():
        if len(active)>=2:
            report=summarize(active)
            report.update(sign_reversals=len(active)-1,
                max_abs_turn_rad=max(abs(r['feedback']['turn_rad']) for r in active),
                min_abs_turn_rad=min(abs(r['feedback']['turn_rad']) for r in active),
                first_path_length_xy_m=active[0]['published']['length_xy_m'],
                last_path_length_xy_m=active[-1]['published']['length_xy_m'])
            groups.append(report)
    for r in rows:
        q=r['feedback']
        if not q or q['action']!='pivot':
            finish()
            active=[]
            continue
        if active and active[-1]['feedback']['turn_rad']*q['turn_rad']>=0:
            finish()
            active=[]
        active.append(r)
    finish()
    return groups


def examine(arm):
    """Require the sealed audit, then independently join executor feedback and reconstruct the chosen point."""
    name=arm['name']
    root=ROOT/name
    tr=list(map(json.loads,(root/'trajectory.jsonl').read_bytes().splitlines()))
    streams,exe=topics((root/'navigation.jsonl').read_bytes(),[q['stamp_ns'] for q in tr])
    meta=read(root/'run.json')
    cfg=meta['arguments']
    check([float(cfg[k]) for k in ('sim_speed','sim_turn_rate','sim_step_period')]==[.6,1.2,.1],'controller parameters')
    known={CONTROL:'2cb33d8cdae48c2853ade24d07d4cdcca00842f5810604f9bd91ba8693a189ef',
           TRACKER:'767f2b9b8c004732ffa4b0e47013f7d04e8185463b4258537cfd8e7ea1fc1440'}
    check(all(meta['code_sha256'][key]==value for key,value in known.items()),'different controller')
    check(all(digest(root/file)==arm['input_sha256'][file] for file in ('trajectory.jsonl','navigation.jsonl','run.json')),
          'archive changed after verification')
    rows=[]
    path=[]
    word=''
    previous_selected=None
    first_full=None
    for i,t in enumerate(tr,1):
        ts=t['stamp_ns']
        n=streams['navigation_status'][ts]
        wire=streams['path'][ts]
        old,old_word=path,word
        path,source=decode(n,wire,old,old_word)
        word=n['word']
        full=bool(n['ok'] and not n['intermediate'] and not n['at_final_goal'] and
                  n['planned_end'] and close(n['planned_end'],n['requested_goal']))
        if first_full is None and full:
            first_full=dict(frame=i,stamp_ns=ts,length_xy_m=wire['length_xy_m'],reported_path_m=n['path_m'],
                            pose_count=len(path),word=word,ingress=n['ingress'],pose=pose(t),goal=n['requested_goal'],
                            grid_root=n['grid_root'],root_pose=world(n['grid_root']),expanded_path=path)
        # A route that matches the old route exactly retains its index. Otherwise on_path
        # starts at index 1 if the first pose is already within both acceptance thresholds.
        same=bool(path and path==old and previous_selected is not None)
        initial=previous_selected if same else int(len(path)>1 and close(t['odom_xyyaw'],path[0],ACCEPT_EPS))
        row={k:n[k] for k in ('status','ok','revalidated','intermediate','at_final_goal','prefix_source','ingress',
                               'word','grid_root','planned_end','path_poses','path_m','remaining_goal_m','gate_margin',
                               'swept_measured_cells','swept_prior_cells','scored_gates','prior_gates')}
        row.update(frame=i,stamp_ns=ts,pose=pose(t),xyz_map=t['odom_xyz'],pitch_rad=t['pitch'],
                   full_route=full,published={k:wire[k] for k in ('poses','start','start_yaw','next_xy','next_yaw',
                                               'end','end_yaw','length_xy_m') if k in wire},
                   reconstruction=source,control=None,feedback=None)
        if i<len(tr):
            pred=controller(t,path,word,initial)
            pred['same_route_retained_index']=same
            b=tr[i]
            d,w=b['signed_m'],b['turn_rad']
            motions=[q for q in exe[b['stamp_ns']] if q['nav_ack_ns']==ts and
                     q.get('source_version')==i and q['path_stamp_ns']==ts and
                     close(q['entity_xyyaw'],pose(b),2e-7) and q['state']==b['state']]
            check(b['stamp_ns']==ts+TICK and b['nav_ack_ns']==ts and b['source_version']==i and
                  len(motions)==1,name+f' v{i} missing unique following execution receipt')
            receipt=motions[0]
            actual_action='forward' if d>0 else 'reverse' if d<0 else 'pivot' if w else 'hold'
            if d or w:
                check(n['ok'] and b['source_plan_ns']==ts and
                      receipt['waypoint']==pred['selected'],name+f' v{i} waypoint mismatch')
            else:
                check(pred['selected'] is None,'hold with selected point')
            dx,dy,dz=(b[k]-t[k] for k in ('map_x','map_y','z'))
            pitch,yaw=t['pitch'],t['yaw']
            expected=[d*cos(pitch)*cos(yaw),d*cos(pitch)*sin(yaw),-d*sin(pitch)]
            e=dist((dx,dy,dz),expected)
            dyaw=abs(WRAP(b['yaw']-yaw-w))
            de,we=abs(d-pred['signed_m']),abs(w-pred['turn_rad'])
            check(e<2e-6 and dyaw<1e-7 and de<1e-10 and we<1e-10,name+f' v{i} control/readback discrepancy')
            row.update(control=pred,feedback=dict(frame=i+1,stamp_ns=b['stamp_ns'],pose=pose(b),xyz_map=b['odom_xyz'],
                       source_version=b['source_version'],nav_ack_ns=b['nav_ack_ns'],path_stamp_ns=receipt['path_stamp_ns'],
                       recorded_waypoint=receipt['waypoint'],selected_action_1based=receipt['waypoint'] if d or w else None,
                       selected_symbol=word[receipt['waypoint']-1] if d or w else None,action=actual_action,
                       signed_m=d,turn_rad=w,xyz_step_m=hypot(dx,dy,dz),command_error_m=de,command_error_rad=we,
                       pose_error_m=e,yaw_error_rad=dyaw,state=b['state'],reason=b['reason']))
            previous_selected=pred['selected']
        rows.append(row)
    checks=summarize(rows)
    check(checks['intervals']==len(tr)-1 and abs(checks['xyz_polyline_m']-arm['checks']['xyz_path_m'])<1e-7
          and abs(checks['abs_turn_rad']-arm['checks']['rotation_rad'])<1e-8,'totals mismatch')
    after=rows[first_full['frame']-1:] if first_full else []
    if first_full:
        first_full['after']=summarize(after)
        first_full['later_confirmed_translation']=next((r['feedback']['frame'] for r in after
            if r['feedback'] and r['feedback']['signed_m']),None)
        first_full['reported_full_route_frames']=sum(r['full_route'] for r in rows)
        first_full['full_route_followed_by_translation']=sum(bool(r['full_route'] and r['feedback'] and
                                                              r['feedback']['signed_m']) for r in rows)
    return dict(direction=arm['direction'],profile=arm['profile'],frames=rows,checks=checks,
                first_full=first_full,alternating_pivots=alternating(rows),
                finish=arm['finish'],mission_passed=arm['result']['mission_passed'],
                raw_sha256=arm['input_sha256'],controller_sha256=known,
                final_unexecuted_decision=len(rows),unpaired_control_outputs=0)


def audit():
    plan=protocol()
    scheduled=read(NEW/'four_arm_plan.json')['arms']
    pending,invalid,runs,verified={},{},{},{}
    for item in scheduled:
        name=item['run']
        root=ROOT/name
        missing=[k for k in (*FILES,'protocol_check.json') if not (root/k).is_file() or not (root/k).stat().st_size]
        if missing:
            pending[name]=dict(state='incomplete' if root.is_dir() else 'plan_only',missing=missing)
            continue
        try:
            final=read(root/'protocol_check.json')
            check(final['returncode']==0 and final['command']==shlex.split(item['command']) and
                  final['profile_check']['matches_preparation'],'arm launch or closure mismatch')
            arm=load(name)
            check(final['profile_check']['navigation_sha256']==arm['input_sha256']['navigation.jsonl']
                  and final['pids_started_and_finished_cleanly']==arm['pids_started_and_finished_cleanly']
                  and all(final[k+'_sha256']==arm['input_sha256'][file] for k,file in
                          [('run','run.json'),('finish','finish.log'),('process_log','process.log')]),'sealed hashes')
            runs[name]=examine(arm)
            verified[name]=arm
        except (ValueError,KeyError,TypeError,OSError,IndexError) as exc:
            invalid[name]=str(exc)
    receipt=NEW/'released.json'
    closed=release(receipt,verified,False) if receipt.is_file() and len(verified)==4 else None
    return dict(runs=runs,pending=pending,invalid=invalid,four_arm_release=closed,
                all_four_closed=bool(closed and not pending and not invalid),plan_sha256=plan['plan_sha256'],
                controller=dict(speed_m_s=.6,turn_rate_rad_s=1.2,tick_ns=TICK,
                    waypoint_distance_tolerance_m=XY_EPS,waypoint_yaw_tolerance_rad=YAW_EPS,
                    initial_xy_tolerance_m=ACCEPT_EPS,initial_yaw_tolerance_rad=ACCEPT_EPS,
                    rule='距离不大于 1e-5 米，且目标朝向差绝对值小于 1e-6 弧度时跳过当前点。较远点先按目标朝向判断正倒车，向行驶方向对齐。水平位移按车体俯仰折算为坡面行程。'),
                scope='每组仅核验已关闭的独立仿真归档，不运行控制器或规划器。原始记录留有路径首点、下一点、终点、长度、动作串和下一帧执行回执。中间点由当时接入与栅格动作或上次路径余段复算。'
                      '决策帧 i 的反馈在 i+1，动作编号从 1 起算，停车时回执中的 waypoint 可能是旧值，不计为已选动作。末帧没有下一步反馈。'
                      '交替转向按连续非零原地转角且相邻异号分组。四组释放凭据和四组核验结果齐全前不作组间结论。')


if __name__=='__main__':
    report=audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=1)+'\n')
    print('verified',list(report['runs']),'pending',list(report['pending']),'invalid',report['invalid'])
    if report['invalid']:
        raise SystemExit(1)
