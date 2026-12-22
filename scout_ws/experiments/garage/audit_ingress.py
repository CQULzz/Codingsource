#!/usr/bin/env python3
"""Offline audit of fine ingress versus actual command and measured pose.

Only the first successor of each path survives in the original wire record.
Test that successor alone. No later waypoint, HT score or trajectory is filled in.
"""
import argparse
import ast
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from audit_direction import load
from audit_navigation import require
from check_protocol import WS, digest


def motion_function(path):
    # Isolate the actual pure functions to avoid importing Gazebo or creating
    # any ROS entity. The full script is checked against the recorded hash.
    tree = ast.parse(path.read_bytes())
    defs = [x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name in {'wrap','next_motion'}]
    require(len(defs)==2, 'unexpected executor')
    scope = dict(math=math)
    exec(compile(ast.Module(body=defs,type_ignores=[]),str(path),'exec'),scope)
    return scope['next_motion']


def angles(a,b):
    return math.remainder(a-b,math.tau)


def audit(root):
    result,poses,stamps,rows,status,hashes = load(root)
    meta = json.loads((root/'run.json').read_bytes())
    source = meta['code_sha256']
    executor = WS/'src/scout_sim/scripts/execute_path.py'
    engine, = [WS/k for k in source if k.endswith('/scout_navigation/engine.py')]
    for path in (executor,engine,Path(__file__).with_name('tracker.py').resolve()):
        key = str(path.relative_to(WS))
        require(digest(path)==source[key],f'changed deployed source {key}')
        hashes[key]=source[key]
    engine_source=engine.read_text()
    # These diagnostics apply to the original ingress and follower only.
    require('dist(measured[:2], exact[:2]) < 1.e-10' in engine_source and
            'eps = 1e-6' in engine_source and 'i = int(match(start, next_pose))' in engine_source and
            'if remaining > 1.e-5:' in executor.read_text() and
            'if abs(error) < 1.e-6:' in executor.read_text(), 'other motion tolerances')
    next_motion = motion_function(executor)
    events = [json.loads(s) for s in (root/'navigation.jsonl').read_bytes().splitlines()]
    paths = {e['stamp_ns']:e for e in events if e['topic']=='path'}
    goal = result['target']
    first = next((i for i,s in enumerate(status) if s['ok'] and not s['intermediate']
                  and not s['at_final_goal'] and s.get('planned_end') and
                  math.dist(s['planned_end'],goal)<1.e-6),None)
    if first is None:
        return dict(run=root.name,hashes=hashes,first_final_route_v=None,mission_passed=result['mission_passed'])
    trace=[]
    for i in range(first,len(rows)-1):
        s, prev, after = status[i], rows[i], rows[i+1]
        path = paths[stamps[i]]
        pose = prev['odom_xyyaw']
        dx = math.dist(pose[:2],[k*.04 for k in s['grid_root'][:2]])
        item = dict(authorized_v=i+1,observed_v=i+2,ok=s['ok'],status=s['status'],
                    revalidated=s['revalidated'],ingress=s['ingress'],word_start=s['word'][:8],
                    gap_to_root_m=dx,measured_xyyaw=pose,source_version=after['source_version'],
                    actual_signed_m=after['signed_m'],actual_turn_rad=after['turn_rad'],
                    measured_yaw_change=angles(after['yaw'],prev['yaw']),
                    actual_displacement_m=math.dist(after['odom_xyz'],prev['odom_xyz']),
                    actual_xyyaw=after['odom_xyyaw'])
        if path.get('next_xy') is not None:
            next_pose = [*path['next_xy'],path['next_yaw']]
            require(math.dist(path['start'][:2],pose[:2])<1.e-7 and
                    abs(angles(path['start_yaw'],pose[2]))<1.e-7,'inconsistent path start')
            c = math.cos(prev['pitch'])
            idx,step,turn = next_motion(pose,[next_pose],0,float(meta['arguments']['sim_speed'])*c,
                                        float(meta['arguments']['sim_turn_rate']))
            skipped = idx==1
            # The tracker decodes planar quaternion yaw using 2*atan2, the
            # monitor uses atan2 of the rotation matrix. Allow round-off.
            direction_match = (abs(angles(turn,after['turn_rad']))<1.e-10 and
                               abs(step/c-after['signed_m'])<1.e-8) if not skipped else None
            gap = math.dist(pose[:2],next_pose[:2])
            post_yaw = abs(angles(after['yaw'],next_pose[2]))
            item.update(next_path_xyyaw=next_pose,first_target_gap_m=gap,
                        first_target_yaw_error=abs(angles(next_pose[2],pose[2])),
                        first_target_skipped_by_executor=skipped,
                        first_target_predicts_actual_command=direction_match,
                        after_yaw_gap_to_first_target=post_yaw,
                        after_yaw_matches_first_at_1e6=post_yaw<=1.e-6,
                        after_yaw_matches_previous_at_1e6=abs(angles(after['yaw'],pose[2]))<=1.e-6,
                        next_path_target_inside_execution_tolerance=gap<=1.e-5,
                        next_path_target_outside_ingress_tolerance=gap>=1.e-10)
        trace.append(item)
    tail=rows[first:]
    turn = [r['turn_rad'] for r in tail[1:]]
    absolute = [abs(a) for a in turn]
    skipped = [s for s in trace if s.get('first_target_skipped_by_executor')]
    reverse = [s for s in skipped if s['word_start'].startswith('R')]
    rebuilt = [s for s in trace if not s['revalidated']]
    maximum = max(math.dist(r['odom_xyz'],tail[0]['odom_xyz']) for r in tail)
    return dict(run=root.name,hashes=hashes,mission_passed=result['mission_passed'],
                first_final_route_v=first+1,first_final_route_pose=tail[0]['odom_xyyaw'],
                first_final_route_ingress=status[first]['ingress'],remaining_m=result['remaining_m'],
                final_status=status[-1]['status'],frames=len(rows),feedback_steps=len(trace),
                issued_status_counts=Counter(t['status'] for t in trace),
                next_command_nonzero_turns=sum(x!=0. for x in turn),
                opposite_turn_pairs=sum(a*b<0. for a,b in zip(turn,turn[1:])),
                min_abs_turn_rad=min(absolute,default=None),max_abs_turn_rad=max(absolute,default=None),
                abs_turn_sum_rad=sum(absolute),net_turn_rad=sum(turn),
                translations=sum(q['signed_m']!=0. for q in tail[1:]),
                total_abs_translation_m=sum(abs(q['signed_m']) for q in tail[1:]),
                maximum_measured_displacement_m=maximum,distinct_xyz=len({tuple(q['odom_xyz']) for q in tail}),
                motion_rejections=sum(not x['ok'] for x in trace),
                first_target_skipped=len(skipped),skipped_reverse_targets=len(reverse),
                skipped_reverse_gap_m=sorted({x['first_target_gap_m'] for x in reverse}),
                skipped_reverse_followed_by_yaw_mismatch=sum(not x['after_yaw_matches_first_at_1e6'] and
                    not x['after_yaw_matches_previous_at_1e6'] for x in reverse),
                first_target_predicts_actual_command=sum(x.get('first_target_predicts_actual_command') is True for x in trace),
                non_skipped_mismatches=sum(x.get('first_target_predicts_actual_command') is False for x in trace),
                new_plan_root_gaps_m=sorted({x['gap_to_root_m'] for x in rebuilt}),
                scope='From the first authorized route to final goal. Only the retained first successor '
                      'was submitted to the original next_motion helper. A skipped successor says nothing '
                      'about unrecorded later points. Actual commands, poses and yaw changes are measured. '
                      'This does not assign a private planner branch or use synthetic motion or HT.',
                trace=trace)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run',type=Path)
    print(json.dumps(audit(cli.parse_args().run),indent=2,allow_nan=False))
