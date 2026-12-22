"""Verify the immutable CPU proof and emit the minimal source list and two proposed profiles."""
import argparse
import ast
import csv
import json
import math
from pathlib import Path
import re
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'price_review'))
from cost_audit import (DST,HERE,ROOT,OUT,PROFILES,REG,compact,sha,read,persist,stable,ledger,EPS)
from planar_reference.price_review import bounded
from planar_reference.four77_adapter.adapter import PATCH
from inputs import NAV, PINS, SEAL
from replay import sources

RUNTIME = ['planar.py','post_smooth/__init__.py','post_smooth/locked.py','post_smooth/sight.py',
           'four77_adapter/__init__.py','four77_adapter/adapter.py','four77_adapter/sight_frame.py',
           'price_review/__init__.py','price_review/bounded.py','price_review/ranked.py']
GOAL = '-7.68,2.88,-0.7853981633974483'


def verify(arm, first, second):
    cases = []
    for folder in (first,second):
        doc=read(folder/'complete.json')
        for p,h in doc['hashes'].items():
            assert sha((folder/p).read_bytes())==h
        manifest=read(folder/'source.json')
        assert sources()==manifest['upstream']['sources'] and manifest['registration']==REG
        assert manifest['proof_sha256']==sha((DST/'equality.json').read_bytes())
        for f,h in manifest['sources'].items():
            assert sha((HERE/f).read_bytes())==h
        lines=list(map(json.loads,(folder/(arm+'.jsonl')).read_bytes().splitlines()))
        summary=read(folder/(arm+'.json'))
        assert ledger(arm,lines)==summary['ledger']
        assert sha(compact(stable(lines)))==summary['content_sha256_no_time']
        cases.append((lines,summary))
    assert stable(cases[0][0])==stable(cases[1][0])
    lines,report=cases[0]
    assert len(lines)==report['last_input']==report['first_permission_or_control_difference']
    assert report['first_path_difference']==28
    cmp=[r['comparison'] for r in lines]
    assert all(c['same_control'] and c['same_permission'] for c in cmp[:-1])
    assert all(c['same_route'] for c in cmp[:27]) and not cmp[27]['same_route']
    assert not cmp[-1]['same_control'] and cmp[-1]['same_permission']
    for rec,control in zip(lines,cmp,strict=True):
        assert all(abs(x-y)<=EPS for x,y in zip(control['candidate_preview'],control['original_issued']))==control['same_control']
        assert rec['sweep']['ok'] and not rec['sweep']['swept_unsupported_cells'] and not rec['sweep']['swept_hard_cells']
        assert rec['sweep']['directional_gates']==rec['sweep']['independent_readers']
        assert rec['verdict']['action_work']['requests']<=16384
    a=lines[27]
    v=a['verdict']
    q=v['direct_search']['queries'][-1]
    path=a['points']
    assert q['stages']['forced_replay']['requests']==len(v['word'])+1
    assert a['comparison']['old_target']==v['intermediate_target']==[-1.92,.96,0.]
    accepted=dict(status=v['status'],source=v['prefix_source'],goal=v['intermediate_target'],
                  primitive_word=v['word'],signed_first_control=cmp[27]['candidate_preview'],
                  source_version=28,requests=v['action_work']['requests'],fresh=v['action_work']['fresh'],
                  start_goal_checks=q['stages']['endpoints']['requests'],
                  dp=q['stages']['locked_dp']['requests'],forced_replay=q['stages']['forced_replay']['requests'],
                  post_selection=a['account']['remaining_replay_or_return_and_successor'],
                  total_translation_m=sum(math.dist(x[:2],y[:2]) for x,y in zip(path,path[1:])),
                  abs_yaw_rad=sum(abs(math.remainder(y[2]-x[2],math.tau)) for x,y in zip(path,path[1:])),
                  sweep=a['sweep'],raw_sha=q['raw_sha256'],xy_sha=q['xy_sha256'],
                  scalar_cpu_ns=v['direct_search']['scalar_cpu_ns'],cold_cpu_ns=a['timing']['cpu_ns'])
    return dict(profile=arm,first_route_difference=28,first_control_difference=len(lines),v28=accepted,
                same_controls_through=len(lines)-1,first_control_pair=cmp[-1],input_sha=report['input_prefix_sha256'],
                verification_sha=report['content_sha256_no_time'],last_measured=lines[-1]['verdict']['measured_pose'],
                confirmed_identical_repeats=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--first',default='ranked_a')
    p.add_argument('--repeat',default='ranked_b')
    p.add_argument('--out',required=True)
    args=p.parse_args()
    assert args.first!=args.repeat and all(re.fullmatch('[a-zA-Z0-9_-]+',v) for v in vars(args).values())
    first,second=DST/args.first,DST/args.repeat
    rows=[verify(arm,first,second) for arm in PROFILES]
    assert rows[0]['v28']['raw_sha']==rows[1]['v28']['raw_sha']
    assert rows[0]['v28']['xy_sha']!=rows[1]['v28']['xy_sha']
    runtime={p:sha((HERE.parent/p).read_bytes()) for p in RUNTIME}
    for profile in PROFILES:
        engine=bounded.create(GOAL,profile)
        assert engine.search_profile==profile and engine.action_budget==16384
        assert engine.prefix_profile=='progress' and engine.mode=='navigation'
        candidate=bounded.Engine(GOAL,sim_prior=True,mode='navigation',policy='pair',search_profile=profile,
                                 prefix_profile='progress',update_profile='full',scanner_profile='',action_budget=16384)
        assert vars(engine)==vars(candidate)
    patch=(ROOT/'checked/engine.patch').read_text()
    assert patch==PATCH
    seal=read(SEAL)
    for p,h in runtime.items():
        ast.parse((HERE.parent/p).read_text())
    assert not ({'rclpy','cupy','torch'} & set(sys.modules))
    record=dict(registration=REG,entry='planar_reference.price_review.bounded.Engine',
                source_root='scout_ws/experiments',runtime=runtime,private_engine_patch_sha=sha(PATCH.encode()),
                pin_navigation={k:v for k,v in PINS.items() if '/scout_navigation/scout_navigation/' in k},
                pinned_four77_seal=sha(SEAL.read_bytes()),goal=GOAL,scene='tunnel',sim_prior=True,origin=[0,0,0],
                prefix_profile='progress',update_profile='full',action_budget=16384,terrain_profile='flat',
                variance_profile='cmu',profiles=rows,closed_loop_run=False,ros_or_hardware=False)
    persist(DST/(args.out+'.json'),record)
    print('Verified',[(a['profile'],a['first_control_difference'],a['v28']['requests']) for a in rows])


if __name__=='__main__':
    main()
