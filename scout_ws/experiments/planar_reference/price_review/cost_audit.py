"""Read-only accounting on the four sealed original histories and both offline adapters."""
import sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent/'four77_adapter'), str(HERE.parent), str(HERE.parents[1])]
from replay import (ROOT, BASE, TICK, CASES, EPS, PROFILES, Tracker, unpack_path, unpack_status, same,
                    sensors, bind, sha, compact, persist)
from inputs import OUT, PINS, SEAL, T
from posterior import cold
from scout_navigation.engine import Engine
from contextlib import ExitStack
from collections import Counter
import json
import zipfile
import csv
import math
import argparse
import re

DST = OUT/'price_review'
REG = '2cd6226ea61ee40effee9f8d4c808644a091a76c14c45bacc4cfaddb042d7830'
bind(DST/'REGISTERED.md',REG)
PIN = {
 'baseline':('9ad525c35c5305cfae4ee811f76578aea61923a1dd02c9458a9a850c7db956f3','0136c1d98440c4c52873cb1d6cc4d3e71f776e59cd2ed0dfa61d2b1a2e9b7d44','877f78ef161f36073d8b50e284369a5734ae5d0c603c72bd8797450b4c403187'),
 'repair':('5a25ba129fddb599ef06703574e7241b19dba6948b24f6a34db9966c5e35fe86','c77d19d4056b0df8df590f10bc52d60a6eabd0fa3dcdc5fa37d40a7a472af232','c97138213e9f847dfbd0f75a9cd71738a54aeed39f6ca76fdfc4abf44f9fc6fe'),
 'direct_hybrid':('fd290e8ed8af2a69d5d7bab95f5e74bc281614374cfad573383a498166379e22','33bee816baca650aedd56731f8ea630bf04096069cc92b78e86ab038b66921a0','b560e1ac150910e4764b571b50c6e3187fbb558db42c07eef7b21f6c56cfb844'),
 'full_grid':('fae7337d4a2f65454f12f7247cceac9698f9bb8165667f4b73852eca56a6ea98','b6662fefde055fe3bb9e2c6298dc5b6f068a3409b3e5495058f35f830a642ca8','40c5174e9cb56ecee8a27736b00149da24686bf01e38945640b0df28657be8a5')}
def read(path):
    return json.loads(path.read_bytes())


def stable(v):
    skip = {'wall_ms','cpu_ms','wall_ns','cpu_ns','map_ms','planner_ms','observation_sites_ms',
            'scalar_cpu_ns','scalar_wall_ns','timing'}
    if isinstance(v,dict):
        return {k:stable(x) for k,x in v.items() if k not in skip}
    if isinstance(v,list):
        return list(map(stable,v))
    return v


def authentic(arm):
    path = BASE.parent/f'tunnel193_{arm}_pair01'
    other = path.with_name(path.name+'_consumer')
    h0,h1,h2 = PIN[arm]
    history = json.loads(bind(path/'history.json',h0))['sha256']
    audit = json.loads(bind(path/'consumer_audit.json',h1))
    wire_index = json.loads(bind(path/'wire_index.json',h2))
    assert audit['complete'] and audit['matched_packets'] >= 56
    assert sha((path/'seal.json').read_bytes()) == 'b92c5868e3674671507cdffe7105fcc83ca66c9aeed21ce7a6b1addfabcc2610'
    steps = bind(path/'step_sha.jsonl',history['step_sha.jsonl']).splitlines()
    entities = bind(path/'trajectory.jsonl',history['trajectory.jsonl']).splitlines()
    reports = bind(path/'receipts.jsonl',history['receipts.jsonl']).splitlines()
    frames = []
    with ExitStack() as stack:
        inputs = []
        for root,kind,ch in ((path,'rejection','observer'),(other,'consumer','planner')):
            entries = json.loads(bind(root/(kind+'_cdr.json'),audit[ch]['index_sha256']))['frames']
            inputs.append((stack.enter_context(zipfile.ZipFile(root/(kind+'_cdr.zip'))),entries))
        z = stack.enter_context(zipfile.ZipFile(path/'wire.zip'))
        for v in range(1,29):
            ts = v*TICK
            data = {}
            for name in ('ht','odom'):
                values = []
                for archive,entries in inputs:
                    e = entries[str(ts)]['/scout/'+name]
                    assert e['name'] == f'{ts}/{name}.cdr'
                    values.append(e['sha256'])
                    if v==28:
                        buf = archive.read(e['name'])
                        assert sha(buf)==e['sha256'] and len(buf)==e['bytes']
                assert values[0]==values[1]
                data[name] = values[0]
            p = wire_index[str(ts)]
            raw = {k:z.read(p[k]['name']) for k in ('path','navigation_status')}
            assert all(sha(b)==p[k]['sha256'] for k,b in raw.items())
            route = unpack_path(raw['path'],ts)
            row = unpack_status(raw['navigation_status'])
            assert row == json.loads(reports[v-1])['result']
            entity, act = json.loads(entities[v]),json.loads(steps[v])
            assert entity['source_status']==row and entity['source_version']==v
            assert entity['nav_ack_ns']==entity['source_plan_ns']==ts==row['stamp_ns']
            assert act['action_sha256']==sha(compact(act['action']))
            assert act['action']['source_version']==v and act['action']['word']==row['word']
            command = [entity['signed_m'],entity['turn_rad']]
            assert command == [act['action']['signed_m'],act['action']['turn_rad']]
            before = json.loads(entities[v-1])
            assert entity['stamp_ns']==ts+TICK and before['stamp_ns']==ts
            ds,yaw = command
            predicted = [before['x']+math.cos(before['yaw'])*ds,before['y']+math.sin(before['yaw'])*ds,
                         math.remainder(before['yaw']+yaw,math.tau)]
            assert same(predicted,[entity['x'],entity['y'],entity['yaw']])
            frames.append(dict(ns=ts,**data,control=command,status=row,path=route,wire_sha=p['path']['sha256'],
                               receipt_sha=act['action_sha256'],current_entity=[before[k] for k in ('x','y','yaw')],
                               next_entity=[entity[k] for k in ('x','y','yaw')]))
    return frames


def trace_call(g, op, events):
    original = getattr(g,op)
    def wrapped(*a,**kw):
        begin = g.layer.requests
        x = original(*a,**kw)
        record = dict(op=op,before=begin,after=g.layer.requests,requests=g.layer.requests-begin)
        if op=='plan':
            record.update(target=a[0],result=x['status'],kwargs=kw)
        if op=='screen':
            record.update(ports=a[0])
        events.append(record)
        return x
    setattr(g,op,wrapped)


def reconstruct(arm, rows):
    cold()
    e = Engine(','.join(map(str,CASES['tunnel193'][1])),sim_prior=True,search_profile=arm,
               prefix_profile='progress',update_profile='full',action_budget=16384)
    tracker = Tracker()
    calls, menus = [],[]
    def watcher(f,event,arg):
        if event=='return' and f.f_code.co_name=='generate' and f.f_code.co_filename==Engine._approach.__code__.co_filename:
            menus.append(arg)
    with ExitStack() as stack:
        stream = sensors(stack)
        for reference in rows:
            v,packet,p,gear,binding,physical = next(stream)
            assert all(binding[k]==reference[k] for k in ('ht','odom','ns'))
            e.ingest(packet,p,gear=gear)
            if v == 28:
                for op in ('plan','screen','prepare_sites','bootstrap_sites'):
                    if hasattr(e.graph,op):
                        trace_call(e.graph,op,calls)
                sys.setprofile(watcher)
            try:
                answer=e.plan()
            finally:
                sys.setprofile(None)
            e.issued_ns,e.issued_version = v*TICK,v
            route=[(x,y,math.remainder(2*math.atan2(math.sin(t/2),math.cos(t/2)),math.tau)) for x,y,t in e.path]
            cmd=tracker.compute(physical,route,answer['ok'])
            assert same(cmd,reference['control']) and len(route)==len(reference['path'])
            assert all(same(x,y) for x,y in zip(route,reference['path']))
            for k in ('status','ok','word','action_work','prefix_source','intermediate_target','prefix_trials',
                      'directional_gates','swept_prior_cells','swept_measured_cells','grid_root','measured_pose'):
                assert compact(reference['status'].get(k))==compact(answer.get(k)), (arm,v,k)
            assert e.feedback(tracker.state,v*TICK,v)
    assert v==28 and len(menus) in (1,2)
    return dict(reconstructed_menus=menus,calls=calls,work=answer['action_work'],
                cost_outside_wrappers_after_last=answer['action_work']['requests']-calls[-1]['after'])


def compare_runs(arm):
    sets = []
    for name in ('checked','repeat'):
        p = ROOT/name
        seal = read(p/'complete.json')
        for file,h in seal['hashes'].items():
            assert sha((p/file).read_bytes())==h
        rows = list(map(json.loads,(p/(arm+'.jsonl')).read_bytes().splitlines()))
        sets.append(rows)
    assert stable(sets[0])==stable(sets[1])
    return sets[0]


def ledger(arm, rows):
    frames = []
    for r in rows:
        v = r['v']
        row, account = r['verdict'], r['account']
        work = row['action_work']
        d = row['direct_search']
        assert sum(account.values())==work['requests']<=16384 and work['maintenance']==account['maintenance']
        assert d['scalar_builds']==int(any('scalar' in q['stages'] for q in d['queries']))
        assert d['scalar_builds']+d['scalar_reuses']==sum('scalar' in q['stages'] for q in d['queries'])
        if row['status']=='revalidated':
            assert not d['queries'] and d['scalar_builds']==0
        if not row['ok']:
            assert row['status']=='work_budget' and row['word']=='' and not r['points']
        q0 = work['maintenance'] + sum(z['requests'] for z in d['common_stages'].values())
        left = 200000
        active = sum(z['status']!='closed_terminal_component' for z in d['screens'])
        budgeted = []
        for order,(q,b) in enumerate(zip(d['queries'],r['details'],strict=True)):
            if order==0:
                assert q['status']=='unsupported_pose' and q['why'][0]=='unknown' and q['requests']==4
                q0+=q['requests']
                continue
            assert q['goal'][:3]==d['ordered_ports'][order-1]
            assert q['remaining_goals']==active and q['cap']==left//active
            assert q['before_shared']==q0+q['stages']['endpoints']['requests']
            available = (16384-q['before_shared'])//active
            assert q['slice_limit']==(q['before_shared']+available if active>1 else None)
            assert q['requests']==sum(a['requests'] for a in q['stages'].values())
            assert q['fresh']==sum(a['fresh'] for a in q['stages'].values())
            if q['status'] in ('candidate_budget','work_budget'):
                assert available+2==q['requests']
            if q['status']=='verified':
                assert b['proof']['ok'] and b['plan']['word']==q['word']
                assert b['plan']['reproduced_xy_sha256']==q['xy_sha256']
            assert q['xy_sha256']==sha(compact(b['xy'])) and q['raw_sha256']==sha(compact(b['raw']))
            assert b['search']['expanded']==q['pops']
            budgeted.append(dict(arm=arm,version=v,order=order,goal=q['goal'],remaining=active,
                     slice_including_hits=available,requests=q['requests'],new_checks=q['fresh'],
                     root_goal_S=q['stages']['endpoints']['requests'],locked_dp=q['stages']['locked_dp']['requests'],
                     forced_replay=q['stages'].get('forced_replay',{}).get('requests',0),
                     xy_expansions=q['pops'],xy_limit=q['cap'],nodes=q['xy_nodes'],
                     sight_pairs=q['sight_work']['pairs'],sight_atoms=q['sight_work']['atoms'],
                     raw_sha=q['raw_sha256'],xy_sha=q['xy_sha256'],status=q['status'],
                     partial_stage='forced_replay' if 'forced_replay' in q['stages'] and q['status']!='verified'
                         else 'locked_dp' if q['status']!='verified' else None,
                     denial_count=len(b['dp']['denials'])))
            q0+=q['requests']
            active-=1
            left-=q['pops']
        assert q0+account['remaining_replay_or_return_and_successor']==work['requests']
        frames.append(dict(v=v,requests=work['requests'],edt=d['scalar_builds'],reuses=d['scalar_reuses'],
                           scalar_cpu_ns=d['scalar_cpu_ns'],total_cpu_ns=r['timing']['cpu_ns'],
                           budgeted=budgeted,profile=arm,account=account))
    return frames


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',required=True)
    name=parser.parse_args().out
    assert re.fullmatch('[A-Za-z0-9_-]+',name)
    expected=None
    original={}
    for arm in PIN:
        frames=authentic(arm)
        signature=[(x['ht'],x['odom'],x['current_entity']) for x in frames]
        if expected is None:
            expected=signature, [x['control'] for x in frames[:-1]]
        assert signature==expected[0] and [x['control'] for x in frames[:-1]]==expected[1]
        ref=frames[-1]
        proof=reconstruct(arm,frames)
        original[arm]=dict(full_prefix_signature=sha(compact(signature)),receipt=ref,replay=proof)
        print(arm,ref['control'],proof,flush=True)
    paired={}
    for arm in PROFILES:
        rows=compare_runs(arm)
        assert [(r['input']['ht'],r['input']['odom']) for r in rows[:28]]==[(a,b) for a,b,_ in expected[0]]
        assert all(r['comparison']['same_route'] and r['comparison']['same_control'] for r in rows[:27])
        paired[arm]=dict(rows=ledger(arm,rows),hash_excluding_timing=sha(compact(stable(rows))),
                         ports=rows[27]['verdict']['direct_search']['ordered_ports'])
    ports=paired[PROFILES[0]]['ports']
    assert ports==paired[PROFILES[1]]['ports']
    for k,record in original.items():
        menus=record['replay']['reconstructed_menus']
        assert compact(menus[0])==compact(ports[:6])
        if k in ('direct_hybrid','full_grid'):
            assert compact(menus[1])==compact(ports[6:])
            assert [x['goal'][:3] for x in record['receipt']['status']['direct_search']['screens']]==ports
        else:
            assert len(menus)==1
    all_entries=[z for item in paired.values() for row in item['rows'] for z in row['budgeted']]
    precondition=[e for e in all_entries if e['status']=='candidate_budget' and e['denial_count']==0]
    assert precondition
    evidence=dict(registration=REG,sha=sha(Path(__file__).read_bytes()),pin=PIN,source=PINS,original=original,
                  planar=paired,limited_candidates_without_gate_denials=len(precondition))
    persist(DST/(name+'.json'),evidence)
    with (DST/(name+'.csv')).open('x',newline='') as f:
        out=csv.DictWriter(f,fieldnames=all_entries[0],lineterminator='\n')
        out.writeheader()
        out.writerows(all_entries)
    print('Budget-limited candidates with no prior gate denial',len(precondition))


if __name__=='__main__':
    main()
