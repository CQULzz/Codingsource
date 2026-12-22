"""Paired replay with no route or future sensor as an input. No ROS or device access."""
from pathlib import Path
import sys
DIR = Path(__file__).resolve().parent
sys.path[:0] = [str(DIR.parent), str(DIR.parents[1])]
from inputs import (CASES, DATA, HERE, OUT, PINS, SEAL, T, MeteredLayer, Mission, bind, compact, decode,
                    quantize, sha, states)
from run import clock, elapsed, persist
from posterior import cold, connect_goal, preview, sweep_audit
from planar_reference.post_smooth.solver import query
from scout_navigation.engine import ingress
from scout_navigation.motion import geometry
from scout_navigation.work import BudgetExhausted
from contextlib import contextmanager
from collections import Counter
import argparse
import json
import math
import re
import numpy
import scipy

ROOT = OUT/'post_smooth'
REG = '708d288ca5cbde254744f120ed4ca965b8e8ccab946983a9aac33bb1fb075f20'
OCT = DATA/'oct86.dnbiagm2'
OCT_SEAL = '1c06bd8b42f1e7ac20c89155ad5744cbe6a084df98b3f029672e5a7f4425602d'
INDEX = 'e96bf0070fc34e97580103b8eca64029240cc72955afe3553e38645ac448df59'
bind(ROOT/'REGISTERED.md', REG)


def october():
    meta = json.loads(bind(OCT/'sealed.json', OCT_SEAL))
    assert meta['sha256']['frames.jsonl'] == INDEX and meta['lock_version'] == 20
    goal = tuple(meta['locked_goal'])
    evidence = []
    previous = None
    case = 'oct86'
    for i, raw in enumerate(bind(OCT/'frames.jsonl',INDEX).splitlines()[:23],1):
        item = json.loads(raw)
        assert item['frame'] == i
        files = [bind(OCT/'frames'/f'{i:04}'/(key+'.cdr'), item['sha256'][key]) for key in ('ht','odom')]
        packet, p, gear, binding = decode(*files,item['ns'])
        stamp = int(packet['ns'])
        assert all(abs(x-y) <= .02+1.e-5 for x,y in zip(packet['xy'], p[:2]))
        gear_source = 'twist'
        if gear is None:
            gear, gear_source = 0, 'unknown'
            if previous is not None:
                dt = (stamp-mission.ns)*1.e-9
                delta = (p[0]-previous[0])*math.cos(p[2])+(p[1]-previous[1])*math.sin(p[2])
                if dt > 0 and abs(delta) > max(.003,.025*dt):
                    gear, gear_source = (1 if delta > 0 else -1), 'displacement'
        root = (*quantize(p),gear)
        if i == 1:
            mission = Mission(case, root, sim_prior=False, start_xy=p[:2], layer_factory=lambda m:None)
        mission.ingest_ht(packet, task=case, parent=i-1, root=root)
        previous = p
        evidence.append(binding)
        if i in (20,23):
            assert mission.version == i and mission.ns == stamp and not mission.prior
            info = dict(case=case, v=i, ns=stamp, measured=(*p,gear), gear_source=gear_source, goal=goal,
                        terminal_gear=None, sim_prior=False, direct=len(mission.direct), hard=len(mission.hard),
                        veto=len(mission.veto),prior=0,scored=len(mission.scores),
                        prefix_sha256=sha(compact(evidence)), current_binding=binding)
            yield mission, (*p,gear), goal, info, list(evidence)
    assert i == 23


def trial(m, measured, goal, info, smooth, folder):
    cold()
    mode = 'mean_ps16' if smooth else 'mean'
    tag = f"{info['case']}_v{info['v']}_{mode}"
    row = dict(tag=tag, mode=mode, ok=False, state=info, executed=False, stages={})
    timing = dict(tag=tag, phases={})
    layer = None
    current = None

    @contextmanager
    def stage(label):
        nonlocal current
        current = label
        r, f = (layer.requests, layer.fresh) if layer else (0, 0)
        start = clock()
        try:
            yield
        finally:
            timing['phases'][label] = elapsed(start)
            if layer:
                row['stages'][label] = dict(requests=layer.requests-r, fresh=layer.fresh-f)
    def finish(status):
        row.update(status=status, work=layer.report(), end_stage=current)
        assert sum(s['requests'] for s in row['stages'].values()) == layer.requests
        assert sum(s['fresh'] for s in row['stages'].values()) == layer.fresh
        assert layer.fresh <= layer.requests <= layer.limit
        timing['total'] = elapsed(started)
        return row, timing
    def freeze(kind, raw):
        with (folder/(tag+'.'+kind+'.json')).open('xb') as f:
            f.write(raw)

    started = clock()
    try:
        with stage('layer_ingress'):
            layer = MeteredLayer(m, 16384)
            bridge, why = ingress(layer, measured)
            layer.snapshot()
            row.update(bridge=bridge, ingress_rejection=why)
        if not bridge:
            return finish('ingress_rejected')
        root = bridge['root']
        target = (*quantize(goal), info['terminal_gear'])
        with stage('goal_conflict'):
            hard = None
            if info['sim_prior']:
                body = geometry((0., 0.), (*goal, 0), (0., 0.))[0]
                hard = min((q for q in body if q in m.hard), default=None)
            row['goal_hard'] = hard
        if hard is not None:
            return finish('goal_hard_obstacle')
        result = query(layer,root,target,smooth=smooth,freeze=freeze,stage=stage,record=row)
        row['grid_result'] = result
        if not result['ok']:
            return finish(result['status'])
        assert result['version'] == m.version and result['start'] == root and result['goal'] == target
        assert result['waypoints'] == [root, result['end']] and result['segments'][0]['word'] == result['word']
        with stage('egress'):
            route = connect_goal(layer, bridge, result, goal, target[3])
            row['route'] = route
        if route['status'] != 'connected':
            return finish(route['status'])
        with stage('continuous_audit'):
            row['sweep'] = sweep_audit(layer, route)
        if not row['sweep']['ok']:
            return finish('continuous_rejected')
        with stage('first_control_preview'):
            row['preview'] = preview(layer, measured, route)
        if not row['preview']['ok']:
            return finish('preview_rejected')
        row['ok'] = True
        return finish('offline_verified')
    except BudgetExhausted:
        return finish('action_budget')


def sources():
    return {str(p.relative_to(HERE)): sha(p.read_bytes())
            for p in sorted([*HERE.glob('*.py'), *DIR.glob('*.py')])}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', required=True)
    args = p.parse_args()
    assert re.fullmatch('[A-Za-z0-9_-]+', args.out)
    folder = ROOT/args.out
    folder.mkdir()
    manifest = dict(registration=REG, pinned=PINS, seal=sha(SEAL.read_bytes()), source=sources(),
                    cases=CASES, oct86=dict(versions=[20,23], seal=OCT_SEAL, index=INDEX),
                    python=sys.version, numpy=numpy.__version__, scipy=scipy.__version__)
    persist(folder/'sources.json', manifest)
    with (folder/'results.jsonl').open('xb') as output, (folder/'timings.jsonl').open('xb') as times:
        for case in (*CASES, 'oct86'):
            before = clock()
            stream = october() if case == 'oct86' else states(case)
            for m, measured, goal, info, binding in stream:
                delta = elapsed(before)
                times.write(compact(dict(prefix_through=info['v'], case=case, ingest_since_previous=delta))+b'\n')
                persist(folder/f"{case}_v{info['v']}.bindings.json", binding)
                for smooth in (False,True):
                    row, cost = trial(m, measured, goal, info, smooth, folder)
                    output.write(compact(row)+b'\n')
                    times.write(compact(cost)+b'\n')
                    output.flush()
                    times.flush()
                    print(row['tag'], row['status'], row.get('sight',{}).get('nodes'),
                          row['work']['requests'], row.get('dp', {}).get('exhausted'),
                          f"{cost['total']['cpu_ns']/1e6:.1f} ms CPU", flush=True)
                before = clock()
    assert sources() == manifest['source']
    assert not ({'rclpy','cupy','torch'} & set(sys.modules))
    rows = [json.loads(l) for l in (folder/'results.jsonl').read_bytes().splitlines()]
    assert len(rows) == len(set(r['tag'] for r in rows)) == 16
    persist(folder/'complete.json', dict(count=len(rows), statuses=dict(Counter(r['status'] for r in rows)),
                                         hashes={f.name: sha(f.read_bytes()) for f in sorted(folder.iterdir())}))


if __name__ == '__main__':
    main()
