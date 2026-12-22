"""Rebuild scalar visibility through slab clipping, solve the anchor DAG backwards, check motion."""
import sys
import argparse
import csv
from fractions import Fraction
from functools import lru_cache
from pathlib import Path
import re
import math
import json
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'post_smooth'))
from study import ROOT, OUT, CASES, compact, sha, october, states, sources, T
from software_checks import intersections
from verify import independent_dp, independent_xy, reconstruction
from planar import scalar_map
from scout_navigation.terrain import Layer
from scout_navigation.engine import ingress, check_motion
from scout_navigation.motion import angle
import numpy as np


def clips(raw, field, origin, r, xy):
    # Solve backward, with motion-independent 2-D line integrals only.
    all_stencils = {v:intersections(*v) for v in T.V}
    ox,oy = origin
    @lru_cache(None)
    def edge(x,y,dx,dy):
        z = []
        for (i,j),w in all_stencils[dx,dy].items():
            a,b = x+i-ox,y+j-oy
            if not (0<=a<field.shape[1] and 0<=b<field.shape[0]):
                return None
            v = float(field[b,a])
            if not math.isfinite(v):
                return None
            z.append(v*w)
        return Fraction(.04*math.hypot(dx,dy)*math.fsum(z))
    old = [Fraction(0)]
    for a,b in zip(raw,raw[1:]):
        old.append(old[-1]+edge(*a,b[0]-a[0],b[1]-a[1]))
    counters = dict(pairs=0, unrepresentable=0, blocked=0, too_costly=0, accepted=0, atoms=0)
    n = len(raw)
    tails = {n-1:(0,Fraction(0),Fraction(0),(n-1,))}
    for i in range(n-2,-1,-1):
        offers = []
        for j in range(i+1,n):
            counters['pairs'] += 1
            a,b = raw[i],raw[j]
            dx,dy = b[0]-a[0],b[1]-a[1]
            vec = next(((x,y) for x,y in T.V if dx*y == dy*x and x*dx+y*dy > 0),None)
            if vec is None:
                counters['unrepresentable'] += 1
                continue
            x,y = vec
            count = dx//x if x else dy//y
            assert count>0 and (count*x,count*y)==(dx,dy)
            val = Fraction(0)
            for k in range(count):
                counters['atoms'] += 1
                v = edge(a[0]+k*x, a[1]+k*y, x, y)
                if v is None:
                    counters['blocked'] += 1
                    break
                val += v
            else:
                if val-(old[j]-old[i]) > Fraction(1.e-12):
                    counters['too_costly'] += 1
                    continue
                counters['accepted'] += 1
                legs, price, length, suffix = tails[j]
                offers.append((1+legs, val+price, count*Fraction(.04*math.hypot(x,y))+length, (i,)+suffix))
        tails[i] = min(offers)
    data = r['sight']
    assert all(n == data['work'][k] for k,n in counters.items())
    legs, price, length, anchors = tails[0]
    assert list(anchors) == data['anchors']
    assert (float(price),float(length),float(old[-1])) == (data['integral'],data['length_m'],data['raw_integral'])
    result = [raw[0]]
    for i,j in zip(anchors,anchors[1:]):
        dx,dy = raw[j][0]-raw[i][0],raw[j][1]-raw[i][1]
        count = math.gcd(abs(dx),abs(dy))
        result.extend([[raw[i][0]+k*dx//count,raw[i][1]+k*dy//count] for k in range(1,count+1)])
    assert result == xy
    return dict(counters=counters, legs=legs, anchors=anchors, integral=float(price), length_m=float(length))


def run_folder(p):
    seal = json.loads((p/'complete.json').read_bytes())
    assert seal['count'] == 16
    for k,v in seal['hashes'].items():
        assert sha((p/k).read_bytes()) == v
    assert json.loads((p/'sources.json').read_bytes())['source'] == sources()
    return {k:v for k,v in seal['hashes'].items() if k!='timings.jsonl'}


def audit(primary, repeat):
    files = run_folder(primary)
    assert files == run_folder(repeat)
    before = {r['tag']:r for r in map(json.loads,(OUT/'first/results.jsonl').read_bytes().splitlines()) if r['mode']=='mean'}
    assert sha((OUT/'first/results.jsonl').read_bytes()) == '7bd8c28d2b44895cf3eb741d96da8090a61d7ed712cff63a3bf583e329556191'
    rows = [json.loads(r) for r in (primary/'results.jsonl').read_bytes().splitlines()]
    checks = []
    for case in (*CASES,'oct86'):
        for m, measured, goal, info, evidence in (october() if case=='oct86' else states(case)):
            layer = Layer(m)
            bridge, why = ingress(layer,measured)
            assert why is None
            pair = [r for r in rows if r['state']['case']==case and r['state']['v']==m.version]
            assert [r['mode'] for r in pair] == ['mean','mean_ps16']
            a,b = pair
            assert a['state']==b['state'] and compact(a['state'])==compact(info)
            assert a['bridge']==b['bridge'] and compact(a['bridge'])==compact(bridge)
            assert a['search']==b['search'] and a['map']==b['map']
            assert sha(compact(evidence)) == info['prefix_sha256']
            same = {}
            if a['tag'] in before:
                f = before[a['tag']]
                for k in ('state','bridge','target','search','map','xy_sha256','samples_d_C_R_source',
                          'work','dp','proof','plan','route','sweep','preview','status','ok'):
                    assert a.get(k)==f.get(k)
                same['old_mean_matched'] = True
            common = reconstruction(m,layer,a['map'])
            origin, d, _, _ = common
            field, offset, meta, _ = scalar_map(m,'mean')
            assert compact(meta) == compact(a['map']) and offset == origin
            assert np.array_equal(np.isfinite(field),d>.37)
            gx,gy = a['target'][:2]
            gap = float(d[gy-origin[1],gx-origin[0]])
            same.update(case=case,v=m.version,goal_closed_clearance_m=gap)
            if a['status']=='goal_excluded':
                assert gap <= .37 and b['status']==a['status'] and not any('dp' in r or 'preview' in r for r in pair)
                same['goal'] = dict(direct=(gx,gy) in m.direct, hard=(gx,gy) in m.hard, veto=(gx,gy) in m.veto)
                checks.append(same)
                print(case,m.version,'goal excluded',gap,flush=True)
                continue
            versions = {}
            for r in pair:
                data = {}
                for kind in ('raw','xy'):
                    buf = (primary/(r['tag']+'.'+kind+'.json')).read_bytes()
                    assert sha(buf) == r[kind+'_sha256']
                    data[kind] = json.loads(buf)
                assert data['xy'][0]==bridge['root'][:2] or tuple(data['xy'][0])==bridge['root'][:2]
                versions[r['mode']] = data
                same[r['mode']] = independent_dp(layer,data['xy'],r)
                if r['ok']:
                    assert r['preview']['dispatched']==False and r['sweep']['ok']
                    assert check_motion(layer,measured,(r['preview']['ds'],r['preview']['yaw']))[0]=='ok'
                    pts = r['route']['points']
                    assert math.dist(goal,pts[-1])<1.e-9 and math.dist(measured[:3],pts[0])<1.e-9
                    assert r['route']['abs_yaw_rad']==sum(abs(angle(v[2]-u[2])) for u,v in zip(pts,pts[1:]))
                    assert r['sweep']['swept_unsupported_cells']==0 and r['sweep']['swept_hard_cells']==0
            raw = versions['mean']['raw']
            assert raw==versions['mean']['xy']==versions['mean_ps16']['raw']
            same['xy'] = independent_xy(common,raw,a)
            same['post'] = clips(raw,field,offset,b,versions['mean_ps16']['xy'])
            checks.append(same)
            print(case,m.version,same['xy']['astar_gap'],same['post']['anchors'],flush=True)
    assert len(checks)==8 and sum(r.get('old_mean_matched',False) for r in checks)==6
    return dict(first=primary.name, repeat=repeat.name, checked=checks, matched_files=len(files),
                results=files['results.jsonl'], verifier_sha256=sha(Path(__file__).read_bytes()))


def table(folder):
    timings={r['tag']:r for r in map(json.loads,(folder/'timings.jsonl').read_bytes().splitlines()) if 'tag'in r}
    for r in map(json.loads,(folder/'results.jsonl').read_bytes().splitlines()):
        s = r.get('sight',{})
        w = s.get('work',{})
        dp = r.get('dp',{})
        a = r.get('route',{})
        b = r.get('sweep',{})
        t = timings[r['tag']]
        yield dict(tag=r['tag'],status=r['status'],raw_sha=r.get('raw_sha256'),xy_sha=r.get('xy_sha256'),
                   xy_nodes=s.get('nodes'),xy_bends=s.get('bends'),xy_m=s.get('length_m'),
                   scalar_integral=s.get('integral'),astar_destination_cost=r['search'].get('cost'),
                   expansions=r['search']['expanded'],pairs=w.get('pairs'),sight_atoms=w.get('atoms'),
                   scalar_reads=w.get('grid_reads'),blocked=w.get('blocked'),too_costly=w.get('too_costly'),
                   accepted_chords=w.get('accepted'),requests=r['work']['requests'],fresh=r['work']['fresh'],
                   exhaustion=dp.get('exhausted'),route_m=a.get('metres'),pivots=a.get('pivots'),
                   abs_yaw_deg=math.degrees(a['abs_yaw_rad']) if a else None,
                   forward=a.get('forward'),reverse=a.get('reverse'),measured_sweep=b.get('swept_measured_cells'),
                   prior_sweep=b.get('swept_prior_cells'),scored_gates=b.get('scored_gates'),
                   prior_gates=b.get('prior_gates'),cpu_ms=t['total']['cpu_ns']/1e6,wall_ms=t['total']['wall_ns']/1e6,
                   sight_cpu_ms=t['phases']['sight']['cpu_ns']/1e6 if s else None,
                   dp_cpu_ms=t['phases']['fixed_dp']['cpu_ns']/1e6 if dp else None, dispatched=False)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--first',default='first')
    p.add_argument('--repeat',default='repeat')
    p.add_argument('--out',required=True)
    args=p.parse_args()
    assert args.first!=args.repeat and all(re.fullmatch('[A-Za-z0-9_-]+',s) for s in vars(args).values())
    result=audit(ROOT/args.first,ROOT/args.repeat)
    data=list(table(ROOT/args.first))
    assert len(data)==16
    with (ROOT/(args.out+'.json')).open('xb') as f:
        f.write(compact(result)+b'\n')
    with (ROOT/(args.out+'.csv')).open('x',newline='') as f:
        out=csv.DictWriter(f,fieldnames=data[0],lineterminator='\n')
        out.writeheader()
        out.writerows(data)
