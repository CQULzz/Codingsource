"""Check the v32 five-package installation and replay the reviewed CPU candidate entry in isolation."""
import os
for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[k]='1'
import argparse
import ast
import difflib
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import time
import zipfile
import struct
import numpy as np

HERE=Path(__file__).resolve().parent
P=HERE.parent
WS=P.parents[1]
E=WS/'evidence/garage/planar_reference_01'
V=WS/'evidence/navigation/four77_v32'
ORIG=V.parent/'four77'
STAGE=V.parent/'four77_v31'
INSTALL=STAGE/'parallel/install'
NAV=INSTALL/'scout_navigation/lib/python3.10/site-packages'
BRINGUP=INSTALL/'scout_bringup/lib/python3.10/site-packages/scout_bringup/launch_system.py'
NODE=NAV/'scout_navigation/node.py'
ARM=Path('/mnt/data/scout_research_20261219/sim77_four_v32/tunnel193_baseline_pair01')
CON=ARM.with_name(ARM.name+'_consumer')
SEAL='b92c5868e3674671507cdffe7105fcc83ca66c9aeed21ce7a6b1addfabcc2610'
CANDIDATES='ad5ff34b03c9e46f39b25cae3b87aa4d6d35297f332a0e6ad4ff0b707e7e88ea'


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def digest(f):
    h=hashlib.sha256()
    with f.open('rb') as fp:
        for block in iter(lambda:fp.read(1048576),b''):
            h.update(block)
    return h.hexdigest()


def pin(f,h):
    b=f.read_bytes()
    assert sha(b)==h,(str(f),h,sha(b))
    return b


def compact(row):
    return json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False).encode()


def inventory(root,expected):
    all_files={str(f.relative_to(root)):digest(f) for f in root.rglob('*') if f.is_file() and '__pycache__' not in f.parts}
    assert expected==all_files,root
    assert not any(f.is_symlink() for f in root.rglob('*'))
    return len(all_files)


def static_check():
    if not __debug__:
        raise RuntimeError('requires assertions')
    doc=json.loads(pin(V/'seal.json',SEAL))
    old=json.loads(pin(STAGE/'seal.json',doc['storage_parent']))
    truth=json.loads(pin(ORIG/'seal.json',doc['original_seal']))
    assert old['installed']==doc['installed'] and old['source']==doc['source']
    assert {**truth['source'],**doc['capture']['files']}==doc['source']
    checked=dict(installed=inventory(INSTALL,doc['installed']),staged_sources=inventory(STAGE/'source',doc['source']),
                 original_sources=inventory(ORIG/'source',truth['source']))
    for k,h in doc['tooling'].items():
        assert digest(WS/k)==h,k
    checked['tooling']=len(doc['tooling'])
    assert digest(INSTALL/'scout_sim/lib/libscout_aede.so')==doc['plugin']['sha256']
    info=json.loads((WS/'evidence/sim/door_launch/preflight.json').read_bytes())['assets']
    assets={}
    for key in ('world','table','indoor_sdf','indoor_dae','weights','gzserver'):
        f=Path(info[key]['path'])
        assets[key]=digest(f)
        if key in ('world','table','indoor_sdf','indoor_dae'):
            q=Path(str(f).replace('qcap_in_q2','longthrough_tu_a1').replace('/indoor/','/tunnel/').replace('indoor.dae','tunnel.dae'))
            assets['tunnel_'+key]=digest(q)
            if key=='world':
                setup=json.loads((q.parent/'setup.json').read_bytes())
                assert setup['original_scene']=='tunnel' and setup['model']['start']==[0.,0.,0.]
                assert setup['world']==assets['tunnel_world']
    assert assets==doc['assets']
    checked['assets']=len(assets)
    c=json.loads(pin(E/'price_review/candidates.json',CANDIDATES))
    for path,h in c['runtime'].items():
        assert digest(P/path)==h
    for key in ('baseline','repair','direct_hybrid','full_grid'):
        k='tunnel193/'+key
        assert doc['cases'][k]==old['cases'][k]==truth['cases'][k]
    assert doc['capture']['max_executed']==1500 and doc['capture']['max_joined']==1501
    assert doc['capture']['ht_depths']==dict(observer=24,planner=3,publisher=8)
    assert doc['capture']['files']['src/scout_navigation/scout_navigation/node.py']==digest(NODE)
    assert digest(NAV/'scout_navigation/engine.py')=='1064690337b37e12fb1eef518e30c5c3cfd6787755237f9eb846034ff0e18103'
    assert digest(INSTALL/'scout_sim/lib/scout_sim/execute_path.py')==truth['source']['src/scout_sim/scripts/execute_path.py']
    return doc,c,checked


def stage_diff(doc,c):
    text=''
    changes=[]
    for path,old,new in [
        (NODE, 'from .engine import Engine','from planar_reference.price_review.bounded import Engine'),
        (BRINGUP,'["direct_hybrid", "full_grid"] if prefix else []',
         '["direct_hybrid", "full_grid", "planar_mean", "planar_mean_ps16"] if prefix else []')]:
        before=path.read_text()
        assert before.count(old)==1
        after=before.replace(old,new)
        ast.parse(after)
        k=str(path.relative_to(INSTALL))
        text+=''.join(difflib.unified_diff(before.splitlines(True),after.splitlines(True),
                                           fromfile='v32/'+k,tofile='private/'+k))
        changes.append(dict(file=k,old_sha256=sha(before.encode()),new_sha256=sha(after.encode())))
    # Verify the frozen node's actual constructor argument map without loading ROS libraries.
    tree=ast.parse(NODE.read_text())
    calls=[x for x in ast.walk(tree) if isinstance(x,ast.Call) and isinstance(x.func,ast.Name) and x.func.id=='Engine']
    assert len(calls)==1
    call=calls[0]
    assert len(call.args)==1 and {e.arg for e in call.keywords}=={
        'sim_prior','mode','policy','search_profile','prefix_profile','update_profile','scanner_profile','action_budget'}
    cases={}
    for profile in (r['profile'] for r in c['profiles']):
        base=doc['cases']['tunnel193/full_grid']
        params=dict(base['params'],search_profile=profile)
        assert params['default_goal']==c['goal'] and params['action_budget']==16384 and params['scanner_profile']=='aede_planar_helios'
        assert params['sim_prior'] and params['use_sim_time'] and params['mode']=='navigation'
        command=[z if z!='search_profile:=full_grid' else 'search_profile:='+profile for z in base['cmd']]
        assert len(set(base['cmd'])-set(command))==len(set(command)-set(base['cmd']))==1
        cases[profile]=dict(projected_parameters=params,projected_launch_arguments=command[4:])
    return text,changes,cases


def functions(path,names,scope):
    parts=[n for n in ast.parse(path.read_bytes()).body if isinstance(n,(ast.ClassDef,ast.FunctionDef)) and n.name in names]
    assert {n.name for n in parts}==set(names)
    exec(compile(ast.Module(body=parts,type_ignores=[]),str(path),'exec'),scope)
    return scope


def run(profile,params,source,proof,initial):
    from planar_reference.price_review.bounded import Engine, RankedSearch
    from scout_navigation.engine import check_motion
    from scout_navigation.motion import angle
    p=Engine(params['default_goal'],**{k:params[k] for k in ('sim_prior','mode','policy','search_profile',
               'prefix_profile','update_profile','scanner_profile','action_budget')})
    namespace=functions(P/'inputs.py',('Reader','decode'),dict(struct=struct,np=np,math=math,sha=sha))
    decode=namespace['decode']
    control=functions(INSTALL/'scout_sim/lib/scout_sim/execute_path.py',('wrap','next_motion'),dict(math=math))
    tracker=functions(P/'four77_adapter/replay.py',('Tracker',),dict(math=math,angle=angle,next_motion=control['next_motion']))['Tracker']()
    previous=E/'price_review/ranked_a'
    ref=(previous/(profile+'.jsonl'))
    pin(ref,json.loads((previous/'complete.json').read_bytes())['hashes'][ref.name])
    history=initial['upstream']
    index=json.loads(pin(CON/'consumer_cdr.json',history['consumer']))['frames']
    observation=json.loads(pin(ARM/'rejection_cdr.json',history['observer']))['frames']
    steps=pin(ARM/'step_sha.jsonl',history['control']).splitlines()
    records=[]
    same=True
    with zipfile.ZipFile(CON/'consumer_cdr.zip') as z, zipfile.ZipFile(ARM/'rejection_cdr.zip') as observed, ref.open('rb') as expected:
        for v in range(1,236):
            ts=100000000*v
            raw=[]
            for k in ('ht','odom'):
                entry=index[str(ts)]['/scout/'+k]
                other=observation[str(ts)]['/scout/'+k]
                assert entry['name']==other['name']==f'{ts}/{k}.cdr'
                data=z.read(entry['name'])
                assert data==observed.read(other['name']) and sha(data)==entry['sha256']==other['sha256']
                raw.append(data)
            packet,pose,gear,binding=decode(*raw,ts)
            od=namespace['Reader'](raw[1])
            od.header(ts)
            assert od.text()=='base_footprint'
            x,y,h,a,b,j,w=od.take('7d')
            assert a==b==0.
            physical=x,y,angle(2*math.atan2(j,w))
            p.ingest(packet,pose,gear=gear)
            row=p.plan()
            assert isinstance(p.graph,RankedSearch)
            p.issued_ns,p.issued_version=ts,v
            poses=[(x,y,angle(2*math.atan2(math.sin(t/2),math.cos(t/2)))) for x,y,t in p.path]
            signed=tracker.compute(physical,poses,row['ok'])
            if row['ok']:
                assert check_motion(p.mission.layer,p.measured,signed)[0]=='ok'
            # Only the comparator reads reference plans after the installed candidate has returned.
            reference=json.loads(next(expected))
            asserted=reference['verdict']
            assert reference['input']==binding and reference['points']==[list(q) for q in poses]
            original=json.loads(steps[v])
            act=original['action']
            assert original['action_sha256']==sha(compact(act)) and act['source_version']==v
            assert act['source_plan_ns']==act['nav_ack_ns']==ts
            actual=[act['signed_m'],act['turn_rad']]
            assert list(signed)==reference['comparison']['candidate_preview']
            assert actual==reference['comparison']['original_issued']
            assert source(row)==source(asserted) and compact(p.graph.details)==compact(reference['details'])
            assert row['action_work']['requests']<=16384 and row['direct_search']['scalar_builds']<=1
            match=row['ok']==act['ok'] and all(abs(x-y)<=1.e-10 for x,y in zip(signed,actual))
            records.append(dict(v=v, stamp_ns=ts, binding=binding, state=row['status'], word=row['word'],
                                work=row['action_work'], original_issued=actual, signed_preview=signed, match=match,
                                sweep_prior=row.get('swept_prior_cells'), sweep_measured=row.get('swept_measured_cells'),
                                decision_sha256=sha(compact(source(row))), matched_review=True))
            if not match:
                same=False
                break
            assert p.feedback(tracker.state,ts,v)
    assert not same and v==proof['first_control_difference'] and len(records)==v
    return records


def clean(v):
    if isinstance(v,dict):
        return {k:clean(t) for k,t in v.items() if k not in ('map_ms','planner_ms','wall_ms','cpu_ms','wall_ns',
                'cpu_ns','scalar_cpu_ns','scalar_wall_ns','observation_sites_ms')}
    if isinstance(v,(list,tuple)):
        return list(map(clean,v))
    return v


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True)
    label=p.parse_args().out
    assert re.fullmatch('[a-zA-Z0-9_-]+',label)
    out=E/'v32_cpu'/label
    if out.exists():
        raise FileExistsError(out)
    doc,c,checked=static_check()
    patch,changes,parameters=stage_diff(doc,c)
    assert not any(k.startswith('scout_navigation') for k in sys.modules)
    sys.path[:0]=[str(NAV),str(P.parent)]
    from planar_reference.price_review.bounded import Engine
    from planar_reference.four77_adapter.adapter import PATCH
    assert sha(PATCH.encode())==c['private_engine_patch_sha']
    initial=json.loads((E/'price_review/ranked_a/source.json').read_bytes())
    for k,h in initial['sources'].items():
        assert digest(P/'price_review'/k)==h
    for k,h in initial['upstream']['sources'].items():
        assert digest(P/k)==h
    print('v32 frozen inputs',checked,flush=True)
    runs={}
    for proof in c['profiles']:
        key=proof['profile']
        runs[key]=run(key,parameters[key]['projected_parameters'],clean,proof,initial)
        print(key,len(runs[key]),runs[key][-1]['signed_preview'],runs[key][-1]['original_issued'],flush=True)
    modules={}
    for k,v in list(sys.modules.items()):
        if k=='scout_navigation' or k.startswith('scout_navigation.'):
            path=Path(v.__file__).resolve()
            assert path.is_relative_to(NAV)
            assert digest(path)==doc['installed'][str(path.relative_to(INSTALL))]
            modules[k]=str(path.relative_to(INSTALL))
    assert not ({'rclpy','launch','launch_ros','cupy','torch','gazebo_msgs'}&set(sys.modules))
    out.mkdir()
    (out/'private_overlay.diff').write_text(patch)
    checksums={}
    for k,rows in runs.items():
        raw=b''.join(compact(r)+b'\n' for r in rows)
        (out/(k+'.jsonl')).write_bytes(raw)
        checksums[k]=sha(raw)
    manifest=dict(scope='CPU only. No launch, middleware, ROS, GPU, actuator or installation writes.',
                  version=SEAL,source_file=digest(Path(__file__)),review=CANDIDATES,verified=checked,
                  private_overlay=changes,overlay_diff_sha256=sha(patch.encode()),parameters=parameters,
                  capture=doc['capture'],storage=doc['storage'],modules=modules,profiles=c['profiles'],runtime=c['runtime'],
                  decisions=checksums,replay_matched=True,projected_launch_only=True)
    (out/'seal.json').write_bytes(compact(manifest)+b'\n')


if __name__=='__main__':
    main()
