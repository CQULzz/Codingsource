"""Only audit already recorded prefixes. No policy, search, ROS, simulation or device imports."""
import os
for variable in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[variable]='1'
import ast
from collections import Counter
from contextlib import ExitStack
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
import sys
from zipfile import ZipFile
import numpy as np

HERE=Path(__file__).resolve().parent
WS=HERE.parents[2]
OUT=WS/'evidence/garage/planar_reference_01/exploration_queries_01'
FROZEN=WS/'evidence/exploration/tunnel120_v3_1'
BUILD=FROZEN/'build_frozen'
OLD=WS/'evidence/navigation/four77'
ROOT=Path('/mnt/data/scout_research_20261219/sim77')
REGISTER='a6d910c84f6549bf3549c3ed70211d2d414e3e111f656c27cbc56d9cd2fe4e62'
TICK=100000000
CASES={
 'indoor391':dict(folder='scout39_v31bpair',policy='pair_path_ticks',targets=[1,22,85,196,314],
                  seq=1259,chain='8f416f6f25f38c4303e2452495cb6070c39d02253ff6fbaf186aff2772990b49',
                  build='268bf67a310c5d3171ed573ed6362f6351530f0960b38b6b7e12162aca19d954'),
 'tunnel120':dict(folder='tunnel120_v31a/rate_path_ticks',policy='rate_path_ticks',targets=[475],
                  seq=1906,chain='d745fed8bc0d502d3719f2b8994eeb482b8ada0907ab85045f024528f345ae07',
                  build='b2176cc93a5f0bff806029d83438358e100e930db7fe9c74d02a3c4ec6333fb8')}
if not __debug__:
    raise RuntimeError('assertions required')


def sha(raw):
    return sha256(raw).hexdigest()


def canonical(q):
    return json.dumps(q,sort_keys=True,separators=(',',':'),allow_nan=False).encode()


def pin(f,expected):
    data=f.read_bytes()
    assert sha(data)==expected,f
    return data


def bindings():
    pin(OUT/'REGISTERED.md',REGISTER)
    manifest=pin(FROZEN/'sources.sha256','ba65c2b7d32c93610438080d7af2ed55664e66ac76eb01af9c5744277e88afed')
    checked=json.loads(pin(FROZEN/'checked.json','197fcd3e514458a33b0a542cb0e9f6010b2f06459997f38b11fb6dc4cdc05150'))
    pin(FROZEN/'study.json',checked['study_sha256'])
    reference=json.loads(pin(WS/'evidence/exploration/tare_v31b_results/pair_path_ticks.json',
        'bf2f98da2b1c69cfc683a799e46ace3af57c7faee06cf98418b565bc5ead2df2'))['arms']['pair_path_ticks']
    assert reference['frozen_arm_verified'] and reference['folder']==str(ROOT/CASES['indoor391']['folder'])
    assert reference['archive']['hashes']['build.json']==CASES['indoor391']['build']
    for row in CASES.values():
        build=json.loads(pin(ROOT/row['folder']/'build.json',row['build']))
        assert build['policy']==row['policy']
        for k in ('study_sha256','sources_manifest_sha256','install_sha256','plugin_sha256','sim_tick_ns'):
            assert build[k]==checked[k]
    sources={}
    for s in manifest.decode().splitlines():
        h,k=s.split('  ',1)
        if k.startswith(('src/scout_navigation/scout_navigation/','src/scout_exploration/scout_exploration/')):
            pin(BUILD/k,h)
            sources[k]=h
    old=json.loads(pin(OLD/'seal.json','9c82c02019bfe6523ad79db86a8c74ae61fce9b264161f59742daa6e286ada91'))
    same=[]
    for name in ('roadmap','lattice','motion','connect','refine','storage','terrain','direct','work'):
        k='src/scout_navigation/scout_navigation/'+name+'.py'
        before=pin(OLD/'source'/k,old['source'][k])
        if name in ('direct','work'):
            assert not (BUILD/k).exists()
        elif name=='terrain':
            after=(BUILD/k).read_text()
            expected=after.replace('sim_prior=False, start_xy=None):','sim_prior=False, start_xy=None, layer_factory=None):')
            expected=expected.replace('        self.task = task','        self.layer_factory = layer_factory or Layer\n        self.task = task',1)
            expected=expected.replace('self.layer = Layer(self)','self.layer = self.layer_factory(self)')
            assert expected.encode()==before
        else:
            assert sources[k]==sha(before)
            same.append(name)
    return dict(study=checked,source_files=sources,unchanged_modules=same,terrain_difference='layer_factory only',
                direct_and_work_from_four77=True)


def decode_reader():
    path=HERE.parent/'inputs.py'
    raw=pin(path,'a4574e269a35cad372ff32f730c2a6024b2fb5867db70c6d41955a65a9f17270')
    body=[t for t in ast.parse(raw).body if isinstance(t,ast.ClassDef) and t.name=='Reader']
    assert len(body)==1
    scope=dict(np=np,math=math,struct=struct)
    exec(compile(ast.Module(body=body,type_ignores=[]),str(path),'exec'),scope)
    return scope['Reader']


def strings(z,topic):
    for item in z.infolist():
        if not item.filename.endswith('/'+topic+'.cdr'):
            continue
        b=z.read(item)
        assert b[:4]==b'\0\1\0\0'
        n=struct.unpack_from('<I',b,4)[0]
        assert n>=2 and 8+n<=len(b)<=11+n and b[7+n]==0
        yield json.loads(b[8:7+n]),sha(b)


def prefix(tag):
    cfg=CASES[tag]
    end=cfg['targets'][-1]
    folder=ROOT/cfg['folder']
    assert folder.resolve()==folder
    Reader=decode_reader()
    pages=[]
    fresh=[]
    chain='0'*64
    accepted=callbacks=v=0
    pending=None
    last_status=None
    archive_sha=sha256()
    nav_sha=sha256()
    published=sha256()
    trace_sha=sha256()
    with ExitStack() as stack:
        journal=stack.enter_context((folder/'planning_order.jsonl').open('rb'))
        track=stack.enter_context((folder/'feedback/trajectory.jsonl').open('rb'))
        feedback=stack.enter_context((folder/'feedback/published_feedback.jsonl').open('rb'))
        wire=stack.enter_context(ZipFile(folder/'wire.zip'))
        consumed=stack.enter_context(ZipFile(folder/'consumer_cdr.zip'))
        observed=stack.enter_context(ZipFile(folder/'rejection_cdr.zip'))
        code=strings(wire,'navigation_status')
        events=strings(wire,'execution_status')
        # Read only the sealed prefix. In particular, the final NAV comes
        # from raw wire CDR, never from the following vehicle observation.
        for b in journal:
            row=json.loads(b)
            sig=row.pop('sha256')
            assert row['prev']==chain and row['seq']==2*v+callbacks+1+int(pending is not None)
            assert sha(canonical(row))==sig
            chain=sig
            if row['kind']=='execution':
                assert pending is None and row['exception'] is None and type(row['accepted']) is bool
                event,raw_sha=next(events)
                line=next(feedback)
                assert json.loads(row['raw'])==json.loads(line)==event
                published.update(canonical([raw_sha,sha(line),row['accepted']]))
                accepted+=int(row['accepted'])
                callbacks+=1
            elif row['kind']=='join':
                ns=(v+1)*TICK
                assert pending is None and row['ns']==ns
                line=next(track)
                trace_sha.update(line)
                q=json.loads(line)
                assert q['stamp_ns']==ns and q['source_status']==last_status
                if v:
                    assert q['source_version']==v and q['nav_ack_ns']==last_status['stamp_ns']==v*TICK
                    assert last_status['ok'] or not(q['signed_m'] or q['turn_rad'])
                for kind in ('ht','odom'):
                    name=f'{ns}/{kind}.cdr'
                    data=consumed.read(name)
                    assert data==observed.read(name) and sha(data)==row['hashes'][kind]
                    reader=Reader(data)
                    if kind=='ht':
                        # Header and full binary layout only. No derived terrain or map.
                        packet=reader.grid(ns)
                        assert packet['s'].shape==(8,241,241)
                        del packet
                    else:
                        pose,_=reader.odom(ns)
                        assert math.dist(q['odom_xyyaw'][:2],pose[:2])<1e-7
                        assert abs(math.remainder(q['odom_xyyaw'][2]-pose[2],math.tau))<1e-7
                archive_sha.update(canonical([ns,row['hashes']]))
                pending=ns
            else:
                assert row['kind']=='issued' and pending==row['ns']==(v+1)*TICK
                v+=1
                status,raw_sha=next(code)
                assert row['version']==status['version']==v and status['stamp_ns']==status['plan_ns']==pending
                assert status['search_profile']=='baseline' and row['study']['policy']==cfg['policy']
                assert row['stable_sha256']==sha(canonical({k:z for k,z in status.items() if k not in ('planner_ms','map_ms')}))
                assert row['choice_sha256']==sha(canonical(status.get('exploration_choice')))
                nav_sha.update(canonical([v,raw_sha]))
                if row['fresh']:
                    fresh.append(v)
                if v in cfg['targets']:
                    study=row['study']
                    menu=status['exploration_choice']['route_audit']['menu'] if status['ok'] else study['denied_menu']
                    assert row['fresh'] and menu['ports']==row['failure_and_ports']['ports']
                    assert menu['root']==status['grid_root'] and sha(canonical(menu))==study['menu_sha256']
                    assert menu['budget_ns']==15000000000
                    assert all(len(p)==4 and p[3] is None for p in menu['ports'])
                    pages.append(dict(version=v,seq=row['seq'],callbacks=callbacks,chain=chain,
                          root=menu['root'],evidence_sha256=study['evidence_sha256'],menu_sha256=study['menu_sha256'],
                          nav_sha256=raw_sha,stable_sha256=row['stable_sha256'],original_status=status['status'],
                          bootstrap=menu['bootstrap'],final_batch=menu['ports'],earlier_batches='pending original _menu replay',
                          original_first_failures=study['first_failures'],recorded_first=len(menu['first']),
                          original_search_failures=[q for q in study['failures'] if q['start']==menu['root']],
                          positions=len(set(tuple(p[:2]) for p in menu['ports'])),actual_raw_trials=study['raw_trials']))
                pending=None
                last_status=status
                if v==end:
                    assert row['seq']==cfg['seq'] and chain==cfg['chain']
                    break
    assert v==end and pending is None and [p['version'] for p in pages]==cfg['targets']
    assert tag!='indoor391' or fresh==cfg['targets']
    return dict(case=tag,folder=str(folder),v=v,previous_executed=v-1,received_feedback=callbacks,accepted_feedback=accepted,
                inputs=2*v,matching_observer_packets=2*v,bindings_sha256=archive_sha.hexdigest(),
                feedback_sha256=published.hexdigest(),navigation_cdr_sha256=nav_sha.hexdigest(),
                recorded_entities_sha256=trace_sha.hexdigest(),chain=chain,fresh_in_prefix=fresh,pages=pages)


def main():
    assert not sys.argv[1:]
    report=dict(stage='input integrity and original recorded menus only',protocol=REGISTER,
                script=sha(Path(__file__).read_bytes()),sources=bindings(),cases=[prefix(tag) for tag in CASES],
                active_search=False,policy_replayed=False,simulator=False,ros=False)
    assert not any(k.split('.')[0] in ('scout_navigation','scout_exploration','rclpy','launch','cupy','torch') for k in sys.modules)
    sys.stdout.buffer.write(canonical(report)+b'\n')


if __name__=='__main__':
    main()
