"""Immutable resources and single-arm admission. CPU checks never import launch/DDS or take a lock."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from deploy import (WS,HERE,OUT,V,SIM,INSTALL,NAV,OUTPUT,ARMS,GOAL,REF,REVIEW,
                    module,check_deployment,sha,digest,pin,compact,folders,load,keep)
from costs import verify_cpu

REF_HASH='9617dcf634d0e37ab125963dc8bbbcff4069e64a03ace9cc7a71559538faad0f'
REVIEW_HASH='8b6f4d5d3923b6e0fc3a3eced6d7621f5dace2c1503f526a92a07c95b92a6be8'
PROTOCOL=OUT/'seal.json'
ref=json.loads(pin(REF/'registration.json',REF_HASH))['binding']
indoor=module('stdin_guard',REF/'registered.py',ref['script_hashes']['registered.py'])
guard=indoor.old
assert guard.ROOT==WS and guard.DRIVER==V
PACKAGES=('scout_bringup','scout_navigation','scout_exploration','scout_perception','scout_sim')


def ticket(arm,suffix):
    assert arm in ARMS and suffix in ('before','driver_ok','after','rejected')
    return OUT/(arm+'_'+suffix+'.json')


def driver():
    source,diff=indoor.driver()
    assert sha(source.encode())==ref['effective_sha256'] and diff==ref['diff']==(REF/'study.diff').read_text()
    assert source.count('stdin=subprocess.DEVNULL')==1
    assert source.count('launch.send_signal(signal.SIGINT)')==1
    assert source.count('launch.wait(timeout=30)')==source.count('launch.wait(timeout=12)')==1
    compile(source,'<planar_study>','exec')
    return source


def reviewer():
    """Keep the original verifier. Exclude absent legacy clock fields from time summaries."""
    source=pin(REVIEW,REVIEW_HASH).decode()
    for key in ('map_ms','planner_ms'):
        old="quant([r['"+key+"'] for r in rcpts])"
        assert source.count(old)==1
        source=source.replace(old,"quant([r['"+key+"'] for r in rcpts if '"+key+"' in r])")
    compile(source,'<planar_close>','exec')
    return source


def references():
    paths={REF/'registration.json':REF_HASH,REVIEW:REVIEW_HASH}
    paths.update({REF/k:v for k,v in ref['script_hashes'].items()})
    paths.update({Path(k):v for k,v in ref['references'].items()
                  if k.endswith(('entry.py','verified.json','study.py','seal.json'))})
    paths.update({f:v for f,v in guard.CHECKS.items() if f.suffix=='.py'})
    for f,v in paths.items():
        assert digest(f)==v,f
    return {str(k.relative_to(WS)):v for k,v in paths.items()}


def freeze():
    if not __debug__ or Path.cwd()!=WS or sys.executable!='/usr/bin/python3':
        raise RuntimeError('Run from scout_ws with /usr/bin/python3 -B and assertions enabled')
    data=check_deployment()
    assert ref['parent']==data['parent'] and ref['assets']==data['assets']
    refs=references()
    fixture=load(V.parent/'shutdown_cpu01/verified.json')
    assert all(digest(Path(k))==v for k,v in fixture['sources'].items())
    for trial in fixture['trials'].values():
        detached=trial['arms']['detached']
        assert detached['launch']['stdin']=='/dev/null' and detached['rc']==0
        assert len(detached['children'])==2
        assert all(q['signal']=='SIGINT' and q['exit']==0 for q in detached['children'].values())
    # The deploy manifest preserves original binary provenance. The run seal names its relocated path.
    prior_plugin=data['plugin']
    relocated=INSTALL/'scout_sim/lib/libscout_aede.so'
    assert digest(relocated)==prior_plugin['sha256']
    data['plugin']=dict(prior_plugin,path=str(relocated),parent_path=prior_plugin['path'],
                        dependency_check='dependency metadata from parent, binary byte-identical')
    assert not any((guard.FG/k).exists() for k in ('preflight.py','runtime.py'))
    assert not any((HERE/k).exists() for k in ('runtime.py','release.py','history.py','async_large.py','wire_large.py'))
    assert (OUT/'cpu_01/work.json').is_file() and verify_cpu(OUT/'cpu_01')==load(OUT/'cpu_01/work.json')
    assert (OUT/'registration.sha256').read_text().strip()==data['registered']+'  REGISTERED.md'
    files=sorted([f for f in HERE.iterdir() if f.suffix in ('.py','.bash') or f.name=='COLCON_IGNORE'])
    for f in files:
        assert f.is_file() and not f.is_symlink()
        if f.suffix=='.py':
            compile(f.read_bytes(),str(f),'exec')
        elif f.suffix=='.bash':
            subprocess.run(['/bin/bash','-n',str(f)],check=True)
    specs={}
    for arm in ARMS:
        path,con=folders(arm)
        cmd=data['cases']['tunnel193/'+arm]['cmd']
        specs[arm]=dict(main=str(path),consumer=str(con),launch=cmd+['record:='+str(path/'audit.jsonl')])
    assert data['storage']['required_before_arm']==24*2**30
    return dict(**data,deploy_sha256=digest(OUT/'deployment.json'),
                code={f.name:digest(f) for f in files},references=refs,order=list(ARMS),folders=specs,
                cpu_checks={f.name:digest(f) for f in (OUT/'cpu_01').iterdir() if f.is_file()},
                scenario='tunnel193',label='pair01',domain=77,mission_origin=[0.,0.,0.],goal=list(GOAL),
                effective_study=sha(driver().encode()),effective_evaluate=sha(reviewer().encode()),
                scope='Isolated research pair. Host PTY per arm. Offline check grants no window or execution.',
                runtime_checks=['fresh paths','independent volume','owner identity','host and 77 lock',
                                'private package prefixes','resolved launch parameters','publisher count'])


def completed():
    data=freeze()
    qual=load(OUT/'qualification.json')
    assert qual['deployment']==data['deploy_sha256'] and qual['order']==data['order']
    assert qual['bindings']['verified_devnull_driver']==data['effective_study']
    assert qual['proof']['reference']==digest(OUT.parent/'price_review/equality.json')
    assert not qual['online_run'] and not qual['lock_acquired']
    data['qualification']=digest(OUT/'qualification.json')
    return data


def check():
    data=completed()
    assert data==load(PROTOCOL)
    assert digest(PROTOCOL)==(OUT/'seal.sha256').read_text().split()[0]
    return data


def free_paths(arm):
    assert arm in ARMS
    items=(*folders(arm),*(ticket(arm,k) for k in ('before','after','driver_ok','rejected')))
    return not any(os.path.lexists(p) for p in items)


def snapshot():
    assert OUTPUT.resolve()==OUTPUT and OUTPUT.parent.is_dir()
    assert OUTPUT.parent.stat().st_dev!=Path('/').stat().st_dev
    if os.path.lexists(OUTPUT):
        assert OUTPUT.is_dir() and OUTPUT.stat().st_dev==OUTPUT.parent.stat().st_dev
    return dict(free=shutil.disk_usage(OUTPUT.parent).free,unused={k:free_paths(k) for k in ARMS})


def evidence_check(after):
    assert after['accepted'] and after['lock_released'] and after['GPU_use_released']
    assert after['binding']==digest(PROTOCOL)
    for k,v in after['files'].items():
        assert not (OUTPUT/k).is_symlink() and digest(OUTPUT/k)==v


def authorize(arm,data):
    # No implicit retry after an interrupted first use.
    state=snapshot()
    assert state['free']>=data['storage']['required_before_arm']
    assert arm in ARMS and all(state['unused'][k] for k in ARMS[ARMS.index(arm):])
    if arm==ARMS[0]:
        assert not os.path.lexists(OUTPUT)
    for earlier in ARMS[:ARMS.index(arm)]:
        after=load(ticket(earlier,'after'))
        assert after['arm']==earlier and not os.path.lexists(ticket(earlier,'rejected'))
        assert digest(ticket(earlier,'before'))==after['before_sha256']
        assert digest(ticket(earlier,'driver_ok'))==after['driver_sha256']
        evidence_check(after)
    return state


def static():
    data=check()
    assert not ({'rclpy','launch','launch_ros','cupy','torch','gazebo_msgs'} & set(sys.modules))
    return dict(seal=digest(PROTOCOL),order=data['order'],installed=len(data['installed']),
                steps={k:r['reports'] for k,r in load(OUT/'cpu_01/pass.json')['arms'].items()},
                **snapshot(),nodes_started=False,lock_acquired=False,launch_resolved=False)


def seal():
    assert not os.path.lexists(PROTOCOL) and not os.path.lexists(OUTPUT)
    assert all(snapshot()['unused'].values())
    data=completed()
    keep(PROTOCOL,data)
    with (OUT/'seal.sha256').open('x') as f:
        f.write(digest(PROTOCOL)+'  seal.json\n')
    return static()
