"""Stage exact copies of four77_v32 packages plus a private, counted planner. No ROS imports."""
import difflib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import sys
import zipfile

if not __debug__:
    raise RuntimeError('requires Python assertions')
HERE = Path(__file__).resolve().parent
P = HERE.parent
WS = P.parents[1]
VAULT = WS/'evidence/garage/planar_reference_01'
OUT = VAULT/'two_arm'
INSTALL = OUT/'install'
BUNDLE = VAULT/'v32_cpu'
V = WS/'evidence/navigation/four77_v32'
SIM = WS/'evidence/sim'
REF = V.parent/'indoor276_stdin01'
REVIEW = V.parent/'long_pair01/evaluate.py'
OUTPUT = Path('/mnt/data/scout_research_20261219/sim77_planar_pair01')
ARMS = ('planar_mean','planar_mean_ps16')
GOAL = (-7.68,2.88,-0.7853981633974483)
PKG = Path('scout_navigation/lib/python3.10/site-packages')
NAV = INSTALL/PKG
FROZEN = '634541b9dce2d3e15ff46d141b56b9410165beb78587fa4cbcc7251e0a9336e9'
ZIP = 'c9073b86dcb3b142925e14c12269d8ddd99e51e1b5fdcaec8003a476f3f70e11'
REGISTERED = 'ed5bd206b95d72dc2e4dddb5414ce41bd8c9f26ba06eee9afa5636e5dce622e3'
import hashlib
def module(name,path,expected):
    assert hashlib.sha256(path.read_bytes()).hexdigest()==expected, path
    spec=importlib.util.spec_from_file_location(name,path)
    m=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m

cpu = module('frozen_planar',P/'v32_cpu/seal.py','337e9c85464a7ca086f3ef1927c44e2855ae5e78c3b9c5741103c8eea46ac355')
sha,digest,pin,compact = cpu.sha,cpu.digest,cpu.pin,cpu.compact
assert cpu.WS==WS and cpu.V==V


def load(f):
    return json.loads(f.read_bytes())


def keep(path,data):
    with path.open('xb') as f:
        f.write(compact(data)+b'\n')


def folders(arm):
    assert arm in ARMS
    p=OUTPUT/('tunnel193_'+arm+'_pair01')
    return p,p.with_name(p.name+'_consumer')


def design():
    pin(OUT/'REGISTERED.md',REGISTERED)
    doc,c,checked=cpu.static_check()
    frozen=json.loads(pin(BUNDLE/'frozen/seal.json',FROZEN))
    assert doc['installed'] and frozen['verified']==checked
    assert tuple(q['profile'] for q in c['profiles'])==ARMS
    assert c['origin']==[0,0,0] and tuple(map(float,c['goal'].split(',')))==GOAL
    assert frozen['runtime']==c['runtime'] and frozen['version']==cpu.SEAL
    diff,_,profiles=cpu.stage_diff(doc,c)
    assert sha(diff.encode())==frozen['overlay_diff_sha256']
    assert profiles==frozen['parameters']
    cases={}
    base=doc['cases']['tunnel193/full_grid']
    for arm in ARMS:
        p=profiles[arm]
        params=p['projected_parameters']
        cmd=base['cmd'][:4]+p['projected_launch_arguments']
        assert params==dict(base['params'],search_profile=arm)
        assert cmd[4:]==['scene:=tunnel','rviz:=false','search_profile:='+arm,'variance_profile:=cmu',
                         'terrain_profile:=flat','prefix_profile:=progress','update_profile:=full',
                         'action_budget:=16384','goal:='+c['goal']]
        cases['tunnel193/'+arm]=dict(cmd=cmd,params=params)
    expected={'planar_reference/'+k:v for k,v in frozen['runtime'].items()}
    expected['planar_reference/__init__.py']=sha(b'')
    archive=BUNDLE/'planar_cpu_v32.zip'
    assert digest(archive)==ZIP
    payload={}
    with zipfile.ZipFile(archive) as z:
        assert sorted(z.namelist())==sorted(expected)
        for k,h in expected.items():
            assert not Path(k).is_absolute() and '..' not in Path(k).parts
            b=z.read(k)
            assert sha(b)==h
            payload[PKG/k]=b
    payload[PKG/'planar_reference/measurement.py']=(HERE/'measurement.py').read_bytes()
    changes={
        cpu.NODE:[('from .engine import Engine','from planar_reference.measurement import Engine'),
                  ('row.update(status="work_budget",action_work=self.e.mission.layer.report())',
                   'row.update(status="work_budget",action_work=self.e.mission.layer.report(),planar_account=self.e.account())')],
        cpu.BRINGUP:[('["direct_hybrid", "full_grid"] if prefix else []',
                      '["direct_hybrid", "full_grid", "planar_mean", "planar_mean_ps16"] if prefix else []')]}
    patch=''
    for path,pairs in changes.items():
        k=path.relative_to(cpu.INSTALL)
        a=b=path.read_text()
        for old,new in pairs:
            assert b.count(old)==1
            b=b.replace(old,new)
        patch+=''.join(difflib.unified_diff(a.splitlines(True),b.splitlines(True),fromfile='v32/'+str(k),tofile='two_arm/'+str(k)))
        payload[k]=b.encode()
    for k,b in payload.items():
        compile(b,str(k),'exec')
    old=doc['installed']
    updates={str(k):sha(b) for k,b in payload.items()}
    assert set(old)&set(updates)=={str(k.relative_to(cpu.INSTALL)) for k in changes}
    assert all(old[k]!=h for k,h in updates.items() if k in old)
    installed=old|updates
    cap=dict(doc['capture'],files=dict(doc['capture']['files']))
    cap['files']['src/scout_navigation/scout_navigation/node.py']=updates[str(cpu.NODE.relative_to(cpu.INSTALL))]
    cap['parent_files']=doc['capture']['files']
    cap['note']='Original capture hooks preserved. Planner loads the counted Engine and also reports interrupted maintenance.'
    data=dict(registered=REGISTERED,parent=cpu.SEAL,cpu=FROZEN,zip=ZIP,verified_parent=checked,
              root=str(INSTALL),installed=installed,deploy_delta=updates,overlay_diff=sha(patch.encode()),
              cases=cases,storage=dict(doc['storage'],output=str(OUTPUT)),capture=cap,
              plugin=doc['plugin'],assets=doc['assets'],parent_tooling=doc['tooling'],base=doc['base'])
    return data,payload,patch


def validate(data):
    assert INSTALL.resolve()==INSTALL
    assert cpu.inventory(INSTALL,data['installed'])==197
    assert not any(INSTALL.rglob('*.pyc'))
    for k in data['installed']:
        if (cpu.INSTALL/k).is_file():
            assert ((INSTALL/k).stat().st_mode & 0o111)==((cpu.INSTALL/k).stat().st_mode & 0o111)
    for k in ('local_setup.bash','scout_sim/lib/libscout_aede.so',
              'scout_navigation/lib/scout_navigation/planner','scout_sim/lib/scout_sim/execute_path.py'):
        assert (INSTALL/k).is_file()
    assert digest(OUT/'install.diff')==data['overlay_diff']
    assert load(OUT/'deployment.json')==data
    return data


def check_deployment():
    return validate(design()[0])


def stage():
    assert not any(os.path.lexists(p) for p in (INSTALL,OUT/'install.diff',OUT/'deployment.json',OUTPUT))
    data,payload,patch=design()
    shutil.copytree(cpu.INSTALL,INSTALL,ignore=shutil.ignore_patterns('__pycache__'))
    cpu.inventory(INSTALL,load(V/'seal.json')['installed'])
    for k,b in payload.items():
        f=INSTALL/k
        assert f.resolve().is_relative_to(INSTALL)
        f.parent.mkdir(parents=True,exist_ok=True)
        if f.exists():
            assert k in (cpu.NODE.relative_to(cpu.INSTALL),cpu.BRINGUP.relative_to(cpu.INSTALL))
        f.write_bytes(b)
    with (OUT/'install.diff').open('x') as fp:
        fp.write(patch)
    keep(OUT/'deployment.json',data)
    return validate(data)


if __name__=='__main__':
    assert sys.argv[1:] in (['install'],['check'])
    data=stage() if sys.argv[1]=='install' else check_deployment()
    print(json.dumps(dict(installed=len(data['installed']),delta=len(data['deploy_delta']),
                          binding=digest(OUT/'deployment.json'),root=str(INSTALL))))
