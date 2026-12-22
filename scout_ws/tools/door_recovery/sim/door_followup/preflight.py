"""Offline preflight for the exact committed five-package overlay. No ROS participants."""
from pathlib import Path
import hashlib
import importlib.util
import json
import os
import re
import subprocess
import tarfile
from ament_index_python.packages import get_package_prefix

HERE=Path(__file__).resolve().parent
WS=HERE/'frozen'
SOURCE='03cae8c7478afe23bf4d3d10abb9b3a0756e44ea'
ARCHIVE='4b5f310adf6d6c2eb4f224800a0efc196f000fba662b9787dc622f483d3cd343'
EXPECTED={'scene':'indoor','variance_profile':'cmu','terrain_profile':'flat','sim_step_period':'0.1',
          'sim_nav_timeout':'120.0','domain_id':'77','search_profile':'baseline','update_profile':'full',
          'prefix_profile':'progress'}
PACKAGES=('scout_bringup','scout_navigation','scout_perception','scout_exploration','scout_sim')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inspect_args():
    if os.environ.get('ROS_DOMAIN_ID')!='77' or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DISCOVERY_SERVER'):
        raise ValueError('Requires domain 77 on loopback')
    text=subprocess.check_output(['ros2','launch','scout_bringup','navigation.launch.py','--show-args'],text=True)
    groups=re.split(r"(?m)^    '([^']+)':\s*\n",text)
    fields=dict(zip(groups[1::2],groups[2::2]))
    defaults={k:re.search(r"\(default: '([^']*)'\)",v).group(1) for k,v in fields.items() if "(default: '" in v}
    validations={'defaults_match':all(defaults.get(k)==v for k,v in EXPECTED.items()),
                 'probe_available':"'probe'" in fields.get('prefix_profile',''),
                 'incremental_available':"'incremental'" in fields.get('update_profile','')}
    installed={}
    archive=HERE/'source.tar'
    assert digest(archive)==ARCHIVE
    with tarfile.open(archive,'r:') as tar:
        assert tar.pax_headers['comment']==SOURCE
        files=[m for m in tar if m.isfile()]
        for member in files:
            assert (WS/member.name).read_bytes()==tar.extractfile(member).read(),member.name
    for pkg in PACKAGES:
        prefix=Path(get_package_prefix(pkg))
        assert prefix.resolve()==WS/'install'/pkg
        if pkg!='scout_sim':
            origin=Path(importlib.util.find_spec(pkg).origin).resolve().parent
            assert origin.is_relative_to(prefix)
            for p in (WS/'src'/pkg/pkg).iterdir():
                if p.suffix in ('.py','.json'):
                    target=origin/p.name
                    assert target.read_bytes()==p.read_bytes(),str(p)
                    installed[str(target.relative_to(WS/'install'))]=digest(target)
        for src in (WS/'src'/pkg/'launch').glob('*.launch.py'):
            target=prefix/'share'/pkg/'launch'/src.name
            assert src.read_bytes()==target.read_bytes()
            installed[str(target.relative_to(WS/'install'))]=digest(target)
    for script in ('execute_path.py','check_sweep.py'):
        target=WS/'install/scout_sim/lib/scout_sim'/script
        assert target.read_bytes()==(WS/'src/scout_sim/scripts'/script).read_bytes()
        installed[str(target.relative_to(WS/'install'))]=digest(target)
    for key in ('scout_sim/lib/libscout_aede.so','scout_perception/lib/scout_perception/perception',
                'scout_navigation/lib/scout_navigation/planner','scout_bringup/lib/scout_bringup/audit'):
        installed[key]=digest(WS/'install'/key)
    old=json.loads((HERE.parent/'door_launch/preflight.json').read_text())['assets']
    for key in ('gzserver','weights','world','table','indoor_sdf','indoor_dae'):
        validations[key]=digest(Path(old[key]['path']))==old[key]['sha256']
    engine=digest(WS/'src/scout_navigation/scout_navigation/engine.py')
    probe=digest(WS/'src/scout_navigation/scout_navigation/probe.py')
    validations['corresponding_engine']=engine=='84e3a665a8ac843c40c4f9625f4e04d31eb8439529aa36f56c37ca03c2c08a41'
    validations['corresponding_probe']=probe=='dbe60e2a8a71d2af8ad737feebb06c4190d12b19d38c3ef7084fe02e6d3cb8b0'
    reference=json.loads((HERE.parent/'indoor_door_detour02/cmd.json').read_text())
    validations['fixed_reference']=reference[:-1]==['ros2','launch','scout_bringup','navigation.launch.py',
        'scene:=indoor','rviz:=false','search_profile:=baseline','variance_profile:=cmu','terrain_profile:=flat',
        'goal:=1.16,16.36,1.5707963267948966','prefix_profile:=detour']
    result=dict(commit=SOURCE,archive_sha256=ARCHIVE,source_count=len(files),defaults=defaults,
                checks=validations,installed=installed,available=all(validations.values()),
                simulator_binary_matches_old=installed['scout_sim/lib/libscout_aede.so']==old['simulator']['sha256'],
                selected=dict(prefix_profile='probe',update_profile='full',search_profile='baseline'))
    prior=HERE/'preflight.json'
    if prior.exists() and json.loads(prior.read_text())!=result:
        raise ValueError('Frozen build or selected configuration has changed')
    return result,text


if __name__=='__main__':
    report,_=inspect_args()
    print(json.dumps(report,indent=2))
    raise SystemExit(int(not report['available']))
