"""No simulation or DDS. Check the layered install, actual launch arguments and pinned assets."""
import hashlib
import importlib.util
import json
import os
import re
import subprocess
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from archive import DEFAULT,output_parent

HERE=Path(__file__).resolve().parent
from snapshot import ROOT,INSTALL,SOURCE,COMMIT,LIB,capture
PROBE=HERE.parent/'door_followup'
NEW=('scout_navigation','scout_bringup')
OLD=('scout_perception','scout_exploration','scout_sim')
BASE='03cae8c7478afe23bf4d3d10abb9b3a0756e44ea'
PLUGIN='bad64afa179345ee661d9c4ae896671042726020383d5ac9de3e9524586937a1'
LASER='2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662'


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def inspect_args():
    if os.getenv('ROS_DOMAIN_ID')!='77' or os.getenv('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DISCOVERY_SERVER'):
        raise ValueError('Requires domain 77 on loopback')
    output_parent(DEFAULT)
    frozen=json.loads((HERE/'frozen.json').read_text())
    baseline=json.loads((PROBE/'preflight.json').read_text())
    if capture()!=frozen:
        raise ValueError('Clean source or installed file inventory changed')
    assert frozen['commit']==COMMIT and baseline['commit']==BASE
    prefixes={}
    installed={}
    expected_env={str(INSTALL/p) for p in NEW+OLD}|{'/opt/ros/humble'}
    assert set(os.environ['AMENT_PREFIX_PATH'].split(os.pathsep))==expected_env
    for pkg in NEW+OLD:
        prefix=Path(get_package_prefix(pkg)).resolve()
        assert prefix==INSTALL/pkg, str(prefix)
        prefixes[pkg]=str(prefix)
        def collect(target,path):
            assert not target.is_symlink() and sha(target)==sha(path),str(path)
            installed[str(target.relative_to(INSTALL))]=sha(target)
        if pkg!='scout_sim':
            mod=Path(importlib.util.find_spec(pkg).origin).resolve().parent
            assert mod.is_relative_to(prefix)
            for path in (SOURCE/'src'/pkg/pkg).iterdir():
                if path.suffix in ('.py','.json'):
                    collect(mod/path.name,path)
        for path in (SOURCE/'src'/pkg/'launch').glob('*.launch.py'):
            collect(prefix/'share'/pkg/'launch'/path.name,path)
        for key in baseline['installed']:
            if key.startswith(pkg+'/') and key not in installed:
                installed[key]=sha(INSTALL/key)
    for path in (SOURCE/'src/scout_sim/scripts').glob('*.py'):
        collect(INSTALL/'scout_sim/lib/scout_sim'/path.name,path)
    collect(INSTALL/'scout_bringup/share/scout_bringup/rviz/scout.rviz',SOURCE/'src/scout_bringup/rviz/scout.rviz')
    assert installed[LIB]==PLUGIN
    changed=sorted(key for key,v in installed.items() if key in baseline['installed'] and baseline['installed'][key]!=v)
    added=sorted(set(installed)-set(baseline['installed']))
    assert all('/scout_sim/execute_path.py' not in k and '/scout_sim/check_sweep.py' not in k for k in changed)
    assets=json.loads((HERE.parent/'door_launch/preflight.json').read_text())['assets']
    for key in ('gzserver','weights','world','table','indoor_sdf','indoor_dae'):
        assert sha(Path(assets[key]['path']))==assets[key]['sha256'],key
    assert assets['table']['sha256']==LASER
    setup=json.loads(Path(assets['table']['path']).with_name('setup.json').read_text())
    assert setup['original_scene']=='indoor' and setup['model']['start']==[0.,0.,0.] and setup['table']==LASER
    ref=json.loads((HERE.parent/'indoor_door_probe01/cmd.json').read_text())
    assert ref[:-1]==['ros2','launch','scout_bringup','navigation.launch.py','scene:=indoor','rviz:=false',
                      'search_profile:=baseline','variance_profile:=cmu','terrain_profile:=flat',
                      'goal:=1.16,16.36,1.5707963267948966','prefix_profile:=probe']
    launch=(SOURCE/'src/scout_bringup/scout_bringup/launch_system.py').read_text()
    assert '"scanner_profile"' in launch and 'aede_planar_helios' in launch
    from scout_navigation.engine import Engine
    opts=dict(sim_prior=True,prefix_profile='sensor',search_profile='baseline',update_profile='full')
    try:
        Engine(ref[-3].split(':=')[1],**opts)
    except ValueError:
        pass
    else:
        raise ValueError('Calibrated scanner must be required')
    e=Engine(ref[-3].split(':=')[1],scanner_profile='aede_planar_helios',**opts)
    assert e.scanner_profile=='aede_planar_helios' and e.prefix_profile=='sensor'
    text=subprocess.check_output(['ros2','launch','scout_bringup','navigation.launch.py','--show-args'],text=True)
    parts=re.split(r"(?m)^    '([^']+)':\s*\n",text)
    fields=dict(zip(parts[1::2],parts[2::2]))
    defaults={k:re.search(r"\(default: '([^']*)'\)",v).group(1) for k,v in fields.items() if "(default: '" in v}
    assert defaults==baseline['defaults'],(defaults,baseline['defaults'])
    assert "'sensor'" in fields['prefix_profile'] and "'probe'" in fields['prefix_profile']
    from resolve import check
    resolved=check()
    assert resolved==json.loads((HERE/'resolved.json').read_text())
    result=dict(frozen_sha256=sha(HERE/'frozen.json'),changed=changed,added_to_inventory=added,commit=COMMIT,
       source_count=frozen['source_count'],installed_file_count=frozen['installed_count'],resolved=resolved,
       defaults=defaults,prefixes=prefixes,installed=installed,available=True,simulator_binary_matches_old=frozen['same_binary'],
       input_table_sha256=LASER,scanner_profile='aede_planar_helios',reference=ref[:-1],
       selected=dict(prefix_profile='sensor',update_profile='full',search_profile='baseline'),
       trial_command_without_record=ref[:-2]+['prefix_profile:=sensor'])
    if (HERE/'preflight.json').exists() and json.loads((HERE/'preflight.json').read_text())!=result:
        raise ValueError('Source, overlay or declared parameters changed')
    return result,text


if __name__=='__main__':
    report,_=inspect_args()
    print(json.dumps(report,indent=2,allow_nan=False))
