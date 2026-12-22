"""Read-only launch, dependency and asset checks. Does not instantiate any ROS node."""
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from pathlib import Path
import os
import hashlib
import json
import xml.etree.ElementTree as ET
import sys

here=Path(__file__).resolve().parent
workspace=here.parents[2]
archive=Path('/mnt/data/lzz/Scout_project/home/lzz')
work=Path('/mnt/data/lzz/Orin/workspace')
scenario=archive/'Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env/qcap_in_q2/scenario'
assets=archive/'TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh/indoor'
weight=archive/'ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth'
packages=['scout_bringup','scout_sim','scout_navigation','scout_perception']
prefixes={k:Path(get_package_prefix(k)) for k in packages}
share=Path(get_package_share_directory('scout_bringup'))
files=dict(gzserver=work/'sim_arm64/prefix/bin/gzserver',
           world=scenario/'scout.world',table=scenario/'rays.bin',weights=weight,
           indoor_sdf=assets/'model.sdf',indoor_dae=assets/'meshes/indoor.dae',
           simulator=prefixes['scout_sim']/'lib/libscout_aede.so',
           executor=prefixes['scout_sim']/'lib/scout_sim/execute_path.py',
           planner=prefixes['scout_navigation']/'lib/scout_navigation/planner',
           perception=prefixes['scout_perception']/'lib/scout_perception/perception',
           launch=share/'launch/navigation.launch.py')
def digest(p):
    with p.open('rb') as stream:
        state=hashlib.sha256()
        for block in iter(lambda:stream.read(2**20),b''):
            state.update(block)
        return state.hexdigest()
manifest={k:dict(path=str(f),bytes=f.stat().st_size,sha256=digest(f)) for k,f in files.items()}
meta=json.loads((scenario/'setup.json').read_text())
argv=(here/'launch_args.txt').read_text()
tree=ET.parse(files['world'])
checks=dict(local_mode=os.environ.get('ROS_DOMAIN_ID')=='77' and os.environ.get('ROS_LOCALHOST_ONLY')=='1',
    no_remote_server=not bool(os.environ.get('ROS_DISCOVERY_SERVER')),
    entry_accepts_options=all("'"+k+"'" in argv for k in ('scene','goal','variance_profile','rviz','record','sim_nav_timeout')),
    base_origin=meta['model']['start']==[0.,0.,0.],scene=meta['original_scene']=='indoor',
    world_and_table=all(meta[k]==manifest[k]['sha256'] for k in ('world','table')),
    weights=manifest['weights']['sha256']=='0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4',
    executables=all(os.access(files[k],os.X_OK) for k in ('gzserver','executor','planner','perception')),
    laser=tree.find(".//plugin[@name='scout_rolling_laser']") is not None,
    entity=tree.find(".//plugin[@name='gazebo_ros_state']") is not None)
result=dict(phase='offline_launch_preflight_only',checks=checks,assets=manifest,
            planned_inputs=['scene:=indoor','variance_profile:=cmu','goal:=x,y,yaw','rviz:=false','record:=new local JSONL'],
            exclusions=['No intermediate targets, door coordinates, paths, geometry or future measurements supplied to planner.',
                        'This check does not start Gazebo, DDS or GPU and does not certify reachability.'])
print(json.dumps(result,indent=2))
raise SystemExit(int(not all(checks.values())))
