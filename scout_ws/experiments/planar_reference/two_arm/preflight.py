"""Runtime binding for the frozen v32 supervisor. Imported only on an explicitly reserved start."""
import os
import sys
from importlib.util import find_spec
from importlib.metadata import distribution
from pathlib import Path
from types import FunctionType
from deploy import V,OUT as HERE,SIM,INSTALL,ARMS,GOAL,OUTPUT,module,digest,load
from admission import PACKAGES,check as offline_check,PROTOCOL

SOURCE=V.parent/'four77_v31/source'
CASES={'tunnel193':('tunnel','cmu',GOAL)}
LIMIT=16384
PRESTART_BYTES=24*2**30
CONSUMER_BYTES=6*2**30
sys.path.insert(1,str(V))
p=module('v32_resolver',V/'preflight.py',load(PROTOCOL)['parent_tooling']['evidence/navigation/four77_v32/preflight.py'])
capture=p.capture
from planar_reference.measurement import Engine
from scout_navigation.node import Engine as LoadedEngine
assert LoadedEngine is Engine
resolve=FunctionType(p.resolve.__code__,dict(vars(p),Engine=Engine))
command=FunctionType(p.command.__code__,dict(vars(p),CASES=CASES,ARMS=ARMS,LIMIT=LIMIT))


def check():
    data=offline_check()
    assert os.environ['ROS_DOMAIN_ID']=='77' and os.environ['ROS_LOCALHOST_ONLY']=='1'
    assert os.environ['RMW_IMPLEMENTATION']=='rmw_cyclonedds_cpp'
    assert not any(os.getenv(k) for k in ('ROS_DISCOVERY_SERVER','CYCLONEDDS_URI','ROS_STATIC_PEERS','SCOUT_ASSETS'))
    assert set(os.environ['AMENT_PREFIX_PATH'].split(':'))=={str(INSTALL/k) for k in PACKAGES}|{'/opt/ros/humble'}
    for pkg in PACKAGES:
        prefix=Path(p.get_package_prefix(pkg))
        assert prefix==INSTALL/pkg
        if pkg!='scout_sim':
            assert Path(find_spec(pkg).origin).resolve().is_relative_to(prefix)
    assert Path(distribution('scout-navigation').locate_file('')).resolve().is_relative_to(INSTALL/'scout_navigation')
    for pkg in ('planar_reference','planar_reference.measurement','scout_navigation.node'):
        assert Path(find_spec(pkg).origin).resolve().is_relative_to(INSTALL/'scout_navigation')
    for arm in ARMS:
        cmd=command('tunnel193',arm)
        params=resolve(cmd)
        assert dict(cmd=cmd,params=params)==data['cases']['tunnel193/'+arm]
    assert PRESTART_BYTES==data['storage']['required_before_arm'] and CONSUMER_BYTES==data['storage']['consumer_reserve']
    return data
