"""Resolve only launch substitutions before the first node. Never execute a Node or include the simulator."""
from pathlib import Path
import json
import os
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from scout_bringup.launch_system import simulation

HERE=Path(__file__).resolve().parent


def planner(config):
    context=LaunchContext()
    context.launch_configurations.update(config)
    for action in simulation('navigation').entities:
        if isinstance(action,Node):
            assert context.environment['ROS_DOMAIN_ID']=='77' and context.environment['ROS_LOCALHOST_ONLY']=='1'
            assert not context.environment.get('ROS_DISCOVERY_SERVER')
            params,=evaluate_parameters(context,action._Node__parameters)
            return params
        assert isinstance(action,(DeclareLaunchArgument,OpaqueFunction))
        for child in action.execute(context) or []:
            assert not isinstance(child,Node)
            child.execute(context)
    raise ValueError('No planner declaration')


def check():
    args=json.loads((HERE.parent/'indoor_door_probe01/cmd.json').read_text())
    before=dict(k.split(':=',1) for k in args[4:-1])
    after=dict(before,prefix_profile='sensor')
    old=planner(before)
    now=planner(after)
    assert now==dict(old,prefix_profile='sensor')
    assert now['scanner_profile']=='aede_planar_helios' and now['default_goal']=='1.16,16.36,1.5707963267948966'
    assert now['mode']=='navigation' and now['sim_prior'] and now['use_sim_time']
    assert now['search_profile']=='baseline' and now['update_profile']=='full'
    bad=[]
    for key,value in [('goal','auto'),('goal',''),('domain_id','85'),('use_sim_time','false')]:
        try:
            planner(dict(after,**{key:value}))
        except ValueError as exc:
            bad.append(dict(parameter=key,value=value,reason=str(exc)))
        else:
            raise ValueError((key,value))
    return dict(scope='Both argument sets resolved against the sensor-enabled installation. No planner or simulator process started.',
        old_command_in_new_install=old,selected=now,invalid_inputs_rejected=bad)


if __name__=='__main__':
    print(json.dumps(check(),indent=2))
