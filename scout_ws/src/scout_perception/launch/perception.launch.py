from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as Param
from scout_perception.runtime import gpu_env, WEIGHTS


def generate_launch_description():
    args = {'source':('bag',str), 'recording':('september',str), 'bag':('',str),
            'weights':(str(WEIGHTS),str),
            'rate':('1.0',float), 'max_frames':('0',int), 'use_sim_time':('true',bool),
            'hold':('true',bool), 'sync_nav':('false',bool), 'step':('false',bool),
            'step_from':('0',int), 'overlap_replay':('false',bool),
            'variance_profile':('auto',str), 'terrain_profile':('flat',str)}
    return LaunchDescription([
        *(DeclareLaunchArgument(k,default_value=default) for k,(default,_) in args.items()),
        Node(package='scout_perception',executable='perception',output='screen',
             parameters=[{k:Param(LC(k),value_type=t) for k,(_,t) in args.items()}],
             additional_env=gpu_env(), on_exit=Shutdown(reason='Scout perception exited'))
    ])
