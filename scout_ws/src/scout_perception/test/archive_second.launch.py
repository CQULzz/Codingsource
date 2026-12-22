"""Existing replay planner and auditor with an isolated passive GPU capture process."""
from pathlib import Path
import os
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown
from scout_bringup.launch_system import common
from scout_perception.runtime import gpu_env, RAW, WEIGHTS


def generate_launch_description():
    if 'SCOUT_REAL86_OUTPUT' not in os.environ:
        raise RuntimeError('Use archive_second.sh to prepare a unique recording directory')
    bag=RAW/'rosbag2_2026_09_01-16_38_58'
    details=Path(__file__).resolve().with_name('archive_second_gpu.py')
    args=['source:=bag','bag:='+str(bag),'weights:='+str(WEIGHTS),'rate:=1.0',
          'max_frames:=0','use_sim_time:=true','hold:=false','step:=false',
          'sync_nav:=true','variance_profile:=t119','terrain_profile:=flat']
    cmd=[sys.executable,str(details),'--ros-args']
    for arg in args:
        cmd.extend(['-p',arg])
    return LaunchDescription([
        *common('navigation',False,'auto','86'),
        ExecuteProcess(cmd=cmd,additional_env=gpu_env(),output='screen',name='archive_perception',
                       on_exit=Shutdown(reason='GPU replay process exited'))
    ])
