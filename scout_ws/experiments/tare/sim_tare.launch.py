"""Explicit, isolated TARE experiment. Only start in a coordinated AEDE window."""
from pathlib import Path
import os
import re
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration as LC
from ament_index_python.packages import get_package_prefix
from scout_bringup.launch_system import local_domain, record_if_requested, sim_source


def planner(context):
    env = context.environment
    label = LC('label').perform(context)
    if not re.fullmatch('[a-zA-Z0-9_-]+',label):
        raise ValueError('new TARE evidence label required')
    if env.get('SCOUT_SIM_TRACE_RECEIPTS')!='1' or not env.get('SCOUT_SIM_EVIDENCE'):
        raise ValueError('SCOUT_SIM_EVIDENCE and SCOUT_SIM_TRACE_RECEIPTS=1 required')
    controller = Path(get_package_prefix('scout_sim'))/'lib/scout_sim/execute_path.py'
    if (env.get('SCOUT_SIM_OBSERVATION_LIMIT')!='391' or
            'SCOUT_SIM_OBSERVATION_LIMIT' not in controller.read_text()):
        raise ValueError('requires the dedicated 391-observation controller snapshot')
    if env.get('RMW_IMPLEMENTATION')!='rmw_cyclonedds_cpp' or any(
            env.get(k) for k in ('ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS','CYCLONEDDS_URI')):
        raise ValueError('local CycloneDDS only')
    script = Path(__file__).resolve().with_name('sim_planner.py')
    if (script.parents[2]/'evidence/tare'/label).exists() or Path(env['SCOUT_SIM_EVIDENCE']).exists():
        raise FileExistsError('choose new evidence locations')
    return [ExecuteProcess(name='planner',cmd=['/usr/bin/python3','-B',str(script),'--scene',LC('scene'),'--label',label],
                           output='screen',additional_env={'OMP_NUM_THREADS':'1',
                           'OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','NUMEXPR_NUM_THREADS':'1'},
                           sigterm_timeout='15',sigkill_timeout='15',on_exit=Shutdown(reason='TARE planner exited'))]


def generate_launch_description():
    assets = Path(os.environ.get('SCOUT_ASSETS','/mnt/data/lzz/Scout_project/home/lzz'))
    weights = assets/'ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth'
    fixed = dict(variance_profile='cmu',terrain_profile='flat',domain_id='77',use_sim_time='true',
                 sim_step_period='0.1',sim_nav_timeout='120.0')
    return LaunchDescription([
        DeclareLaunchArgument('label'),DeclareLaunchArgument('scene',default_value='indoor',choices=['indoor','tunnel']),
        DeclareLaunchArgument('record',default_value=''),DeclareLaunchArgument('rviz',default_value='false',choices=['false']),
        DeclareLaunchArgument('weights',default_value=str(weights)),
        *[DeclareLaunchArgument(k,default_value=v,choices=[v]) for k,v in fixed.items()],
        OpaqueFunction(function=local_domain,kwargs={'sim':True}),OpaqueFunction(function=planner),
        OpaqueFunction(function=record_if_requested,kwargs={'replay_display':False}),
        OpaqueFunction(function=sim_source)])
