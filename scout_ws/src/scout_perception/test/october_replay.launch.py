"""Start only the frozen automation planner, primary audit and real bag pipeline."""
from pathlib import Path
import os
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown
from launch_ros.actions import Node
from scout_perception.runtime import gpu_env, WEIGHTS
sys.path.insert(0,str(Path(__file__).resolve().parent))
import october_replay as ctl


def command(role):
    opts=ctl.parameters(role)
    argv=[sys.executable,'-B',str(Path(__file__).resolve().with_name('october_process.py')),role,'--ros-args']
    for name,value in opts.items():
        text=str(value).lower() if isinstance(value,bool) else str(value)
        argv.extend(['-p',name+':='+text])
    return argv


def description(folder):
    env=gpu_env()
    cache=Path('evidence/perception').resolve(strict=True)
    env.update(CUPY_CACHE_DIR=str(cache/'cupy_cache'),CUDA_CACHE_PATH=str(cache/'cuda_cache'))
    return LaunchDescription([
        ExecuteProcess(cmd=command('planner'),output='screen',name='october_planner',
                       on_exit=Shutdown(reason='frozen planner exited')),
        Node(package='scout_bringup',executable='audit',output='screen',parameters=[
             {'output_file':str(folder/'replay.jsonl'),'show_overlay':False,'replay_display':True}],
             on_exit=Shutdown(reason='primary audit exited')),
        ExecuteProcess(cmd=command('producer'),output='screen',name='october_perception',additional_env=env,
                       on_exit=Shutdown(reason='real GPU replay exited'))
    ])


def generate_launch_description():
    folder=Path(os.environ['SCOUT_OCTOBER_OUTPUT'])
    ctl.check_run(folder)
    if (folder/'replay.jsonl').exists():
        raise FileExistsError(folder/'replay.jsonl')
    return description(folder)
