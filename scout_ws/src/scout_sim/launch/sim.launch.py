"""Run only the local, paused AEDE server and its single-step controller."""
import atexit
import hashlib
import json
import os
from pathlib import Path
import secrets
import shutil
import socket
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def default_path(*names, fallback):
    return next((os.environ[name] for name in names if os.environ.get(name)), fallback)


def require_files(source, *paths):
    missing = [str(path) for path in paths if not path.is_file()]
    if missing:
        raise FileNotFoundError(f"Missing scout_sim files for {source}: " + ", ".join(missing))


def prepare(context):
    cfg = lambda k: LaunchConfiguration(k).perform(context)
    env = dict(context.environment)
    if env.get('ROS_DOMAIN_ID') != '77' or env.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('scout_sim requires ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77')
    if env.get('ROS_DISCOVERY_SERVER'):
        raise RuntimeError('Do not use a remote discovery server in local simulation')
    scene = cfg('scene').lower()
    scenario = {'indoor': 'qcap_in_q2', 'tunnel': 'longthrough_tu_a1'}[scene]
    archive = Path(cfg('sim_archive')).expanduser().resolve()
    root = Path(cfg('sim_workspace')).expanduser().resolve() / 'sim_arm64'
    cuda = Path(env.get('CUDA_ROOT') or '/usr/local/cuda').expanduser().absolute()
    prefix = Path(get_package_prefix('scout_sim'))
    assets = archive / 'Documents/Codex/2026-12-13/a-b-top1-top6-3/work'
    world = assets / 'night_1215/env' / scenario / 'scenario'
    mesh = archive / 'TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh'
    gz, deps = root / 'prefix', root / 'sysroot/usr'
    ros = root / 'ros_overlay/install'
    plugin = prefix / 'lib/libscout_aede.so'
    # Check external resources before creating an evidence folder or starting a child.
    require_files('the installed scout_sim package', plugin)
    require_files('sim_workspace / SCOUT_WORK', gz / 'bin/gzserver',
                  gz / 'share/gazebo-11/models/sun/model.sdf',
                  ros / 'gazebo_ros/lib/libgazebo_ros_init.so',
                  ros / 'gazebo_ros/lib/libgazebo_ros_state.so')
    if env.get('CUDA_ROOT') and not any(p.is_file() for p in (cuda / 'lib64').glob('libcudart.so*')):
        raise FileNotFoundError(f"Missing CUDA runtime under CUDA_ROOT: {cuda / 'lib64'}")
    require_files('sim_archive / SCOUT_ARCHIVE', world / 'setup.json',
                  world / 'scout.world', world / 'rays.bin', mesh / scene / 'model.config',
                  mesh / scene / 'model.sdf', mesh / scene / 'meshes' / (scene + '.dae'))
    meta = json.loads((world / 'setup.json').read_text())
    if meta['original_scene'] != scene or meta['model']['start'] != [0., 0., 0.]:
        raise RuntimeError('Unexpected AEDE scenario')
    for name, key in [('scout.world', 'world'), ('rays.bin', 'table')]:
        if hashlib.sha256((world / name).read_bytes()).hexdigest() != meta[key]:
            raise RuntimeError('Scenario data changed: ' + name)
    tree = ET.parse(world / 'scout.world')
    for uri in tree.findall('.//model/link/visual/geometry/mesh/uri'):
        visual = assets / 'scout_review/scout_urdf/meshes' / Path(uri.text).name
        require_files('sim_archive / SCOUT_ARCHIVE', visual)
        uri.text = visual.resolve(strict=True).as_uri()
    private = '/scout_sim/run_' + secrets.token_hex(8)
    run = Path(tempfile.mkdtemp(prefix='scout_gz77_'))
    atexit.register(shutil.rmtree, run, ignore_errors=True)
    evidence = cfg('sim_record_dir')
    if evidence:
        record = Path(evidence).expanduser().absolute()
        record.mkdir(parents=True, exist_ok=False)
        env['SCOUT_SIM_TRACE_DIR'] = str(record)
    else:
        record = run
        env.pop('SCOUT_SIM_TRACE_DIR', None)
    tree.find(".//plugin[@name='gazebo_ros_state']/ros/namespace").text = private
    laser = tree.find(".//plugin[@name='scout_rolling_laser']")
    laser.set('filename', str(plugin))
    laser.find('beams').text = str(world / 'rays.bin')
    laser.find('snapshot').text = str(record / 'gazebo_mesh.f64')
    tree.write(run / 'scout.world', encoding='utf-8', xml_declaration=True)

    # Restrict Gazebo's resource lookup to the read-only offline prefix and AEDE.
    libs = deps / 'lib/aarch64-linux-gnu'
    plugins = gz / 'lib/gazebo-11/plugins'
    def paths(*ps):
        return os.pathsep.join(str(p) for p in ps if p)
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    env.update(
        SCOUT_GAZEBO_SESSION=private, SCOUT_SCENE=scene,
        GAZEBO_IP='127.0.0.1', GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',
        GAZEBO_MODEL_DATABASE_URI=(root / 'offline_models').as_uri() + '/',
        GAZEBO_MODEL_PATH=paths(mesh, gz / 'share/gazebo-11/models'),
        GAZEBO_PLUGIN_PATH=paths(ros / 'gazebo_ros/lib', plugins),
        GAZEBO_RESOURCE_PATH=paths(gz / 'share/gazebo-11', deps / 'share', deps / 'share/sdformat9'),
        SDF_PATH=paths(deps / 'share/sdformat9', deps / 'share'),
        OGRE_RESOURCE_PATH=str(libs / 'OGRE-1.9.0'),
        LD_LIBRARY_PATH=paths(ros / 'gazebo_ros/lib', ros / 'gazebo_msgs/lib',
                             plugins, gz / 'lib', libs, deps / 'lib', cuda / 'lib64',
                             env.get('LD_LIBRARY_PATH')),
        AMENT_PREFIX_PATH=paths(ros / 'gazebo_msgs', ros / 'gazebo_ros', env.get('AMENT_PREFIX_PATH')),
        PYTHONPATH=paths(ros / 'gazebo_msgs/local/lib/python3.10/dist-packages', env.get('PYTHONPATH')),
        PYTHONDONTWRITEBYTECODE='1', GAZEBO_LOG_PATH=str(run / 'logs'),
        HOME=str(run), XDG_RUNTIME_DIR=str(run), ROS_HOME=str(run / 'ros'))
    for key in ('DISPLAY', 'WAYLAND_DISPLAY'):
        env.pop(key, None)
    server = ExecuteProcess(cmd=[str(gz / 'bin/gzserver'), '--verbose', '-u',
                                 '-s', 'libgazebo_ros_init.so', str(run / 'scout.world')],
                            cwd=str(run), env=env, output='screen',
                            on_exit=Shutdown(reason='AEDE simulation exited'))
    tracker = Node(package='scout_sim', executable='execute_path.py', env=env,
                   parameters=[{'speed': float(cfg('sim_speed')),
                                'turn_rate': float(cfg('sim_turn_rate')),
                                'step_period': float(cfg('sim_step_period')),
                                'feedback_timeout': float(cfg('sim_feedback_timeout')),
                                'max_path_age': float(cfg('sim_max_path_age')),
                                'sync_nav': cfg('sim_sync_nav').lower() in ('true', '1'),
                                'nav_timeout': float(cfg('sim_nav_timeout'))}],
                   output='screen', on_exit=Shutdown(reason='AEDE controller exited'))
    return [server, tracker]


def generate_launch_description():
    defaults = dict(scene='indoor', sim_speed='0.6', sim_turn_rate='1.2',
                    sim_step_period='0.1', sim_feedback_timeout='3.0', sim_max_path_age='3.0',
                    sim_sync_nav='false', sim_nav_timeout='30.0',
                    sim_record_dir=os.environ.get('SCOUT_SIM_EVIDENCE', ''),
                    sim_archive=default_path('SCOUT_ARCHIVE', 'SCOUT_ASSETS', 'SCOUT_DATA_ROOT',
                                             fallback='/mnt/data/lzz/Scout_project/home/lzz'),
                    sim_workspace=default_path('SCOUT_WORK', fallback='/mnt/data/lzz/Orin/workspace'))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=prepare)])
