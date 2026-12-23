"""Garage-only adaptation of scout_sim/launch/sim.launch.py, local domain 79."""
import math
import sys
import atexit
import fcntl
import hashlib
import json
import os
import runpy
from pathlib import Path
import secrets
import shutil
import socket
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(__file__).resolve().parent
SPAWNS = {'slope': (40., 39., 3.17), 'flat': (40., 34., 3.43), 'upper': (40., 39., 6.67)}


def default_path(*names, fallback):
    return next((os.environ[name] for name in names if os.environ.get(name)), fallback)


def require_files(source, *paths):
    missing = [str(path) for path in paths if not path.is_file()]
    if missing:
        raise FileNotFoundError(f"Missing Garage files for {source}: " + ", ".join(missing))


def visual_manifest(tree, urdf):
    """Export only the robot's rigid local visuals, never the world or spawn."""
    model = ET.parse(urdf)
    palette = {m.get('name'): list(map(float, m.find('color').get('rgba').split()))
               for m in model.findall('./material')}
    colors = {Path(v.find('geometry/mesh').get('filename')).name:
              palette[v.find('material').get('name')] for v in model.findall('./link/visual')}
    parts = []
    for v in tree.findall(".//model[@name='scout_lab']/link[@name='base_footprint']/visual"):
        uri = v.findtext('geometry/mesh/uri')
        parts.append(dict(uri=uri, pose=list(map(float, v.findtext('pose').split())),
                          scale=list(map(float, v.findtext('geometry/mesh/scale').split())),
                          rgba=colors[Path(uri).name]))
    if len(parts) != 13:
        raise ValueError('Unexpected Scout visual assembly')
    return parts


def prepare(context):
    env = dict(context.environment)
    if env.get('ROS_DOMAIN_ID') != '79' or env.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('scout_sim requires ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79')
    if env.get('ROS_DISCOVERY_SERVER') or env.get('CYCLONEDDS_URI'):
        raise RuntimeError('Do not use a remote discovery server in local simulation')
    # Own the lock in the launch process, including when another package
    # includes this file directly. Keep it through shutdown of all children.
    require_files('experiments/garage/build.sh', HERE / '.build/libgarage_aede.so')
    lock = (HERE / '.build/session.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError('Another local Garage session is active') from exc
    try:
        jobs = make_jobs(context, env)
    except BaseException:
        lock.close()
        raise
    atexit.register(lock.close)
    return jobs


def make_jobs(context, env):
    cfg = lambda k: LaunchConfiguration(k).perform(context)
    def flag(name):
        value = cfg(name).lower()
        if value not in ('true', 'false', '1', '0'):
            raise ValueError(f'Invalid boolean for {name}')
        return value in ('true', '1')

    scene, scenario = 'garage', 'qcap_in_q2'
    mode = cfg('mode')
    if mode not in ('sample', 'probe', 'navigation', 'exploration', 'manual'):
        raise ValueError(mode)
    prefix = cfg('prefix_profile')
    if prefix not in ('progress', 'detour', 'probe') or (prefix != 'progress' and mode != 'navigation'):
        raise ValueError('Optional observation prefixes require mode:=navigation')
    sync = mode in ('navigation', 'exploration')
    audit_lane = flag('direction_audit')
    if audit_lane and (mode != 'navigation' or not cfg('sim_record_dir')):
        raise ValueError('direction_audit requires navigation and a new sim_record_dir')
    x, y, z = SPAWNS[cfg('spawn')] if not cfg('spawn_xyz') else tuple(map(float, cfg('spawn_xyz').split(',')))
    yaw = float(cfg('spawn_yaw'))
    if not all(map(math.isfinite, (x, y, z, yaw))):
        raise ValueError('invalid Garage spawn')
    env.update(GARAGE_HOLD=str(int(flag('hold'))), GARAGE_X=str(x), GARAGE_Y=str(y),
               GARAGE_PROBE=str(int(mode in ('sample', 'probe'))),
               GARAGE_SAMPLE_FRAMES='3' if mode == 'sample' else cfg('record_frames'), GARAGE_STOP_AT_GOAL=str(int(mode == 'navigation')),
               GARAGE_MAX_FRAMES='3' if mode == 'sample' else cfg('max_frames'))
    archive = Path(cfg('sim_archive')).expanduser().resolve()
    root = Path(cfg('sim_workspace')).expanduser().resolve() / 'sim_arm64'
    cuda = Path(env.get('CUDA_ROOT') or '/usr/local/cuda').expanduser().absolute()
    assets = archive / 'Documents/Codex/2026-12-13/a-b-top1-top6-3/work'
    world = assets / 'night_1215/env' / scenario / 'scenario'
    mesh = archive / 'TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh'
    plugin = HERE / '.build/libgarage_aede.so'
    gz, deps = root / 'prefix', root / 'sysroot/usr'
    ros = root / 'ros_overlay/install'
    dae = mesh / 'garage/meshes/garage.dae'
    urdf = assets / 'scout_review/scout_urdf/scout_sensor_rack_local.urdf'
    require_files('sim_workspace / SCOUT_WORK', gz / 'bin/gzserver',
                  gz / 'share/gazebo-11/models/sun/model.sdf',
                  ros / 'gazebo_ros/lib/libgazebo_ros_init.so',
                  ros / 'gazebo_ros/lib/libgazebo_ros_state.so')
    if env.get('CUDA_ROOT') and not any(p.is_file() for p in (cuda / 'lib64').glob('libcudart.so*')):
        raise FileNotFoundError(f"Missing CUDA runtime under CUDA_ROOT: {cuda / 'lib64'}")
    require_files('sim_archive / SCOUT_ARCHIVE', world / 'scout.world', world / 'setup.json',
                  world / 'rays.bin', mesh / scene / 'model.config', mesh / scene / 'model.sdf', dae)
    if flag('show_vehicle'):
        require_files('show_vehicle', urdf)
    tree = ET.parse(world / 'scout.world')
    meta = json.loads((world / 'setup.json').read_text())
    if meta['original_scene'] != 'indoor' or meta['model']['start'] != [0., 0., 0.]:
        raise RuntimeError('Unexpected AEDE scenario')
    for name, key in [('scout.world', 'world'), ('rays.bin', 'table')]:
        if hashlib.sha256((world / name).read_bytes()).hexdigest() != meta[key]:
            raise RuntimeError('Scenario data changed: ' + name)
    dae_sha = hashlib.sha256(dae.read_bytes()).hexdigest()
    if dae_sha != '06c6686758fbf31cffdf952ae34b4757ba0230bdca1cfbbfa252a9f3b6ab2b4e':
        raise ValueError('unexpected Garage collision mesh')
    assets_sha = dict(garage_dae=dae_sha, scout_world=meta['world'], rays=meta['table'])
    room, = [el for el in tree.findall('.//include') if el.findtext('uri') == 'model://indoor']
    room.find('uri').text = 'model://garage'
    ET.SubElement(room, 'pose').text = f'{-x} {-y} 0 0 0 0'
    tree.find(".//model[@name='scout_lab']/pose").text = f'0 0 {z} 0 0 {yaw}'
    for uri in tree.findall('.//model/link/visual/geometry/mesh/uri'):
        uri.text = (assets / 'scout_review/scout_urdf/meshes' / Path(uri.text).name).resolve(strict=True).as_uri()
    evidence = cfg('sim_record_dir')
    if int(env['GARAGE_SAMPLE_FRAMES']) < 0 or (int(env['GARAGE_SAMPLE_FRAMES']) and not evidence):
        raise ValueError('sample requires a new sim_record_dir')
    private = '/scout_sim/run_' + secrets.token_hex(8)
    run = Path(tempfile.mkdtemp(prefix='scout_gz79_'))
    atexit.register(shutil.rmtree, run, ignore_errors=True)
    if evidence:
        record = Path(evidence).expanduser().absolute()
        record.mkdir(parents=True, exist_ok=False)
        env['SCOUT_SIM_TRACE_DIR'] = str(record)
    else:
        record = run
        env.pop('SCOUT_SIM_TRACE_DIR', None)
    env.pop('GARAGE_VISUALS', None)
    if flag('show_vehicle'):
        manifest = run / 'visuals.json'
        parts = visual_manifest(tree, urdf)
        manifest.write_text(json.dumps(parts, allow_nan=False))
        env['GARAGE_VISUALS'] = str(manifest)
        assets_sha['vehicle_urdf'] = hashlib.sha256(urdf.read_bytes()).hexdigest()
        for name in sorted({Path(p['uri']).name for p in parts}):
            assets_sha['mesh/' + name] = hashlib.sha256((urdf.parent / 'meshes' / name).read_bytes()).hexdigest()
    save = runpy.run_path(str(HERE / 'metadata.py'))['save']
    keys = ('spawn', 'spawn_xyz', 'spawn_yaw', 'max_pitch_deg', 'max_roll_deg',
            'max_support_error_m', 'sim_speed', 'sim_turn_rate', 'sim_step_period',
            'max_frames', 'record_frames', 'goal', 'policy', 'hold', 'show_vehicle', 'direction_audit',
            'prefix_profile')
    save(record, mode, {k: cfg(k) for k in keys}, assets_sha)
    tree.find(".//plugin[@name='gazebo_ros_state']/ros/namespace").text = private
    laser = tree.find(".//plugin[@name='scout_rolling_laser']")
    laser.set('filename', str(plugin))
    laser.find('beams').text = str(world / 'rays.bin')
    laser.remove(laser.find('snapshot'))
    laser.find('scene').text = scene
    for k in ('max_pitch_deg', 'max_roll_deg', 'max_support_error_m'):
        ET.SubElement(laser, k).text = str(float(cfg(k)))
    env['GARAGE_RAYS'] = str(world / 'rays.bin')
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
    params = dict(speed=float(cfg('sim_speed')), turn_rate=float(cfg('sim_turn_rate')),
                  step_period=float(cfg('sim_step_period')), feedback_timeout=5.0,
                  sync_nav=sync, nav_timeout=120.0)
    args = [sys.executable, '-B', '-u', str(HERE / 'tracker.py'), '--ros-args']
    for key, value in params.items():
        args += ['-p', key + ':=' + json.dumps(value)]
    tracker = ExecuteProcess(cmd=args, env=env, output='screen', cwd=str(run),
                             on_exit=Shutdown(reason='Garage controller exited'))
    if not sync:
        return [server, tracker]
    # No Garage asset, world offset, reference route or contact result is passed
    # to either consumer. They use only their standard sensor/mission interfaces.
    perception_args = dict(source='sim', variance_profile='cmu', hold='true', max_frames='0',
                           terrain_profile='local_plane', use_sim_time='true')
    if 'weights' in context.launch_configurations:
        perception_args['weights'] = cfg('weights')
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('scout_perception')) /
                                          'launch/perception.launch.py')),
        launch_arguments=perception_args.items())
    planner = Node(package='scout_navigation', executable='planner', output='screen',
                   parameters=[dict(use_sim_time=True, mode=mode, frame_id='map', sim_prior=True,
                                    policy=cfg('policy'), goal_topic='/goal_pose', prefix_profile=prefix,
                                    default_goal=ParameterValue(cfg('goal'), value_type=str))],
                   on_exit=Shutdown(reason='Garage planner exited'))
    # Bound the execution loop only. The sensor consumer remains available
    # through the last acknowledgement without changing the caller's settings.
    jobs = [planner, GroupAction(actions=[perception]), server, tracker]
    if evidence:
        jobs.insert(0, ExecuteProcess(
            cmd=[sys.executable, '-B', '-u', str(HERE / 'observe.py'), '--ros-args',
                 '-p', 'output_file:=' + str(record / 'navigation.jsonl'), '-p', 'show_overlay:=false',
                 '-p', 'direction_audit:=' + str(audit_lane).lower()],
            output='screen', on_exit=Shutdown(reason='Garage observation audit exited')))
    return jobs


def generate_launch_description():
    defaults = dict(mode='manual', spawn='slope', spawn_xyz='', spawn_yaw=str(math.pi/2),
                    max_pitch_deg='25', max_roll_deg='20', max_support_error_m='0.02',
                    sim_speed='0.6', sim_turn_rate='1.2', sim_step_period='0.1',
                    sim_record_dir='', max_frames='0', record_frames='0', goal='', policy='pair',
                    hold='false', show_vehicle='false', direction_audit='false', prefix_profile='progress',
                    sim_archive=default_path('SCOUT_ARCHIVE', 'SCOUT_ASSETS', 'SCOUT_DATA_ROOT',
                                             fallback='/mnt/data/lzz/Scout_project/home/lzz'),
                    sim_workspace=default_path('SCOUT_WORK', fallback='/mnt/data/lzz/Orin/workspace'))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=prepare)])
