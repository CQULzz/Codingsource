#!/usr/bin/env python3
"""Inspect the prepared Garage turn launch without starting processes or DDS."""
import json
import math
from pathlib import Path
import runpy
import shlex
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
import yaml

from check_protocol import EVIDENCE, HERE, WS, digest, require
from prepare_ingress import read, verify
from scout_navigation import lattice
from scout_navigation.engine import Engine, quantize
from scout_navigation.prior import zone


def inspect(tmp):
    base = EVIDENCE/'ingress_protocol_01'
    info = verify(base, imports=True, sealed=True)
    require(read(base/'released.json')['GPU_use_released'], 'unclosed two-arm study')
    source = info['proposed']['down']
    name = 'turn32x24_01'
    # The experiment only changes the goal. The geometry report is not used
    # to construct any runtime argument, package, environment variable or node.
    target = '3.2,2.4,0'
    args = dict(source['arguments'],goal=target)
    command = shlex.split(source['command'])
    command[command.index('goal:='+source['arguments']['goal'])] = 'goal:='+target
    command[command.index('GARAGE_RUN_NAME='+source['run'])] = 'GARAGE_RUN_NAME='+name
    module = runpy.run_path(str(HERE/'garage.launch.py'))
    ctx = LaunchContext()
    for action in module['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    cfg = ctx.launch_configurations
    dest = tmp/'dry'
    require(cfg['prefix_profile']=='progress' and cfg['direction_audit']=='false','default changed')
    cfg.update(mode='navigation', spawn='slope', sim_record_dir=str(dest))
    for arg in command[command.index('slope')+1:]:
        key,value = arg.split(':=',1)
        require(key in ('spawn_xyz','spawn_yaw','goal','direction_audit','max_frames','prefix_profile'),
                'unregistered launch input')
        cfg[key] = value
    jobs = module['prepare'](ctx)
    require(len(jobs)==5 and jobs[1].node_package=='scout_navigation', 'unregistered participant')
    planner = jobs[1]
    planner._perform_substitutions(ctx)
    params, = [perform_substitutions(ctx, item) for item in planner.cmd
               if any('launch_params_' in str(getattr(x,'text','')) for x in item)]
    parameters = next(iter(yaml.safe_load(Path(params).read_text()).values()))['ros__parameters']
    require(parameters == dict(source['planner_parameters'],default_goal=target),
            'planner received unexpected data')
    for job in (jobs[0],jobs[-2],jobs[-1]):
        job.process_description.prepare(ctx,job)
    observe,server,tracker = [j.process_description for j in (jobs[0],jobs[-2],jobs[-1])]
    env = server.final_env
    require(env==tracker.final_env and env['ROS_DOMAIN_ID']=='79' and env['ROS_LOCALHOST_ONLY']=='1'
            and env['GAZEBO_MASTER_URI'].startswith('http://127.0.0.1:')
            and env['GARAGE_HOLD']=='0' and env['GARAGE_STOP_AT_GOAL']=='1'
            and env['GARAGE_PROBE']=='0' and env['GARAGE_SAMPLE_FRAMES']=='0'
            and env['GARAGE_MAX_FRAMES']=='320' and 'sync_nav:=true' in tracker.final_cmd
            and 'direction_audit:=true' in observe.final_cmd, 'unexpected runtime configuration')
    require(not any(k in ctx.environment or k in observe.final_env
                    for k in ('GARAGE_X','GARAGE_Y','SCOUT_GAZEBO_SESSION')), 'fixture leaked')
    world = ET.parse(server.final_cmd[-1])
    pose = list(map(float,world.findtext(".//model[@name='scout_lab']/pose").split()))
    shift, = (list(map(float,v.findtext('pose').split())) for v in world.findall('.//include')
              if v.findtext('uri')=='model://garage')
    require(pose==[0.,0.,3.17,0.,0.,math.pi/2] and shift==[-40.,-39.,0.,0.,0.,0.],
            'wrong simulator spawn')
    runtime = read(dest/'run.json')
    require(runtime['arguments']==args and runtime['assets_sha256']==info['assets_sha256']
            and runtime['code_sha256']==info['runtime_sha256'], 'runtime drift')
    engine = Engine(target,sim_prior=True,mode='navigation',policy='pair',prefix_profile='probe')
    goal = quantize(engine.goal)
    prior = zone((0.,0.),(-75,-75),(151,151))
    require(goal==(80,60,0) and not any(80*dy==60*dx for dx,dy in lattice.V)
            and len(prior)==17393 and engine.search_profile=='baseline'
            and getattr(engine,'update_profile','full')=='full', 'unexpected lattice or profile')
    offline = EVIDENCE/'turn_protocol_01/geometry.json'
    geom = read(offline)
    require(geom['primary']['ok'] and not geom['negative_control']['ok']
            and geom['primary']['only_goal_map_xyyaw']==list(engine.goal)
            and geom['primary']['start_hint']==[40.,39.,3.17]
            and geom['checker_sha256']==digest(HERE/'qualify_turn.py')
            and geom['mesh_sha256']==info['assets_sha256']['garage_dae'], 'wrong endpoint qualification')
    return dict(ok=True,run=name,working_directory=str(WS),command=shlex.join(command),
                planner_parameters=parameters,arguments=args,goal_lattice=goal,
                delta_parallel_to_lattice_heading=False, fixed_start_prior_cells=len(prior),
                mode='navigation',domain_id=79,localhost_only=True,private_master_loopback=True,
                simulator_local_pose=pose,garage_translation=shift,
                runtime_sha256=info['runtime_sha256'],assets_sha256=runtime['assets_sha256'],
                geometry_sha256=digest(offline),checker_sha256=digest(Path(__file__)),
                source_preflight_sha256=digest(base/'preflight.json'),
                scope='Configuration only. One changed local target on the previous private overlay. '
                      'The observer keeps its old centreline subset only for provenance. '
                      'A non-collinear target does not establish actual turns or roll.')


if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp:
        tempfile.tempdir = tmp
        print(json.dumps(inspect(Path(tmp)),allow_nan=False,indent=2))
