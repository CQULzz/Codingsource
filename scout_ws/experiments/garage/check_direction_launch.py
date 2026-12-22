#!/usr/bin/env python3
"""Prepare one direction's actual launch actions without executing any process."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import runpy
import tempfile
import xml.etree.ElementTree as ET
import yaml

from grid_map_msgs.msg import GridMap
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
import numpy as np
from rclpy.serialization import deserialize_message
from scout_navigation import lattice
from scout_navigation.engine import Engine, quantize
from scout_navigation.motion import template
from scout_navigation.prior import zone

from lane import encode, decode, MASKS, VALUES, RECORD

HERE = Path(__file__).resolve().parent


def check_strip(source):
    """Use real archived ROS bytes, without generating any HT inputs."""
    ht = {r['stamp_ns']: r for s in (source/'navigation.jsonl').read_bytes().splitlines()
          if (r := json.loads(s))['topic'] == 'ht'}
    checked = []
    for path in sorted(source.glob('ht_*.cdr.gz')):
        raw = gzip.decompress(path.read_bytes())
        grid = deserialize_message(raw, GridMap)
        a = {k: np.asarray(v.data).reshape(241, 241).T for k,v in zip(grid.layers, grid.data, strict=True)}
        t = grid.header.stamp.sec*10**9 + grid.header.stamp.nanosec
        centre = tuple(round(x/.04) for x in ht[t]['center'][:2])
        packed = encode(t, hashlib.sha256(raw).hexdigest(), a, centre)
        event = dict(ht[t], lane_sha256=hashlib.sha256(packed).hexdigest())
        row = decode(packed, event)
        assert row['in_view']
        for name in VALUES:
            assert np.array_equal(row[name], a[name][centre[0]+120, ::-1], equal_nan=True)
        for bit, name in enumerate(MASKS):
            expected = a[name][centre[0]+111:centre[0]+130, :][::-1, ::-1]
            assert np.array_equal((row['flags'] >> bit) & 1, expected)
        checked.append(dict(stamp_ns=t, ht_sha256=event['ht_sha256'], strip_sha256=event['lane_sha256']))
    assert checked
    return checked


def check(direction, evidence, tmp, prefix='progress'):
    down = direction == 'down'
    sign, yaw = (1, math.pi/2) if down else (-1, -math.pi/2)
    launch = runpy.run_path(str(HERE / 'garage.launch.py'))
    context = LaunchContext()
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    cfg = context.launch_configurations
    assert cfg['prefix_profile'] == 'progress' and cfg['direction_audit'] == 'false'
    dest = tmp / 'dry'
    cfg.update(mode='navigation', spawn='slope', spawn_yaw=str(yaw),
               spawn_xyz='40,39,3.17' if down else '40,49,2.3835852653',
               goal=f'0,{sign*10},{yaw}', max_frames='320', direction_audit='true',
               sim_record_dir=str(dest), prefix_profile=prefix)
    jobs = launch['prepare'](context)
    assert len(jobs) == 5 and jobs[1].node_package == 'scout_navigation'
    # Humble prepares the real node parameter YAML without starting DDS.
    # Inspect the consumer boundary, not just the parent launch arguments.
    planner = jobs[1]
    planner._perform_substitutions(context)
    param_files = [perform_substitutions(context, item) for item in planner.cmd
                   if any('launch_params_' in str(getattr(x,'text','')) for x in item)]
    assert len(param_files) == 1
    parameters = next(iter(yaml.safe_load(Path(param_files[0]).read_text()).values()))['ros__parameters']
    assert parameters == dict(use_sim_time=True, mode='navigation', frame_id='map', sim_prior=True,
                              policy='pair', goal_topic='/goal_pose', prefix_profile=prefix,
                              default_goal=cfg['goal'])
    for action in (jobs[0], jobs[-2], jobs[-1]):
        action.process_description.prepare(context, action)
    observe, server, tracker = [a.process_description for a in (jobs[0], jobs[-2], jobs[-1])]
    env = tracker.final_env
    assert env == server.final_env and env['ROS_DOMAIN_ID'] == '79' and env['ROS_LOCALHOST_ONLY'] == '1'
    assert env['GARAGE_HOLD'] == '0' and env['GARAGE_SAMPLE_FRAMES'] == '0'
    assert env['GARAGE_MAX_FRAMES'] == '320' and 'GARAGE_VISUALS' not in env
    assert 'direction_audit:=true' in observe.final_cmd
    assert 'sync_nav:=true' in tracker.final_cmd and 'GARAGE_X' not in observe.final_env
    assert 'SCOUT_GAZEBO_SESSION' not in context.environment
    assert env['GAZEBO_MASTER_URI'].startswith('http://127.0.0.1:')
    world = ET.parse(server.final_cmd[-1])
    actual = [float(x) for x in world.findtext(".//model[@name='scout_lab']/pose").split()]
    shift, = [v for v in world.findall('.//include') if v.findtext('uri') == 'model://garage']
    shift = [float(x) for x in shift.findtext('pose').split()]
    assert shift == [-40., -39. if down else -49., 0., 0., 0., 0.]
    assert actual == [0., 0., float(cfg['spawn_xyz'].split(',')[2]), 0., 0., yaw]
    engine = Engine(cfg['goal'], sim_prior=True, mode='navigation', policy=cfg['policy'],
                    prefix_profile=cfg['prefix_profile'])
    assert engine.search_profile == 'baseline' and engine.prefix_profile == prefix
    assert getattr(engine,'update_profile','full') == 'full'
    if prefix == 'probe':
        from scout_navigation.probe import probe
        assert callable(probe)
    goal = quantize(engine.goal)
    assert goal == (0, sign*250, 4 if down else 12)
    prior = zone((0., 0.), (-75, -75), (151, 151))
    assert len(prior) == 17393
    body, reads, _ = template(goal[2], 'F')
    assert len(body) == 494 and set(reads) == {(0, sign*d, 2 if down else 6, 50) for d in (12, 13)}
    # A physical segment from j to j+1 uses opposite fronts, translated by
    # one cell when traversed in reverse. Compare independently centred priors.
    down_body = set(template(4, 'F')[0])
    assert down_body == {(x, y+1) for x,y in template(12, 'F')[0]}
    assert all((dx,j+dy) not in prior and (dx,j+dy-250) not in prior
               for dx,dy in down_body for j in range(93, 157))
    info = json.loads((dest/'run.json').read_text())
    for name, digest in info['code_sha256'].items():
        assert hashlib.sha256((HERE.parents[1]/name).read_bytes()).hexdigest() == digest
    native = json.loads((evidence/'directions.json').read_text())['long_reverse_pair']
    fixture = native['downhill' if down else 'uphill_reversed']
    assert native['ok'] and fixture['goal'] == list(engine.goal)
    assert fixture['spawn_xyz'] == list(map(float, cfg['spawn_xyz'].split(',')))
    assert (fixture['deck']['end_z_m']-fixture['deck']['start_z_m'])*sign < 0.
    return dict(ok=True, direction=direction, domain=79, spawn_local_sdf=actual,
                garage_translation=shift, goal_lattice=goal, channel='s'+str(lattice.BIN[goal[2]]),
                gate_offsets=reads, swept_cells=len(body), fixed_start_prior_cells=len(prior),
                shared_segments_excluding_both_start_disks=64, max_frames=int(cfg['max_frames']),
                single_step_all_yaw_overlap_y_m=native['all_yaw_middle']['world_y_closed_m'],
                planner_parameters=parameters, arguments=info['arguments'],
                assets_sha256=info['assets_sha256'], source_sha256=info['code_sha256'],
                strip_bytes_per_frame=RECORD.itemsize, real_cdr_checks={
                    name:check_strip(evidence/name) for name in
                    ('nav36_02','nav36_03','main_entry_20261219_011246')},
                scope='CPU configuration, planner conventions and archive checks only. No launch process '
                      'execution, ROS node, simulated trajectory, inferred scores or motion outcome.')


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Checks require Python assertions')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('direction', choices=('down','up'))
    parser.add_argument('--prefix-profile', choices=('progress','detour','probe'),default='progress')
    cli = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        tempfile.tempdir = tmp
        print(json.dumps(check(cli.direction, HERE.parents[1]/'evidence/garage', Path(tmp), cli.prefix_profile),
                         indent=2, allow_nan=False))
