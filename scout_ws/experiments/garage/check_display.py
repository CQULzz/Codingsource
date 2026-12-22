#!/usr/bin/env python3
"""Dry-run launch preparation and check serialized RViz messages against a closed run.

Requires one free localhost port for Gazebo's launch-time port selection. No
launch action executes a process, and no ROS node, simulation or GPU is used.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import runpy
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from nav_msgs.msg import Odometry
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message

from display import VehicleDisplay


class Capture:
    """In-memory CDR loopback at the visualization boundary only."""
    def __init__(self):
        self.messages = {}

    def create_publisher(self, kind, topic, qos):
        assert topic in ('/scout/garage/vehicle', '/scout/garage/trajectory')
        assert qos.depth == 1 and qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
        def publish(message):
            self.messages[topic] = deserialize_message(serialize_message(message), kind)
        return type('Publisher', (), {'publish': staticmethod(publish)})()


def check(directory, tmp):
    adapter = runpy.run_path(str(Path(__file__).with_name('garage.launch.py')))
    context = LaunchContext()
    for action in adapter['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    record = tmp / 'dry'
    context.launch_configurations.update(
        mode='navigation', goal='0.0,3.6,1.5707963267948966', max_frames='160',
        hold='true', show_vehicle='true', sim_record_dir=str(record))
    jobs = adapter['prepare'](context)
    assert len(jobs) == 5
    try:
        adapter['prepare'](context)
    except RuntimeError as e:
        assert 'Another local Garage' in str(e)
    else:
        raise AssertionError('second concurrent session accepted')
    for action in jobs[-2:]:
        action.process_description.prepare(context, action)
    server, tracker = (a.process_description.final_env for a in jobs[-2:])
    assert server == tracker
    assert tracker['ROS_DOMAIN_ID'] == '79' and tracker['ROS_LOCALHOST_ONLY'] == '1'
    assert tracker['GARAGE_HOLD'] == '1' and tracker['GARAGE_MAX_FRAMES'] == '160'
    assert re.fullmatch('http://127[.]0[.]0[.]1:[0-9]+', tracker['GAZEBO_MASTER_URI'])
    assert re.fullmatch('/scout_sim/run_[0-9a-f]{16}', tracker['SCOUT_GAZEBO_SESSION'])
    assert 'DISPLAY' not in server and 'SCOUT_GAZEBO_SESSION' not in context.environment
    assert 'GARAGE_VISUALS' not in context.environment
    assert Path(jobs[-2].process_description.final_cmd[0]).is_file()
    meta = json.loads((record / 'run.json').read_text())
    for filename, sha in meta['code_sha256'].items():
        source = Path(__file__).resolve().parents[2] / filename
        assert hashlib.sha256(source.read_bytes()).hexdigest() == sha
    for key in ('hold', 'show_vehicle'):
        assert meta['arguments'][key] == 'true'
    world = ET.parse(Path(tracker['HOME']) / 'scout.world')
    assert world.find(".//plugin[@name='gazebo_ros_state']/ros/namespace").text == tracker['SCOUT_GAZEBO_SESSION']
    laser = world.find(".//plugin[@name='scout_rolling_laser']")
    assert laser.findtext('scene') == 'garage' and Path(laser.get('filename')).is_file()
    visuals = world.findall(".//model[@name='scout_lab']/link/visual")
    assert len(visuals) == 13
    capture = Capture()
    display = VehicleDisplay(capture, tracker['GARAGE_VISUALS'])
    raw = (directory / 'navigation.jsonl').read_bytes()
    observed = [r for line in raw.splitlines() if (r := json.loads(line))['topic'] == 'odom']
    reference, xyz_error, angle_error = [], 0., 0.
    for k, frame in enumerate(observed):
        od = Odometry(child_frame_id='base_footprint')
        od.header.stamp.sec, od.header.stamp.nanosec = divmod(frame['stamp_ns'], 10**9)
        od.header.frame_id = frame['frame']
        assert frame['stamp_ns'] == (k+1)*100000000
        p, q = od.pose.pose.position, od.pose.pose.orientation
        p.x, p.y, p.z = frame['xyz']
        q.x, q.y, q.z, q.w = frame['xyzw']
        rotation = Rotation.from_quat(frame['xyzw'])
        reference.append(od)
        display.publish(od, rotation.as_matrix())
        path = capture.messages['/scout/garage/trajectory']
        assembly = capture.messages['/scout/garage/vehicle']
        assert path.header == od.header and len(path.poses) == k+1
        assert len(assembly.markers) == 13
        for i, (part, marker) in enumerate(zip(visuals, assembly.markers, strict=True)):
            assert marker.header == od.header and marker.id == i and marker.color.a == 1.
            assert marker.mesh_resource == part.findtext('geometry/mesh/uri')
            assert marker.mesh_resource.startswith('file://') and Path(marker.mesh_resource[7:]).is_file()
            assert (marker.scale.x, marker.scale.y, marker.scale.z) == (1., 1., 1.)
            local = np.fromstring(part.findtext('pose'), sep=' ')
            expected_xyz = frame['xyz'] + rotation.apply(local[:3])
            expected_rotation = rotation * Rotation.from_euler('xyz', local[3:])
            pos, quat = marker.pose.position, marker.pose.orientation
            actual = Rotation.from_quat([quat.x, quat.y, quat.z, quat.w])
            xyz_error = max(xyz_error, math.dist(expected_xyz, (pos.x, pos.y, pos.z)))
            angle_error = max(angle_error, (expected_rotation.inv()*actual).magnitude())
    assert len(reference) >= 2 and xyz_error < 1.e-10 and angle_error < 1.e-10
    for stamped, od in zip(path.poses, reference, strict=True):
        assert stamped.header == od.header and stamped.pose == od.pose.pose
    dz = path.poses[-1].pose.position.z - path.poses[0].pose.position.z
    assert abs(dz) > .01
    return dict(ok=True, scope='CPU launch preparation and serialized ROS messages only. No DDS, GPU or RViz.',
                navigation_sha256=hashlib.sha256(raw).hexdigest(), frames=len(reference),
                mesh_poses=len(reference)*len(visuals), trajectory_delta_z_m=dz,
                max_rigid_translation_error_m=xyz_error, max_rigid_rotation_error_rad=angle_error,
                second_session_rejected=True, domain=79, private_loopback=True,
                implementation_sha256=meta['code_sha256'], assets_sha256=meta['assets_sha256'])


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Checks require Python assertions')
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('directory', type=Path)
    with tempfile.TemporaryDirectory() as tmp:
        print(json.dumps(check(cli.parse_args().directory, Path(tmp)), indent=2, allow_nan=False))
