"""RViz view of the verified odometry and the original rigid Scout assembly.

No scene geometry, planner or control channels. The map-frame meshes remain
usable by a late subscriber even after the final dynamic TF has been sent.
"""
import json
import math
from pathlib import Path

from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


def rpy_quat(roll, pitch, yaw):
    cr, cp, cy = (math.cos(t/2) for t in (roll, pitch, yaw))
    sr, sp, sy = (math.sin(t/2) for t in (roll, pitch, yaw))
    return Quaternion(x=sr*cp*cy-cr*sp*sy, y=cr*sp*cy+sr*cp*sy,
                      z=cr*cp*sy-sr*sp*cy, w=cr*cp*cy+sr*sp*sy)


def multiply(a, b):
    return Quaternion(x=a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
                      y=a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
                      z=a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
                      w=a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z)


class VehicleDisplay:
    def __init__(self, node, manifest):
        self.trace = RosPath()
        self.vehicle = MarkerArray()
        self.offsets = []
        for i, part in enumerate(json.loads(Path(manifest).read_text())):
            marker = Marker(ns='scout_garage', id=i, type=Marker.MESH_RESOURCE, action=Marker.ADD,
                            mesh_resource=part['uri'], mesh_use_embedded_materials=False)
            marker.scale.x, marker.scale.y, marker.scale.z = part['scale']
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = part['rgba']
            self.vehicle.markers.append(marker)
            self.offsets.append((part['pose'][:3], rpy_quat(*part['pose'][3:])))
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = node.create_publisher(RosPath, '/scout/garage/trajectory', qos)
        self.vehicle_pub = node.create_publisher(MarkerArray, '/scout/garage/vehicle', qos)

    def publish(self, odom, rotation):
        if odom.header.frame_id != 'map' or odom.child_frame_id != 'base_footprint':
            raise ValueError('Expected map to base_footprint odometry')
        pose = odom.pose.pose
        self.trace.header = odom.header
        self.trace.poses.append(PoseStamped(header=odom.header, pose=pose))
        for marker, (xyz, q) in zip(self.vehicle.markers, self.offsets, strict=True):
            marker.header = odom.header
            dx, dy, dz = rotation @ xyz
            marker.pose.position.x = float(pose.position.x + dx)
            marker.pose.position.y = float(pose.position.y + dy)
            marker.pose.position.z = float(pose.position.z + dz)
            marker.pose.orientation = multiply(pose.orientation, q)
        self.path_pub.publish(self.trace)
        self.vehicle_pub.publish(self.vehicle)
