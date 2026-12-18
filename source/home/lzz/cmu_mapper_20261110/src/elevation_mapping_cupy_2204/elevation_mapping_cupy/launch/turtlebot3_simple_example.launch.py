#!/usr/bin/env python3

import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _child(parent, tag, text=None, **attributes):
    element = ET.SubElement(parent, tag, {key: str(value) for key, value in attributes.items()})
    if text is not None:
        element.text = str(text)
    return element


def _make_depth_enabled_sdf(model, tb3_gazebo_share):
    source_path = os.path.join(tb3_gazebo_share, "models", f"turtlebot3_{model}", "model.sdf")
    if model != "waffle":
        return source_path

    target_dir = os.path.join(tempfile.gettempdir(), "elevation_mapping_cupy")
    os.makedirs(target_dir, exist_ok=True)
    target_path = os.path.join(target_dir, f"turtlebot3_{model}_depth.sdf")

    tree = ET.parse(source_path)
    root = tree.getroot()
    camera_frame_link = root.find(".//link[@name='camera_rgb_frame']")
    if camera_frame_link is None:
        return source_path

    for sensor in camera_frame_link.findall("sensor"):
        if sensor.get("name") == "depth_camera":
            tree.write(target_path, encoding="unicode", xml_declaration=False)
            return target_path

    sensor = _child(camera_frame_link, "sensor", name="depth_camera", type="depth")
    _child(sensor, "pose", "0 0.010 0 0 0 0")
    _child(sensor, "always_on", "true")
    _child(sensor, "visualize", "false")
    _child(sensor, "update_rate", "15")

    camera = _child(sensor, "camera")
    _child(camera, "horizontal_fov", "1.02974")
    image = _child(camera, "image")
    _child(image, "width", "320")
    _child(image, "height", "240")
    _child(image, "format", "B8G8R8")
    _child(camera, "depth_camera")
    clip = _child(camera, "clip")
    _child(clip, "near", "0.20")
    _child(clip, "far", "5.0")

    plugin = _child(sensor, "plugin", name="depth_camera_driver", filename="libgazebo_ros_camera.so")
    ros = _child(plugin, "ros")
    _child(ros, "remapping", "depth_camera/depth/image_raw:=/camera/depth/image_raw")
    _child(ros, "remapping", "depth_camera/depth/camera_info:=/camera/depth/camera_info")
    _child(ros, "remapping", "depth_camera/points:=/camera/depth/points")
    _child(plugin, "camera_name", "depth_camera")
    _child(plugin, "frame_name", "camera_depth_optical_frame")
    _child(plugin, "min_depth", "0.20")
    _child(plugin, "max_depth", "5.0")

    tree.write(target_path, encoding="unicode", xml_declaration=False)
    return target_path


def launch_setup(context, *args, **kwargs):
    model = LaunchConfiguration("model").perform(context)
    tb3_gazebo_share = get_package_share_directory("turtlebot3_gazebo")
    elevation_mapping_share = get_package_share_directory("elevation_mapping_cupy")

    urdf_path = os.path.join(tb3_gazebo_share, "urdf", f"turtlebot3_{model}.urdf")
    sdf_path = _make_depth_enabled_sdf(model, tb3_gazebo_share)

    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "robot_description": robot_description,
            }
        ],
    )

    spawn_turtlebot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        output="screen",
        arguments=[
            "-entity",
            f"turtlebot3_{model}",
            "-file",
            sdf_path,
            "-x",
            LaunchConfiguration("x_pose"),
            "-y",
            LaunchConfiguration("y_pose"),
            "-z",
            LaunchConfiguration("z_pose"),
        ],
    )

    elevation_mapping = Node(
        package="elevation_mapping_cupy",
        executable="elevation_mapping_node",
        name="elevation_mapping",
        output="screen",
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "core_param_file": LaunchConfiguration("core_param_file"),
                "setup_file": LaunchConfiguration("setup_file"),
            }
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return [
        robot_state_publisher,
        spawn_turtlebot,
        elevation_mapping,
        rviz,
    ]


def generate_launch_description():
    gazebo_ros_share = get_package_share_directory("gazebo_ros")
    tb3_gazebo_share = get_package_share_directory("turtlebot3_gazebo")
    elevation_mapping_share = get_package_share_directory("elevation_mapping_cupy")
    tb3_model_path = os.path.join(tb3_gazebo_share, "models")
    gazebo_model_paths = [tb3_model_path, "/usr/share/gazebo-11/models"]
    gazebo_model_path = os.pathsep.join(path for path in gazebo_model_paths if os.path.isdir(path))
    if os.environ.get("GAZEBO_MODEL_PATH"):
        gazebo_model_path += os.pathsep + os.environ["GAZEBO_MODEL_PATH"]

    world = os.path.join(tb3_gazebo_share, "worlds", "turtlebot3_world.world")
    rviz_config = os.path.join(elevation_mapping_share, "rviz", "turtlebot3_elevation_mapping.rviz")
    core_param = os.path.join(elevation_mapping_share, "config", "core", "core_param.yaml")
    setup_file = os.path.join(
        elevation_mapping_share,
        "config",
        "setups",
        "turtle_bot",
        "turtle_bot_simple.yaml",
    )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_share, "launch", "gzserver.launch.py")),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "verbose": LaunchConfiguration("verbose"),
        }.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_share, "launch", "gzclient.launch.py")),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("model", default_value="waffle", description="TurtleBot3 model: burger, waffle, or waffle_pi"),
            DeclareLaunchArgument("world", default_value=world, description="Gazebo world file"),
            DeclareLaunchArgument("x_pose", default_value="0.0"),
            DeclareLaunchArgument("y_pose", default_value="2.0"),
            DeclareLaunchArgument("z_pose", default_value="0.01"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("gui", default_value="false", description="Start Gazebo client"),
            DeclareLaunchArgument("rviz", default_value="false", description="Start RViz2"),
            DeclareLaunchArgument("verbose", default_value="false", description="Run gzserver with verbose output"),
            DeclareLaunchArgument("rviz_config", default_value=rviz_config),
            DeclareLaunchArgument("core_param_file", default_value=core_param),
            DeclareLaunchArgument("setup_file", default_value=setup_file),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            gzserver,
            gzclient,
            TimerAction(period=5.0, actions=[OpaqueFunction(function=launch_setup)]),
        ]
    )
