"""Visual entry point for the separately built Garage experiment."""
import atexit
from copy import deepcopy
from datetime import datetime
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription, Substitution
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
import yaml

from .launch_system import check_inputs, rviz_environment, share


# Registered forward and reverse starts on the same physical strip of Garage.
# The planner receives only the local map-frame goal.
GRADES = {
    "down": {"spawn_xyz": "40,39,3.17", "spawn_yaw": "1.5707963267948966",
             "goal": "0,10,1.5707963267948966"},
    "turn": {"spawn_xyz": "40,39,3.17", "spawn_yaw": "1.5707963267948966",
             "goal": "3.2,2.4,0"},
    "up": {"spawn_xyz": "40,49,2.3835852653", "spawn_yaw": "-1.5707963267948966",
           "goal": "0,-10,-1.5707963267948966"},
}


class GradeDefault(Substitution):
    """Resolve the selected preset without evaluating user input as Python."""
    def __init__(self, values):
        self.values = values

    def perform(self, context):
        return self.values[LC("grade").perform(context)]

    def describe(self):
        return ", ".join(f"{key} → {value}" for key, value in self.values.items())


def source_directory():
    explicit = os.getenv("SCOUT_GARAGE_DIR")
    if explicit:
        return Path(explicit).expanduser().resolve()
    for parent in Path(get_package_prefix("scout_bringup")).resolve().parents:
        folder = parent / "experiments/garage"
        if (folder / "garage.launch.py").is_file():
            return folder
    raise FileNotFoundError("Set SCOUT_GARAGE_DIR to the separately built experiments/garage directory")


def garage_view(grade="none"):
    """Keep measured heights separate from the plan's current-height XY overlay."""
    data = yaml.safe_load(Path(share("scout_bringup", "rviz", "scout.rviz")).read_text())
    visual = data["Visualization Manager"]
    displays = visual["Displays"]
    # Garage has its own 3-D vehicle publisher and uses a fixed pose goal.
    # The measured XY body and cancellable markers are for the other scenes.
    for i, layer in enumerate(displays):
        topic = layer.get("Topic", {}).get("Value")
        if topic == "/scout/current_goal":
            layer["Class"] = "rviz_default_plugins/Pose"
            layer["Topic"]["Value"] = "/scout/goal"
            layer.update({"Shaft Length": .45, "Shaft Radius": .05, "Head Length": .19,
                          "Head Radius": .12, "Color": "255; 223; 76", "Shape": "Arrow"})
        elif topic == "/scout/measured_vehicle":
            displays[i] = {"Class": "rviz_default_plugins/Axes", "Name": "Scout",
                           "Length": .7, "Radius": .035, "Reference Frame": "base_footprint",
                           "Enabled": True, "Value": True}
    def walk(items):
        for item in items:
            yield item
            yield from walk(item.get("Displays", []))
    layers = {d.get("Topic", {}).get("Value"): d for d in walk(displays)
              if d.get("Topic", {}).get("Value")}
    for topic in ("observed", "untraversed", "roadmap", "global_path", "selected_leg", "path", "goal",
                  "exploration_targets"):
        layers["/scout/" + topic]["Name"] += " (XY)"
    # The full point cloud includes upper floors. Start on the measured
    # elevation surface, with all raw LiDAR returns still available on demand.
    for topic, enabled in (("points", False), ("observed", False), ("elevation", True)):
        layer = layers["/scout/" + topic]
        layer["Enabled"] = layer["Value"] = enabled
    layers["/scout/elevation"]["Alpha"] = .52
    groups = next(d for d in displays if d["Name"] == "HT headings")
    active_heading = {"up": "s6", "turn": "s0"}.get(grade, "s2")
    for layer in groups["Displays"]:
        layer["Enabled"] = layer["Value"] = layer["Color Layer"] == active_heading
    trace = layers["/scout/trajectory"]
    trace["Name"] = "Driven trajectory (XYZ)"
    trace["Topic"]["Value"] = "/scout/garage/trajectory"
    trace["Offset"]["Z"] = 0
    vehicle = deepcopy(layers["/scout/roadmap"])
    vehicle["Name"] = "Scout on slope (3D)"
    vehicle["Topic"]["Value"] = "/scout/garage/vehicle"
    displays.append(vehicle)
    # Camera only. The planner receives no midpoint or intermediate goal.
    x, y, z, distance, scale, pitch, yaw = {
        "turn": (1.6, 1.2, 3.05, 9.2, 80, .76, -.72),
        "down": (0, 5., 2.78, 14., 46, .62, .35),
        "up": (0, -5., 2.78, 14., 46, .62, .35),
    }.get(grade, (0, 1.8, 3.1, 8., 80, .62, .35))
    slope = {
        "Class": "rviz_default_plugins/Orbit", "Name": "Slope profile",
        "Target Frame": "map", "Distance": distance, "Pitch": pitch, "Yaw": yaw,
        "Near Clip Distance": .01, "Focal Point": {"X": x, "Y": y, "Z": z},
        "Value": "Orbit (rviz_default_plugins)"}
    visual["Views"]["Saved"].append(slope)
    visual["Views"]["Current"] = dict(slope)
    visual["Views"]["Saved"].append({
        "Class": "rviz_default_plugins/TopDownOrtho", "Name": "Garage overhead",
        "Target Frame": "map", "Angle": 0, "Scale": scale, "X": x, "Y": y,
        "Value": "TopDownOrtho (rviz_default_plugins)"})
    return data


def prepare(context, *, check_only=False, check_files=False):
    if "incremental_low" in context.launch_configurations:
        raise ValueError("incremental_low is unavailable in Garage")
    if any(key in context.launch_configurations for key in ("return_after_s", "relay_profile", "return_profile")):
        raise ValueError("return_after_s, relay_profile and return_profile are unavailable in Garage")
    if any(context.launch_configurations.get(key, "none") != "none"
           for key in ("recovery_profile", "terminal_profile")):
        raise ValueError("recovery_profile and terminal_profile are unavailable in Garage")
    if context.launch_configurations.get("prefix_profile") == "sensor":
        raise ValueError("sensor is unavailable in Garage")
    cfg = lambda key: LC(key).perform(context)
    if cfg("domain_id") != "79" or cfg("use_sim_time").lower() != "true":
        raise ValueError("Garage requires local domain 79 and use_sim_time:=true")
    if any(context.environment.get(key) for key in ("ROS_DISCOVERY_SERVER", "CYCLONEDDS_URI")):
        raise ValueError("Garage requires a clean local discovery environment")
    grade = cfg("grade")
    if grade in GRADES:
        if (cfg("mode") != "navigation" or cfg("spawn") != "slope" or cfg("policy") != "pair"
                or cfg("goal") != GRADES[grade]["goal"] or cfg("max_frames") != "320"):
            raise ValueError("A registered Garage run requires its original spawn, goal, policy and budget")
        if grade == "turn" and cfg("prefix_profile") != "probe":
            raise ValueError("The registered turn requires prefix_profile:=probe")
    if grade not in ("down", "up") and cfg("direction_audit") == "true":
        raise ValueError("direction_audit requires grade:=down or grade:=up")
    if cfg("mode") != "navigation" and cfg("prefix_profile") != "progress":
        raise ValueError("An observation prefix requires Garage navigation")
    if cfg("direction_audit") == "true" and not cfg("sim_record_dir"):
        raise ValueError("direction_audit requires an output directory")
    folder = source_directory()
    launch = folder / "garage.launch.py"
    plugin = folder / ".build/libgarage_aede.so"
    if not launch.is_file() or not plugin.is_file():
        raise FileNotFoundError(f"Build the separate Garage plugin first with {folder / 'build.sh'}")
    visual = IfCondition(LC("rviz")).evaluate(context)
    evidence = cfg("sim_record_dir")
    if evidence == "auto":
        tag = datetime.now().strftime("view_%Y%m%d_%H%M%S_%f")
        evidence = str(folder.parents[1] / "evidence/garage" / tag)
    if evidence:
        evidence = str(Path(evidence).expanduser().absolute())
        if Path(evidence).exists():
            raise FileExistsError(f"Choose a new sim_record_dir, already exists: {evidence}")
    if check_only or check_files:
        report = check_inputs(context, mode="garage", check_only=check_only)
        if check_only:
            return report
    env = dict(ROS_DOMAIN_ID="79", ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
               PYTHONDONTWRITEBYTECODE="1", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               CUPY_CACHE_DIR=str(folder / ".build/cupy_cache"),
               CUDA_CACHE_PATH=str(folder / ".build/cuda_cache"))
    actions = [SetEnvironmentVariable(k, v) for k, v in env.items()]
    if evidence:
        actions.append(LogInfo(msg="Garage evidence: " + evidence))
    if visual:
        scratch = tempfile.TemporaryDirectory(prefix="scout_garage_view_")
        atexit.register(scratch.cleanup)
        config = Path(scratch.name) / "scout_garage.rviz"
        config.write_text(yaml.safe_dump(garage_view(grade), allow_unicode=True, sort_keys=False))
        actions.extend([
            Node(package="rviz2", executable="rviz2", name="scout_garage_rviz", output="screen",
                 arguments=["-d", str(config)], additional_env=rviz_environment(),
                 parameters=[{"use_sim_time": True}]),
            Node(package="scout_bringup", executable="audit", name="scout_garage_overlay",
                 output="screen", parameters=[{"output_file": "", "show_overlay": True,
                                               "garage_display": True}])
        ])
    # Exactly one adapter supplies the planner, GPU processing, physics, vehicle
    # markers, trajectory, recorder and the only execution path.
    args = {key: cfg(key) for key in ("mode", "spawn", "goal", "policy", "max_frames", "hold",
                                      "direction_audit", "prefix_profile", "weights")}
    if grade in GRADES:
        args.update(GRADES[grade])
    if args["goal"] == "manual":
        args["goal"] = ""
    args.update(sim_record_dir=evidence, show_vehicle="true" if visual else "false")
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
                                            launch_arguments=args.items()))
    return actions


def garage(*, check_only=False, check_files=False):
    from scout_perception.runtime import WEIGHTS
    return LaunchDescription([
        DeclareLaunchArgument("weights", default_value=str(WEIGHTS)),
        DeclareLaunchArgument("domain_id", default_value="79"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("sigterm_timeout", default_value="20",
                              description="Wall seconds to allow Garage children to exit after SIGINT"),
        DeclareLaunchArgument("hold", default_value=LC("rviz"),
                              description="Keep the stopped Garage simulation visible at the end"),
        DeclareLaunchArgument("mode", default_value="navigation", choices=["navigation", "exploration"]),
        DeclareLaunchArgument("grade", default_value="none", choices=["none", "down", "up", "turn"],
                              description="Use a 10 m grade or a single off-axis goal on the same slope"),
        DeclareLaunchArgument("spawn", default_value="slope", choices=["slope", "flat", "upper"]),
        DeclareLaunchArgument("goal", default_value=GradeDefault(
            {"none": "0.0,3.6,1.5707963267948966", **{k: v["goal"] for k,v in GRADES.items()}})),
        DeclareLaunchArgument("prefix_profile", default_value=GradeDefault(
            {"none": "progress", "up": "progress", "down": "progress", "turn": "probe"}),
                              choices=["progress", "probe"]),
        DeclareLaunchArgument("direction_audit", default_value="false", choices=["true", "false"],
                              description="Log per-direction strips for a registered 10 m slope run"),
        DeclareLaunchArgument("policy", default_value="pair"),
        DeclareLaunchArgument("max_frames", default_value=GradeDefault(
            {"none": "160", "down": "320", "up": "320", "turn": "320"})),
        DeclareLaunchArgument("sim_record_dir", default_value="auto",
                              description="New Garage run directory, or auto to create a unique one"),
        OpaqueFunction(function=prepare, kwargs={"check_only": check_only, "check_files": check_files})
    ])
