"""Shared orchestration. Only simulation launches may include a controller."""
from hashlib import sha256
import json
from math import isfinite
import os
import platform
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, SetEnvironmentVariable, Shutdown,
                            UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as Param


def asset_root():
    return Path(os.getenv("SCOUT_ASSETS") or os.getenv("SCOUT_DATA_ROOT") or "/mnt/data/lzz/Scout_project/home/lzz")


def share(package, *parts):
    return str(Path(get_package_share_directory(package)).joinpath(*parts))


def local_domain(context, *, sim, check_only=False):
    """Validate the complete session before the first process enters DDS."""
    domain = int(LC("domain_id").perform(context))
    if not 0 <= domain <= 232:
        raise ValueError("domain_id must be in [0, 232]")
    if sim:
        if domain != 77 or LC("use_sim_time").perform(context).lower() != "true":
            raise ValueError("This AEDE adapter requires local domain 77 and use_sim_time:=true")
        if context.environment.get("ROS_DISCOVERY_SERVER"):
            raise ValueError("Unset ROS_DISCOVERY_SERVER for local AEDE simulation")
    elif domain in (77, 79):
        raise ValueError("Domains 77 and 79 are reserved for simulators. Use domain_id:=85 for replay")
    if check_only:
        return []
    cache = Path(os.environ.get("SCOUT_CACHE_DIR", Path.cwd() / "evidence/perception"))
    cache.mkdir(exist_ok=True, parents=True)
    return [UnsetEnvironmentVariable("ROS_DISCOVERY_SERVER"),
            SetEnvironmentVariable("CUPY_CACHE_DIR", str(cache / "cupy_cache")),
            SetEnvironmentVariable("CUDA_CACHE_PATH", str(cache / "cuda_cache")),
            SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
            SetEnvironmentVariable("ROS_DOMAIN_ID", str(domain))]


def rviz_environment():
    # Keep the plugin resident until rclcpp has destroyed its last callback group.
    # Humble/Orin can unload it too early when an RViz window closes on SIGINT.
    if platform.machine() != "aarch64":
        return {}
    path = Path(get_package_prefix("grid_map_rviz_plugin")) / "lib/libgrid_map_rviz_plugin.so"
    overlay = Path(get_package_prefix("rviz_2d_overlay_plugins")) / "lib/librviz_2d_overlay_plugins.so"
    return {"LD_PRELOAD": ":".join(filter(None, [str(path), str(overlay), os.getenv("LD_PRELOAD")]))}


def check_navigation_profiles(context, *, navigation):
    args = context.launch_configurations
    prefix = args.get("prefix_profile")
    recovery = args.get("recovery_profile", "none")
    terminal = args.get("terminal_profile", "none")
    if not navigation and (prefix == "sensor" or recovery != "none" or terminal != "none"):
        raise ValueError("sensor, recovery_profile and terminal_profile require Indoor or Tunnel navigation on domain 77")
    if recovery != "none" and prefix != "sensor":
        raise ValueError("recovery_profile:=measured requires prefix_profile:=sensor")
    if terminal != "none" and prefix not in ("detour", "probe", "sensor"):
        raise ValueError("terminal_profile:=evidence requires detour, probe or sensor")
    if prefix != "sensor" and terminal == "none":
        return
    try:
        goal = [float(v) for v in LC("goal").perform(context).split(",")]
    except ValueError:
        goal = []
    if len(goal) != 3 or not all(isfinite(v) for v in goal):
        raise ValueError("sensor and terminal_profile:=evidence require an explicit finite goal:=x,y,yaw")
    if prefix != "sensor":
        return
    scene = LC("scene").perform(context)
    scenario = {"indoor": "qcap_in_q2", "tunnel": "longthrough_tu_a1"}[scene]
    archive = Path(LC("sim_archive", default=os.getenv("SCOUT_ARCHIVE") or str(asset_root())).perform(context))
    world = archive / "Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env" / scenario / "scenario"
    setup = json.loads((world / "setup.json").read_text())
    expected = "2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662"
    if (setup.get("original_scene") != scene or setup.get("table") != expected
            or sha256((world / "rays.bin").read_bytes()).hexdigest() != expected):
        raise ValueError("sensor requires the calibrated AEDE Helios ray table")


def normalize_goal(context, *, navigation, exploration=False):
    from scout_navigation.handoff import check_options
    args = context.launch_configurations
    if "incremental_low" in args:
        if (not (navigation or exploration) or args.get("scene") not in ("indoor", "tunnel")
                or args["incremental_low"] not in ("false", "true")):
            raise ValueError("incremental_low is a strict AEDE simulation boolean")
        if args["incremental_low"] == "true" and args.get("relay_profile", "off") != "off":
            raise ValueError("incremental_low is unavailable with relay_profile")
    if not exploration and "return_profile" in args:
        raise ValueError("return_profile requires simulated exploration")
    if exploration and args.get("prefix_profile", "progress") != "progress":
        raise ValueError("exploration requires prefix_profile:=progress, sensor is for navigation")
    check_options(args.get("return_after_s", "0"), args.get("relay_profile", "off"),
                  return_profile=args.get("return_profile", "progress"), scene=args.get("scene", ""),
                  exploration=exploration, policy=args["policy"], search=args["search_profile"],
                  update=args["update_profile"], goal=args["goal"])
    from launch.actions import SetLaunchConfiguration
    check_navigation_profiles(context, navigation=navigation)
    if LC("goal").perform(context) == "auto_reselect" and "recording" not in context.launch_configurations:
        raise ValueError("auto_reselect is only available for bag replay")
    if LC("goal").perform(context) == "manual":
        return [SetLaunchConfiguration("goal", "")]
    return []


def check_inputs(context, *, mode, check_only=False):
    """Check paths before the first process. No bag scan, model load or simulation."""
    cfg = context.launch_configurations
    weights = Path(cfg["weights"]).expanduser().absolute()
    if not weights.is_file():
        raise FileNotFoundError(f"Missing original HT weights: {weights}")
    if mode == "replay":
        bag = Path(cfg["bag"]).expanduser().absolute()
        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(f"Expected a ROS 2 bag directory: {bag}")
    if cfg.get("record") and Path(cfg["record"]).expanduser().exists():
        raise FileExistsError(f"Choose a new record path, already exists: {cfg['record']}")
    if not check_only:
        return []
    summary = [f"mode={mode}", f"domain={cfg['domain_id']}", f"weights={weights}"]
    if mode == "replay":
        summary.extend([f"recording={cfg['recording']}", f"bag={bag}"])
    elif mode == "garage":
        summary.extend([f"garage_mode={cfg['mode']}", f"grade={cfg['grade']}", "Garage plugin found"])
    else:
        summary.extend([f"scene={cfg['scene']}", "scout_sim package found"])
    return [LogInfo(msg="Scout launch checks passed: " + ", ".join(summary) +
                    ". No nodes started. GPU, model, full data, physics and controller untested.")]


def common(mode, sim, default_goal, domain, *, check_only=False, check_files=False):
    prefix = sim and mode == "navigation"
    exploration = sim and mode == "exploration"
    setup = [
        DeclareLaunchArgument("domain_id", default_value=domain,
                              description="Local DDS domain for all launched processes"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("policy", default_value="pair"),
        DeclareLaunchArgument("search_profile", default_value="baseline", choices=["baseline", "repair"],
                              description="Opt in to bounded fine-grid repair of a failed coarse connection"),
        DeclareLaunchArgument("update_profile", default_value="full", choices=["full", "incremental", "ports"],
                              description="Map maintenance: full, incremental swept support, or Boolean port reuse"),
        *([DeclareLaunchArgument("incremental_low", default_value="false", choices=["false", "true"],
                                 description="Reuse historical minimum score bounds in Indoor or Tunnel")]
          if sim else []),
        *([DeclareLaunchArgument("return_after_s", default_value="0",
                                 description="Return to the first measured pose after this many simulation seconds (0 disables)"),
           DeclareLaunchArgument("return_profile", default_value="progress", choices=["progress", "detour"],
                                 description="Use a verified approach prefix only after the timed return starts"),
           DeclareLaunchArgument("relay_profile", default_value="off",
                                 choices=["off", "rolling", "truncate", "arrival"],
                                 description="Optional exploration relay. Requires rate_path_ticks, baseline and full")]
          if exploration else []),
        *([DeclareLaunchArgument("prefix_profile", default_value="progress",
                                 choices=["progress", "detour", "probe", "sensor"],
                                 description="Observation prefix for simulated goals. sensor needs explicit x,y,yaw"),
           DeclareLaunchArgument("recovery_profile", default_value="none", choices=["none", "measured"],
                                 description="Optional retreat on measured terrain with the sensor prefix"),
           DeclareLaunchArgument("terminal_profile", default_value="none", choices=["none", "evidence"],
                                 description="Check evidence for the final action before searching for a fixed goal")]
          if prefix else []),
        DeclareLaunchArgument("goal", default_value=default_goal,
                              description="x,y,yaw in map (m, m, rad), auto or manual for RViz. Replay also supports auto_reselect"),
        DeclareLaunchArgument("record", default_value="",
                              description="Optional new JSONL path for live ROS output metrics"),
        OpaqueFunction(function=local_domain, kwargs={"sim": sim, "check_only": check_only}),
        OpaqueFunction(function=normalize_goal, kwargs={"navigation": prefix, "exploration": exploration}),
    ]
    if check_only or check_files:
        setup.append(OpaqueFunction(function=check_inputs,
                                    kwargs={"mode": mode if sim else "replay", "check_only": check_only}))
    if check_only:
        return setup
    return setup + [
        Node(package="scout_navigation", executable="planner", output="screen",
             parameters=[{
                 "use_sim_time": Param(LC("use_sim_time"), value_type=bool),
                 "search_profile": Param(LC("search_profile"), value_type=str),
                 "update_profile": Param(LC("update_profile"), value_type=str),
                 **({"incremental_low": Param(LC("incremental_low"), value_type=bool),
                     "aede_scene": Param(LC("scene"), value_type=str)} if sim else {}),
                 **({"return_after_s": Param(LC("return_after_s"), value_type=str),
                     "return_profile": Param(LC("return_profile"), value_type=str),
                     "return_scene": Param(LC("scene"), value_type=str),
                     "relay_profile": Param(LC("relay_profile"), value_type=str)} if exploration else {}),
                 **({"prefix_profile": Param(LC("prefix_profile"), value_type=str),
                     "recovery_profile": Param(LC("recovery_profile"), value_type=str),
                     "terminal_profile": Param(LC("terminal_profile"), value_type=str),
                     "scanner_profile": "aede_planar_helios"} if prefix else {}),
                 "mode": mode, "policy": Param(LC("policy"), value_type=str), "frame_id": "map", "goal_topic": "/goal_pose",
                 "default_goal": Param(LC("goal"), value_type=str), "sim_prior": sim,
             }], on_exit=Shutdown(reason="Scout planner exited")),
        Node(package="rviz2", executable="rviz2", name="scout_rviz", output="screen",
             arguments=["-d", share("scout_bringup", "rviz", "scout.rviz")],
             additional_env=rviz_environment(),
             parameters=[{"use_sim_time": Param(LC("use_sim_time"), value_type=bool)}],
             condition=IfCondition(LC("rviz"))),
        OpaqueFunction(function=record_if_requested, kwargs={"replay_display": not sim})
    ]


def record_if_requested(context, *, replay_display):
    filename = LC("record").perform(context)
    visual = IfCondition(LC("rviz")).evaluate(context)
    if not filename and not visual:
        return []
    if filename:
        filename = Path(filename).expanduser().absolute()
        if filename.exists():
            raise FileExistsError(f"Choose a new record path, already exists: {filename}")
        filename.parent.mkdir(parents=True, exist_ok=True)
    return [Node(package="scout_bringup", executable="audit", output="screen",
                 parameters=[{"output_file": Param(str(filename), value_type=str), "show_overlay": visual,
                              "replay_display": replay_display}])]


def replay(*, check_only=False, check_files=False):
    from scout_perception.runtime import OCTOBER_BAG, WEIGHTS
    root = asset_root()
    october = EqualsSubstitution(LC("recording"), "october")
    # Select defaults only. User-specified goals, frame limits (including 0) and paths take precedence.
    directory = IfElseSubstitution(october, str(OCTOBER_BAG), str(root / "rosbag2_2026_09_01-16_40_20"))
    goal = IfElseSubstitution(october, "auto", "0.08,4.36,1.5707963267948966")
    return LaunchDescription([
        DeclareLaunchArgument("recording", default_value="september", choices=["september", "october"],
                              description="Select the recorded rig and its own calibrated pose reader"),
        DeclareLaunchArgument("bag", default_value=directory),
        DeclareLaunchArgument("weights", default_value=str(WEIGHTS)),
        DeclareLaunchArgument("hold", default_value="true"),
        DeclareLaunchArgument("step", default_value="false", description="Wait for /scout/next_frame between scans"),
        DeclareLaunchArgument("step_from", default_value="0",
                              description="With step:=true, process this many frames before pausing (0 starts at 1)"),
        DeclareLaunchArgument("sync_nav", default_value="true",
                              description="Wait for a same-stamp navigation result before publishing the next scan"),
        DeclareLaunchArgument("overlap_replay", default_value="false", choices=["false", "true"],
                              description="Prepare one private bag frame during the prior ACK wait. Requires sync_nav, no stepping"),
        DeclareLaunchArgument("rate", default_value="1.0"),
        DeclareLaunchArgument("max_frames", default_value=IfElseSubstitution(october, "22", "48"),
                              description="Demonstration length (September 48, October 22). Set 0 to reach EOF"),
        OpaqueFunction(function=check_replay_input),
        *common("navigation", False, goal, "85", check_only=check_only, check_files=check_files),
        *([] if check_only else [OpaqueFunction(function=bag_source)])
    ])


def check_replay_input(context):
    """Reject an incompatible rig or impossible stepping request before starting any node."""
    from scout_perception.runtime import OCTOBER_BAG
    recording = LC("recording").perform(context)
    bag = Path(LC("bag").perform(context)).expanduser().absolute()
    limit = int(LC("max_frames").perform(context))
    start = int(LC("step_from").perform(context))
    if IfCondition(LC("overlap_replay", default="false")).evaluate(context) and (
            not IfCondition(LC("sync_nav")).evaluate(context) or IfCondition(LC("step")).evaluate(context) or start):
        raise ValueError("overlap_replay needs sync_nav:=true, step:=false and step_from:=0")
    if limit < 0 or start < 0:
        raise ValueError("max_frames and step_from must be nonnegative")
    if start and (not IfCondition(LC("step")).evaluate(context) or (limit and start >= limit)):
        raise ValueError("step_from needs step:=true and a later frame within max_frames (or 0 for EOF)")
    if (recording == "october") != (bag.name == OCTOBER_BAG.name):
        raise ValueError("Select recording:=october only for the calibrated October bag")
    return []


def bag_source(context):
    bag = Path(LC("bag").perform(context)).expanduser().absolute()
    weights = Path(LC("weights").perform(context)).expanduser().absolute()
    if not (bag / "metadata.yaml").is_file():
        raise FileNotFoundError(f"Expected a ROS 2 bag directory: {bag}")
    if not weights.is_file():
        raise FileNotFoundError(f"Missing original HT weights: {weights}")
    forwarded = {k: LC(k) for k in ("recording", "step", "step_from", "sync_nav", "overlap_replay", "hold", "rate",
                                    "use_sim_time", "max_frames")}
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share("scout_perception", "launch", "perception.launch.py")),
        launch_arguments={"source": "bag", "bag": str(bag), "weights": str(weights), **forwarded}.items()
    )]


def simulation(mode, *, check_only=False, check_files=False):
    from scout_perception.runtime import WEIGHTS
    return LaunchDescription([
        DeclareLaunchArgument("weights", default_value=str(WEIGHTS)),
        DeclareLaunchArgument("scene", default_value="indoor", choices=["indoor", "tunnel"]),
        DeclareLaunchArgument("variance_profile", default_value="cmu", choices=["t119", "cmu"],
                              description="AEDE mapper variance profile, kept separate from real replay"),
        DeclareLaunchArgument("terrain_profile", default_value="flat", choices=["flat", "local_plane"],
                              description="Optional simulation ground estimator; does not change the vehicle model"),
        DeclareLaunchArgument("sim_step_period", default_value="0.1"),
        DeclareLaunchArgument("sim_nav_timeout", default_value="120.0",
                              description="Wall seconds allowed for CUDA warmup and each navigation ACK"),
        *common(mode, True, "", "77", check_only=check_only, check_files=check_files),
        *([] if check_only else [OpaqueFunction(function=sim_source)])
    ])


def sim_source(context):
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share("scout_perception", "launch", "perception.launch.py")),
            launch_arguments={"source": "sim", "sync_nav": "true", "weights": LC("weights"),
                              "variance_profile": LC("variance_profile"),
                              "terrain_profile": LC("terrain_profile"), "use_sim_time": "true"}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share("scout_sim", "launch", "sim.launch.py")),
            launch_arguments={"scene": LC("scene"), "sim_sync_nav": "true",
                              "sim_nav_timeout": LC("sim_nav_timeout"),
                              "sim_step_period": LC("sim_step_period")}.items())
    ]
