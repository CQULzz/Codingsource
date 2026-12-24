"""Use real Humble launch substitutions and inclusion. Do not execute processes or create DDS nodes."""
import os
from pathlib import Path

import pytest
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

from scout_bringup import scout as entry
from scout_bringup.garage import garage
from scout_bringup.launch_system import replay, simulation


@pytest.fixture
def context(monkeypatch, tmp_path):
    monkeypatch.setattr(os, "environ", os.environ.copy())
    monkeypatch.setenv("SCOUT_CACHE_DIR", str(tmp_path / "cache"))
    for name in ("ROS_DISCOVERY_SERVER", "CYCLONEDDS_URI", "SCOUT_ARCHIVE", "SCOUT_WORK"):
        monkeypatch.delenv(name, raising=False)
    return LaunchContext()


def enter(context, **overrides):
    context.launch_configurations.update(overrides)
    mode, check, choose = entry.scout().entities
    mode.execute(context)
    check.execute(context)
    group, = choose.execute(context)
    assert isinstance(group, GroupAction)
    jobs = iter(group.execute(context))
    for task in jobs:
        if isinstance(task, LaunchDescription):
            return task, jobs
        task.execute(context)
    pytest.fail("No task selected")


def resolve(context, **overrides):
    description, rest = enter(context, **overrides)
    for job in description.entities:
        if isinstance(job, Node):
            assert job.node_package == "scout_navigation"
            params, = evaluate_parameters(context, job._Node__parameters)
            return params, description, rest
        assert isinstance(job, (DeclareLaunchArgument, OpaqueFunction))
        for action in job.execute(context) or []:
            assert not isinstance(action, Node)
            action.execute(context)
    pytest.fail("No planner")


def test_help_covers_every_original_argument():
    args = {arg.name: arg for arg in entry.scout().get_launch_arguments()}
    assert set(args["mode"].choices) == set(entry.MODES)
    assert perform_substitutions(LaunchContext(), args["mode"].default_value) == "replay"
    for mode, desc in (("replay", replay()), ("navigation", simulation("navigation")),
                       ("exploration", simulation("exploration")), ("garage", garage())):
        for item in desc.get_launch_arguments():
            public = "garage_mode" if item.name == "mode" else item.name
            assert mode in args[public].description
    assert "object at 0x" not in str([a.description for a in args.values()])
    assert all(k in args for k in ("sim_archive", "sim_workspace", "sim_record_dir"))


@pytest.mark.parametrize("overrides,recording,limit,goal", [
    ({}, "september", "48", "0.08,4.36,1.5707963267948966"),
    (dict(mode="replay", recording="october"), "october", "22", "auto"),
    (dict(mode="replay", recording="october", overlap_replay="true"), "october", "22", "auto"),
    (dict(mode="replay", recording="october", step="true", step_from="20",
          goal="auto_reselect", max_frames="43"), "october", "43", "auto_reselect"),
])
def test_replay_is_recorded_input_only(context, monkeypatch, tmp_path, overrides, recording, limit, goal):
    from scout_perception.recording import OCTOBER_BAG
    # A replay-only build has no simulator package or Garage adapter.
    def no_sim(_):
        pytest.fail("Simulator requested by replay")
    monkeypatch.setattr(entry, "get_package_prefix", no_sim)
    bag = tmp_path / (OCTOBER_BAG.name if recording == "october" else "example_bag")
    bag.mkdir()
    (bag / "metadata.yaml").touch()
    weights = tmp_path / "weights.pth"
    weights.touch()
    params, desc, _ = resolve(context, bag=str(bag), weights=str(weights), rviz="false", **overrides)
    cfg = context.launch_configurations
    assert "mode" not in cfg and "scene" not in cfg and "sim_archive" not in cfg
    assert cfg["recording"] == recording and cfg["max_frames"] == limit
    assert params["default_goal"] == goal and params["sim_prior"] is False
    assert context.environment["ROS_DOMAIN_ID"] == "85"
    assert context.environment["ROS_LOCALHOST_ONLY"] == "1"
    assert [n.node_package for n in desc.entities if isinstance(n, Node)] == ["scout_navigation", "rviz2"]
    assert desc.entities[-2].execute(context) == []
    include, = desc.entities[-1].execute(context)
    assert isinstance(include, IncludeLaunchDescription)
    assert dict(include.launch_arguments)["source"] == "bag"
    jobs = include.execute(context)
    for action in jobs[:-1]:
        action.execute(context)
    sensor, = [a for a in jobs[-1].entities if isinstance(a, Node)]
    assert sensor.node_package == "scout_perception"
    assert cfg["source"] == "bag"
    assert cfg["overlap_replay"] == overrides.get("overlap_replay", "false")


@pytest.mark.parametrize("mode", ["navigation", "exploration"])
def test_simulation_scope_and_parameters(context, monkeypatch, tmp_path, mode):
    # A missing package is covered separately, including on replay-only hosts.
    monkeypatch.setattr(entry, "get_package_prefix", lambda _: str(tmp_path))
    monkeypatch.setenv("SCOUT_ARCHIVE", str(tmp_path / "archive"))
    monkeypatch.setenv("SCOUT_WORK", str(tmp_path / "work"))
    context.environment["ROS_DOMAIN_ID"] = "0"
    weights = tmp_path / "independent.pth"
    weights.touch()
    args = dict(scene="tunnel", sim_archive="/explicit", weights=str(weights), rviz="false")
    args.update(dict(goal="-7.68,2.88,-0.78", prefix_profile="detour") if mode == "navigation" else
                dict(policy="pair_path_ticks", return_after_s="30", return_profile="detour"))
    params, description, rest = resolve(context, mode=mode, **args)
    cfg = context.launch_configurations
    assert "mode" not in cfg and "recording" not in cfg and "grade" not in cfg
    assert cfg["sim_workspace"] == str(tmp_path / "work") and cfg["sim_archive"] == "/explicit"
    assert cfg["weights"] == str(weights) and cfg["scene"] == "tunnel"
    assert context.environment["ROS_DOMAIN_ID"] == "77" and params["sim_prior"] is True
    assert params["mode"] == mode
    if mode == "navigation":
        assert params["default_goal"] == args["goal"] and "return_profile" not in params
    else:
        assert params["return_after_s"] == "30" and params["return_profile"] == "detour"
        assert "prefix_profile" not in params and params["policy"] == args["policy"]
    # Leave child simulators unexpanded. They are only included by sim_source.
    assert isinstance(description.entities[-1], OpaqueFunction)
    for item in rest:
        item.execute(context)
    assert context.environment["ROS_DOMAIN_ID"] == "0"
    assert context.launch_configurations == dict(mode=mode, check_only="false", **args)


@pytest.mark.parametrize("options,expected", [
    (dict(grade="turn"), ("navigation", "3.2,2.4,0", "probe", "320")),
    (dict(garage_mode="exploration"), ("exploration", "0.0,3.6,1.5707963267948966", "progress", "160")),
])
def test_garage_inner_mode_and_grade_defaults(context, options, expected):
    desc, _ = enter(context, mode="garage", rviz="false", **options)
    for arg in desc.entities:
        if isinstance(arg, DeclareLaunchArgument):
            arg.execute(context)
    cfg = context.launch_configurations
    assert [cfg[name] for name in ("mode", "goal", "prefix_profile", "max_frames")] == list(expected)
    assert cfg["hold"] == "false" and cfg["domain_id"] == "79" and "garage_mode" not in cfg
    assert "recording" not in cfg and "return_profile" not in cfg


@pytest.mark.parametrize("args,error", [
    (dict(mode="manual"), "mode"),
    (dict(mode="replay", domain_id="77"), "reserved"),
    (dict(mode="replay", grade="turn"), "grade"),
    (dict(mode="replay", scene="indoor"), "scene"),
    (dict(mode="replay", sim_workspace="/tmp"), "sim_workspace"),
    (dict(mode="replay", return_after_s="10"), "return_after_s"),
    (dict(mode="navigation", recording="october"), "recording"),
    (dict(mode="exploration", use_sim_time="false"), "use_sim_time"),
    (dict(mode="navigation", domain_id="85"), "domain 77"),
    (dict(mode="navigation", goal="auto_reselect"), "auto_reselect"),
    (dict(mode="exploration", prefix_profile="probe"), "prefix_profile"),
    (dict(mode="exploration", return_profile="detour"), "return_profile"),
    (dict(mode="garage", scene="tunnel"), "scene"),
    (dict(mode="garage", return_profile="progress"), "return_profile"),
    (dict(mode="garage", garage_mode="garage"), "mode"),
    (dict(mode="garage", domain_id="77"), "Garage requires"),
])
def test_bad_combinations_fail_before_first_process(context, args, error, monkeypatch):
    monkeypatch.setattr(entry, "get_package_prefix", lambda _: "/no/process")
    with pytest.raises((RuntimeError, ValueError), match=error):
        resolve(context, **args)


def test_cli_typo_and_missing_simulator(context, monkeypatch):
    with pytest.raises(ValueError, match="recroding.*recording"):
        enter(LaunchContext(argv=["recroding:=october"]), recroding="october")
    def missing(name):
        raise PackageNotFoundError(name)
    monkeypatch.setattr(entry, "get_package_prefix", missing)
    with pytest.raises(RuntimeError, match="scout_sim"):
        enter(context, mode="exploration")


@pytest.mark.parametrize("mode", entry.MODES)
def test_preflight_never_creates_processes_or_evidence(context, tmp_path, monkeypatch, mode):
    from launch.actions import LogInfo, SetLaunchConfiguration
    from scout_bringup import garage as adapter
    def forbidden(*args, **kwargs):
        pytest.fail("No optional simulator, RViz config or process on this path")
    monkeypatch.setattr(entry, "get_package_prefix",
                        (lambda _: "installed") if mode in ("navigation", "exploration") else forbidden)
    monkeypatch.setattr(adapter, "source_directory", (lambda: tmp_path) if mode == "garage" else forbidden)
    monkeypatch.setattr(adapter, "garage_view", forbidden)
    weights = tmp_path / "example.pth"
    weights.touch()
    out = tmp_path / "records"
    args = dict(mode=mode, check_only="true", weights=str(weights))
    if mode == "replay":
        (tmp_path / "metadata.yaml").touch()
        args.update(bag=str(tmp_path), goal="manual")
    elif mode == "garage":
        (tmp_path / "garage.launch.py").touch()
        (tmp_path / ".build").mkdir()
        (tmp_path / ".build/libgarage_aede.so").touch()
        args.update(grade="turn", sim_record_dir=str(out))
    else:
        args.update(sim_record_dir=str(out))
    if mode != "garage":
        args.update(record=str(out / "metrics.jsonl"))
    task, _ = enter(context, **args)
    reports = 0
    for job in task.entities:
        assert isinstance(job, (DeclareLaunchArgument, OpaqueFunction))
        for extra in job.execute(context) or []:
            assert isinstance(extra, (LogInfo, SetLaunchConfiguration))
            if isinstance(extra, LogInfo):
                reports += 1
            else:
                extra.execute(context)
    assert reports == 1
    assert not out.exists() and not (tmp_path / "cache").exists()


@pytest.mark.parametrize("check", ["false", "true"])
def test_missing_input_before_first_process(context, tmp_path, check):
    with pytest.raises(FileNotFoundError, match="Missing original HT weights"):
        resolve(context, weights=str(tmp_path / "missing"), check_only=check)
    weights = tmp_path / "weights.pth"
    weights.touch()
    with pytest.raises(FileNotFoundError, match="ROS 2 bag directory"):
        resolve(LaunchContext(), weights=str(weights), bag=str(tmp_path), check_only=check)


def test_garage_forwards_custom_weights(context, tmp_path, monkeypatch):
    from scout_bringup import garage as adapter
    monkeypatch.setattr(adapter, "source_directory", lambda: tmp_path)
    (tmp_path / "garage.launch.py").touch()
    (tmp_path / ".build").mkdir()
    (tmp_path / ".build/libgarage_aede.so").touch()
    weights = tmp_path / "custom.pth"
    weights.touch()
    desc, _ = enter(context, mode="garage", rviz="false", grade="turn", weights=str(weights))
    for action in desc.entities:
        jobs = action.execute(context)
    child, = (job for job in jobs if isinstance(job, IncludeLaunchDescription))
    assert dict(child.launch_arguments)["weights"] == str(weights)


def test_unrelated_parent_cli_is_scoped(tmp_path):
    context = LaunchContext(argv=["robot_name:=Scout", "unrelated:=true"])
    parent = dict(robot_name="Scout", unrelated="true")
    desc, rest = enter(context, **parent)
    assert not set(parent).intersection(context.launch_configurations)
    for job in rest:
        job.execute(context)
    assert context.launch_configurations == dict(parent, mode="replay", check_only="false")


@pytest.mark.parametrize("key", ["source", "sim_sync_nav", "show_vehicle"])
def test_no_child_overrides_on_cli(key):
    with pytest.raises(ValueError, match=key):
        enter(LaunchContext(argv=[key + ":=false"]), **{key: "false"})


@pytest.mark.parametrize("mode", ["navigation", "exploration", "garage"])
def test_overlap_does_not_reach_simulators(context, mode):
    with pytest.raises(ValueError, match="overlap_replay"):
        enter(context, mode=mode, overlap_replay="true")
