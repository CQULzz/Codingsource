"""Exercise launch configuration and isolation without creating DDS participants."""
import os
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from scout_bringup.launch_system import asset_root, replay, simulation
from scout_bringup.garage import prepare


@pytest.fixture
def context(monkeypatch, tmp_path):
    # Humble's LaunchContext.environment is the process environment.
    monkeypatch.setattr(os, "environ", os.environ.copy())
    monkeypatch.setenv("SCOUT_CACHE_DIR", str(tmp_path / "cache"))
    monkeypatch.delenv("ROS_DISCOVERY_SERVER", raising=False)
    return LaunchContext()


@pytest.fixture
def simulator_includes(monkeypatch):
    """Inspect forwarding with the real launch files, even in a replay-only build."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    from scout_bringup import launch_system
    try:
        get_package_share_directory("scout_sim")
    except PackageNotFoundError:
        source = Path(__file__).resolve().parents[2] / "scout_sim"
        assert (source / "launch/sim.launch.py").is_file()

        def share_directory(name):
            return str(source) if name == "scout_sim" else get_package_share_directory(name)

        monkeypatch.setattr(launch_system, "get_package_share_directory", share_directory)
    return launch_system.sim_source


def before_nodes(context, description, **overrides):
    context.launch_configurations.update(overrides)
    for action in description.entities:
        if isinstance(action, Node):
            return
        assert isinstance(action, (DeclareLaunchArgument, OpaqueFunction))
        for child in action.execute(context) or []:
            assert not isinstance(child, Node)
            child.execute(context)
    pytest.fail("No planner in launch description")


@pytest.mark.parametrize("mode, domain", [("replay", "85"), ("navigation", "77"), ("exploration", "77")])
def test_isolation_before_planner(context, mode, domain):
    context.environment.update(ROS_DOMAIN_ID="0", ROS_LOCALHOST_ONLY="0")
    if mode == "replay":
        context.environment["ROS_DISCOVERY_SERVER"] = "server:11811"
    before_nodes(context, replay() if mode == "replay" else simulation(mode))
    assert context.environment["ROS_LOCALHOST_ONLY"] == "1"
    assert context.environment["ROS_DOMAIN_ID"] == domain
    assert "ROS_DISCOVERY_SERVER" not in context.environment
    assert context.launch_configurations["search_profile"] == "baseline"
    assert context.launch_configurations["update_profile"] == "full"
    assert context.launch_configurations["use_sim_time"] == "true"
    if mode == "navigation":
        assert context.launch_configurations["prefix_profile"] == "progress"
    else:
        assert "prefix_profile" not in context.launch_configurations
    if mode != "replay":
        assert context.launch_configurations["terrain_profile"] == "flat"
        assert context.launch_configurations["variance_profile"] == "cmu"


@pytest.mark.parametrize("domain", ["-1", "77", "079", "233"])
def test_reserved_or_invalid_playback_domain(context, domain):
    with pytest.raises(ValueError, match="domain|reserved"):
        before_nodes(context, replay(), domain_id=domain)


@pytest.mark.parametrize("config", [{"domain_id": "85"}, {"use_sim_time": "false"}])
def test_incompatible_simulation(context, config):
    with pytest.raises(ValueError, match="AEDE"):
        before_nodes(context, simulation("navigation"), **config)


def test_remote_simulation_discovery(context):
    context.environment["ROS_DISCOVERY_SERVER"] = "server:11811"
    with pytest.raises(ValueError, match="ROS_DISCOVERY_SERVER"):
        before_nodes(context, simulation("exploration"))


def test_optional_search_and_interactive_goal(context):
    before_nodes(context, replay(), search_profile="repair", goal="manual")
    assert context.launch_configurations["goal"] == ""
    assert context.launch_configurations["search_profile"] == "repair"


@pytest.mark.parametrize("profile", ["detour", "probe"])
def test_simulated_goal_prefix(context, profile):
    before_nodes(context, simulation("navigation"), prefix_profile=profile)
    assert context.launch_configurations["prefix_profile"] == profile


def require_calibration(scene):
    archive = Path(os.getenv("SCOUT_ARCHIVE") or asset_root())
    scenario = {"indoor": "qcap_in_q2", "tunnel": "longthrough_tu_a1"}[scene]
    world = archive / "Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env" / scenario / "scenario"
    for name in ("setup.json", "rays.bin"):
        if not (world / name).is_file():
            pytest.skip(f"Missing {scene} Helios calibration: {world / name}")


@pytest.mark.parametrize("scene", ["indoor", "tunnel"])
def test_sensor_uses_the_calibrated_simulation(context, scene):
    require_calibration(scene)
    before_nodes(context, simulation("navigation"), prefix_profile="sensor", scene=scene, goal="1.16,16.36,1.57")
    assert context.launch_configurations["prefix_profile"] == "sensor"
    assert context.environment["ROS_DOMAIN_ID"] == "77"


@pytest.mark.parametrize("goal", ["", "manual", "auto", "1,2", "0,0,nan", "0,inf,0"])
def test_sensor_requires_finite_goal(context, goal):
    with pytest.raises(ValueError, match="explicit finite goal"):
        before_nodes(context, simulation("navigation"), prefix_profile="sensor", goal=goal)


@pytest.mark.parametrize("mode", ["replay", "exploration", "garage"])
def test_sensor_rejected_outside_navigation(context, mode):
    with pytest.raises(ValueError, match="sensor"):
        if mode == "garage":
            context.launch_configurations["prefix_profile"] = "sensor"
            prepare(context)
        else:
            before_nodes(context, replay() if mode == "replay" else simulation(mode), prefix_profile="sensor")


def test_sensor_rejects_a_different_archive(context, tmp_path):
    with pytest.raises(FileNotFoundError, match="setup.json"):
        before_nodes(context, simulation("navigation"), prefix_profile="sensor",
                     sim_archive=str(tmp_path), goal="1,2,0")


@pytest.mark.parametrize("mode", ["replay", "navigation", "exploration"])
def test_optional_support_cache(context, mode):
    description = replay() if mode == "replay" else simulation(mode)
    before_nodes(context, description, update_profile="incremental")
    assert context.launch_configurations["update_profile"] == "incremental"


@pytest.mark.parametrize("mode", ["replay", "exploration", "garage"])
@pytest.mark.parametrize("key, value", [("recovery_profile", "measured"), ("terminal_profile", "evidence")])
def test_experimental_goal_checks_never_silently_apply_to_other_modes(context, mode, key, value):
    with pytest.raises(ValueError, match=key):
        if mode == "garage":
            context.launch_configurations[key] = value
            prepare(context)
        else:
            before_nodes(context, replay() if mode == "replay" else simulation(mode), **{key: value})


@pytest.mark.parametrize("options, message", [
    ({"prefix_profile": "progress", "terminal_profile": "evidence"}, "terminal_profile"),
    ({"prefix_profile": "progress", "recovery_profile": "measured"}, "recovery_profile"),
    ({"prefix_profile": "detour", "recovery_profile": "measured"}, "recovery_profile"),
    ({"prefix_profile": "probe", "recovery_profile": "measured"}, "recovery_profile"),
    ({"prefix_profile": "probe", "terminal_profile": "evidence", "goal": "manual"}, "finite goal"),
    ({"prefix_profile": "detour", "terminal_profile": "evidence", "goal": "auto"}, "finite goal"),
    ({"prefix_profile": "probe", "terminal_profile": "evidence", "goal": "1,2,nan"}, "finite goal"),
])
def test_fixed_goal_checks_reject_incompatible_options(context, options, message):
    with pytest.raises(ValueError, match=message):
        before_nodes(context, simulation("navigation"), **options)


@pytest.mark.parametrize("scene", ["indoor", "tunnel"])
@pytest.mark.parametrize("prefix, recovery, terminal", [
    ("progress", "none", "none"), ("sensor", "measured", "none"),
    ("sensor", "measured", "evidence"), ("sensor", "none", "evidence"),
    ("detour", "none", "evidence"), ("probe", "none", "evidence"),
])
def test_fixed_goal_parameters_only_reach_planner(context, simulator_includes, scene, prefix, recovery, terminal):
    from launch.utilities import perform_substitutions
    import yaml
    if prefix == "sensor":
        require_calibration(scene)
    desc = simulation("navigation")
    options = {"scene": scene, "goal": "1.16,16.36,1.57"}
    if prefix != "progress":
        options.update(prefix_profile=prefix, recovery_profile=recovery, terminal_profile=terminal)
    before_nodes(context, desc, **options)
    planner, = [job for job in desc.entities if isinstance(job, Node) and job.node_package == "scout_navigation"]
    planner._perform_substitutions(context)
    filename, = [perform_substitutions(context, arg) for arg in planner.cmd
                 if any("launch_params_" in str(getattr(v, "text", "")) for v in arg)]
    params = next(iter(yaml.safe_load(Path(filename).read_bytes()).values()))["ros__parameters"]
    assert (params["prefix_profile"], params["recovery_profile"], params["terminal_profile"]) == (
        prefix, recovery, terminal)
    assert params["default_goal"] == options["goal"]
    for child in simulator_includes(context):
        assert not {"recovery_profile", "terminal_profile"} & {k for k, v in child.launch_arguments}


@pytest.mark.parametrize("profile", ["off", "rolling", "truncate", "arrival"])
@pytest.mark.parametrize("scene", ["indoor", "tunnel"])
def test_handoff_only_reaches_exploration_planner(context, simulator_includes, profile, scene):
    from launch.utilities import perform_substitutions
    import yaml
    desc = simulation("exploration")
    before_nodes(context, desc, scene=scene, policy="rate_path_ticks", relay_profile=profile, return_after_s="7.25")
    planner, = [job for job in desc.entities if isinstance(job, Node) and job.node_package == "scout_navigation"]
    planner._perform_substitutions(context)
    filename, = [perform_substitutions(context, arg) for arg in planner.cmd
                 if any("launch_params_" in str(getattr(v, "text", "")) for v in arg)]
    params = next(iter(yaml.safe_load(Path(filename).read_bytes()).values()))["ros__parameters"]
    assert (params["relay_profile"], params["return_after_s"]) == (profile, "7.25")
    assert params["sim_prior"] and params["mode"] == "exploration"
    for child in simulator_includes(context):
        assert not {"relay_profile", "return_after_s"} & {k for k, v in child.launch_arguments}


@pytest.mark.parametrize("mode", ["navigation", "garage", "replay"])
@pytest.mark.parametrize("options", [dict(return_after_s=".5"), dict(relay_profile="arrival")])
def test_reject_handoff_outside_exploration(context, mode, options):
    with pytest.raises(ValueError, match="return_after_s|relay_profile"):
        if mode == "garage":
            context.launch_configurations.update(options)
            prepare(context)
        else:
            before_nodes(context, replay() if mode == "replay" else simulation(mode), **options)


@pytest.mark.parametrize("options", [
    dict(return_after_s="-1"), dict(return_after_s="inf"), dict(return_after_s="bad"),
    dict(return_after_s="5", goal="auto"), dict(relay_profile="rolling"),
    dict(relay_profile="arrival", policy="rate_path_ticks", update_profile="incremental"),
    dict(relay_profile="truncate", policy="rate_path_ticks", search_profile="repair"),
])
def test_reject_unverified_handoff_configuration(context, options):
    with pytest.raises(ValueError, match="return_after_s|relay_profile"):
        before_nodes(context, simulation("exploration"), **options)


@pytest.mark.parametrize("scene", ["indoor", "tunnel"])
@pytest.mark.parametrize("profile", [None, "detour"])
def test_timed_return_profile_only_reaches_exploration_planner(context, simulator_includes, scene, profile):
    from launch.utilities import perform_substitutions
    import yaml
    desc = simulation("exploration")
    options = {"return_profile": profile} if profile else {}
    before_nodes(context, desc, scene=scene, policy="pair_path_ticks", return_after_s="30", **options)
    planner, = [job for job in desc.entities if isinstance(job, Node) and job.node_package == "scout_navigation"]
    planner._perform_substitutions(context)
    filename, = [perform_substitutions(context, arg) for arg in planner.cmd
                 if any("launch_params_" in str(getattr(v, "text", "")) for v in arg)]
    params = next(iter(yaml.safe_load(Path(filename).read_bytes()).values()))["ros__parameters"]
    assert params["return_profile"] == (profile or "progress")
    assert params["return_scene"] == scene and params["return_after_s"] == "30"
    assert "prefix_profile" not in params and params["relay_profile"] == "off"
    for child in simulator_includes(context):
        assert not {"return_scene", "return_profile", "return_after_s"} & {k for k, v in child.launch_arguments}


@pytest.mark.parametrize("mode", ["replay", "navigation", "garage", "exploration"])
def test_return_detour_rejected_outside_timed_exploration(context, mode):
    with pytest.raises(ValueError, match="return_profile"):
        if mode == "garage":
            context.launch_configurations["return_profile"] = "detour"
            prepare(context)
        else:
            before_nodes(context, replay() if mode == "replay" else simulation(mode), return_profile="detour")


@pytest.mark.parametrize("options", [dict(return_profile="probe"), dict(return_profile="sensor"),
                                    dict(prefix_profile="detour"), dict(return_profile="detour", goal="0,0,0")])
def test_no_hidden_exploration_prefix(context, options):
    with pytest.raises((RuntimeError, ValueError), match="return_profile|prefix_profile|return_after_s"):
        before_nodes(context, simulation("exploration"), return_after_s="30", **options)
