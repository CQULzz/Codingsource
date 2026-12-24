"""Expand the real launch descriptions without starting a process or a DDS participant."""
import os
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml

from scout_bringup.launch_system import bag_source, replay
from scout_perception.recording import OCTOBER_BAG


@pytest.fixture
def context(monkeypatch, tmp_path):
    monkeypatch.setattr(os, "environ", os.environ.copy())
    monkeypatch.setenv("SCOUT_CACHE_DIR", str(tmp_path/"cache"))
    monkeypatch.delenv("ROS_DISCOVERY_SERVER", raising=False)
    ctx = LaunchContext()
    return ctx


def configure(context, **args):
    context.launch_configurations.update(args)
    launch = replay()
    for job in launch.entities:
        if isinstance(job, Node):
            return job
        assert isinstance(job, (DeclareLaunchArgument, OpaqueFunction))
        for action in job.execute(context) or []:
            assert not isinstance(action, Node)
            action.execute(context)
    raise AssertionError("Missing planner")


def parameters(context, node):
    node._perform_substitutions(context)
    filename, = [perform_substitutions(context, arg) for arg in node.cmd
                 if any("launch_params_" in str(getattr(v, "text", "")) for v in arg)]
    return next(iter(yaml.safe_load(Path(filename).read_bytes()).values()))["ros__parameters"]


def sensor_parameters(context):
    include, = bag_source(context)
    for action in include.execute(context):
        if isinstance(action, Node):
            pytest.fail("Expected the included launch description")
        if hasattr(action,"entities"):
            jobs = action.entities
            break
        action.execute(context)
    for job in jobs:
        if isinstance(job,Node):
            break
        job.execute(context)
    assert job.node_package == "scout_perception"
    return parameters(context,job)


@pytest.mark.parametrize("args, goal, limit, first_pause", [
    ({}, "0.08,4.36,1.5707963267948966", 48, 0),
    ({"recording":"october"}, "auto", 22, 0),
    ({"recording":"october","overlap_replay":"true"}, "auto", 22, 0),
    ({"recording":"october","goal":"manual","max_frames":"0"}, "", 0, 0),
    ({"recording":"october","goal":"0.5,-2,0","step":"true","step_from":"22","max_frames":"23"},
     "0.5,-2,0", 23, 22),
    ({"recording":"september","step":"true","max_frames":"0"}, "0.08,4.36,1.5707963267948966", 0, 0),
])
def test_calibrated_replay_options(context, tmp_path, args, goal, limit, first_pause):
    planner = configure(context, **args)
    values = context.launch_configurations
    recording = args.get("recording","september")
    assert values["recording"] == recording
    assert Path(values["bag"]).name == (OCTOBER_BAG.name if recording == "october" else "rosbag2_2026_09_01-16_40_20")
    assert values["hold"] == values["sync_nav"] == values["rviz"] == "true"
    assert context.environment["ROS_DOMAIN_ID"] == "85"
    nav = parameters(context,planner)
    assert nav["default_goal"] == goal and nav["goal_topic"] == "/goal_pose"
    assert nav["sim_prior"] is False and nav["mode"] == "navigation"
    assert nav["update_profile"] == "full" and nav["search_profile"] == "baseline"
    # Only expand argument passing here. The reader checks the actual original database separately.
    bag = tmp_path/Path(values["bag"]).name
    bag.mkdir()
    (bag/"metadata.yaml").touch()
    weights = tmp_path/"weights"
    weights.touch()
    values.update(bag=str(bag),weights=str(weights))
    sensor = sensor_parameters(context)
    assert sensor["source"] == "bag" and sensor["recording"] == recording
    assert sensor["bag"] == str(bag) and sensor["weights"] == str(weights)
    assert sensor["max_frames"] == limit and sensor["step_from"] == first_pause
    assert sensor["overlap_replay"] == (args.get("overlap_replay") == "true")
    assert sensor["step"] == (args.get("step") == "true")
    assert sensor["sync_nav"] and sensor["hold"] and sensor["use_sim_time"]
    assert sensor["variance_profile"] == "auto" and sensor["terrain_profile"] == "flat"


@pytest.mark.parametrize("args", [
    {"recording":"october","bag":"/tmp/wrong_bag"},
    {"bag":str(OCTOBER_BAG)},
    {"recording":"october","step_from":"22"},
    {"recording":"october","step":"true","step_from":"22"},
    {"max_frames":"-1"},
    {"overlap_replay":"true", "sync_nav":"false"},
    {"overlap_replay":"true", "step":"true"},
    {"overlap_replay":"true", "step_from":"1"},
])
def test_mismatch_or_invalid_step_rejected_before_any_node(context, args):
    with pytest.raises(ValueError):
        configure(context, **args)


def front_end(monkeypatch, params):
    """Run the node's own parameter handling, stopping before the first publisher and GPU import."""
    from types import SimpleNamespace
    from scout_perception import node

    class BeforePublisher(Exception):
        pass

    class ReadOnly(node.Perception):
        def declare_parameter(self, key, default):
            return SimpleNamespace(value=params.get(key,default))

        def create_publisher(self, *args, **kwargs):
            raise BeforePublisher

        def get_logger(self):
            return SimpleNamespace(info=lambda *_: None)

    monkeypatch.setattr(node.Node, "__init__", lambda *args, **kwargs: None)
    instance = ReadOnly.__new__(ReadOnly)
    with pytest.raises(BeforePublisher):
        instance.__init__()
    return instance


def test_simulation_needs_no_real_bag(monkeypatch, tmp_path):
    from scout_perception import recording
    def forbidden(*args):
        pytest.fail("Simulation must not load a bag or validate its existence")
    monkeypatch.setattr(recording,"validate",forbidden)
    params = dict(source="sim",bag=str(tmp_path/"no-database"))
    assert front_end(monkeypatch,params).source == "sim"
    with pytest.raises(ValueError):
        front_end(monkeypatch,dict(params,recording="october"))


@pytest.mark.parametrize("overrides", [
    {"source": "sim"}, {"sync_nav": False}, {"step": True}, {"step_from": 5},
])
def test_invalid_overlap_fails_before_gpu_or_dds(monkeypatch, overrides):
    from scout_perception import recording
    monkeypatch.setattr(recording, "validate", lambda name, path: str(path))
    params = dict(overlap_replay=True, sync_nav=True)
    params.update(overrides)
    with pytest.raises(ValueError, match="overlap_replay"):
        front_end(monkeypatch, params)


def test_actual_october_reader_and_pause_through_replay_method(context, monkeypatch):
    """Read real scans via Perception.replay, with no DDS, model, planner or artificial sensor data."""
    from types import SimpleNamespace
    from hashlib import sha256
    from scout_perception import node
    if not OCTOBER_BAG.is_dir():
        pytest.skip("Original October recording is not mounted")
    configure(context, recording="october",step="true",step_from="22",max_frames="23")
    params = sensor_parameters(context)
    assert params["recording"] == "october" and params["bag"] == str(OCTOBER_BAG)
    reader = front_end(monkeypatch,params)
    assert reader.recording_name == "october" and Path(reader.bag_path) == OCTOBER_BAG
    assert reader.limit == 23 and reader.step and reader.step_from == 22 and reader.sync_nav
    # Service and ACK transport are outside this test. Only exercise the real input iterator and pause logic.
    reader.sync_nav = False
    reader.rate = 1.e9
    seen,pauses = [],[]
    def inspect(scan,base,lidar):
        seen.append((node.bag.time_ns(scan),sha256(scan.data).hexdigest()))
        reader.count += 1
    def poll(instance,timeout_sec):
        assert instance is reader
        if reader.waiting_step:
            pauses.append(reader.count)
            assert reader.advance(None,SimpleNamespace()).success
    reader.process = inspect
    monkeypatch.setattr(node.rclpy,"ok",lambda:True)
    monkeypatch.setattr(node.rclpy,"spin_once",poll)
    reader.replay()
    assert len(seen) == 23 and pauses == [22]
    assert seen[0][0] == 1793178052064368963 and seen[-1][0] == 1793178054265350819
    assert seen[-1][1] == "10973d1b4fff606be9608ff783165543564acac42e837f2e9fd64cc0ce2257cb"
