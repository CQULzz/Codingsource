"""Check actual publisher construction and launch forwarding without DDS, CUDA or Gazebo."""
from pathlib import Path
import runpy
import sys
from types import ModuleType, SimpleNamespace

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchContext
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
import pytest
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy


def assert_history(qos, depth):
    assert qos.history == HistoryPolicy.KEEP_LAST
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.depth == depth


@pytest.mark.parametrize("source", ["bag", "sim"])
@pytest.mark.parametrize("sync", [True, False])
def test_only_synchronised_ht_keeps_eight_maps(monkeypatch, source, sync):
    from scout_perception import node

    class BeforeGpu(Exception):
        pass

    publishers = {}
    params = {"source": source, "sync_nav": sync}
    monkeypatch.setattr(Node, "__init__", lambda *a, **kw: None)
    monkeypatch.setattr(node.recording, "validate", lambda _, path: path)

    class Inspect(node.Perception):
        def declare_parameter(self, name, default):
            return SimpleNamespace(value=params.get(name, default))

        def create_publisher(self, kind, topic, qos):
            publishers[topic] = qos
            if topic == "/scout/elevation":
                raise BeforeGpu

    with pytest.raises(BeforeGpu):
        Inspect()
    assert_history(publishers["/scout/ht"], 8 if sync else 1)
    assert_history(publishers["/scout/elevation"], 1)


@pytest.mark.parametrize("sync", [True, False])
def test_cloud_history_does_not_change_control_qos(monkeypatch, sync):
    try:
        script = Path(get_package_prefix("scout_sim")) / "lib/scout_sim/execute_path.py"
    except PackageNotFoundError:
        script = Path(__file__).resolve().parents[2] / "scout_sim/scripts/execute_path.py"
    # No service call is made. Replay-only systems omit the Gazebo message SDK.
    srv = ModuleType("gazebo_msgs.srv")
    srv.GetEntityState = object
    monkeypatch.setitem(sys.modules, "gazebo_msgs.srv", srv)
    cls = runpy.run_path(str(script))["Execution"]
    monkeypatch.setitem(cls.__init__.__globals__, "TransformBroadcaster", lambda _: None)
    monkeypatch.setenv("SCOUT_SCENE", "indoor")
    monkeypatch.delenv("SCOUT_SIM_TRACE_DIR", raising=False)
    monkeypatch.setattr(Node, "__init__", lambda *a, **kw: None)
    pubs, subs = {}, {}

    class Inspect(cls):
        def declare_parameter(self, name, default):
            return SimpleNamespace(value=sync if name == "sync_nav" else default)

        def create_publisher(self, kind, topic, qos):
            pubs[topic] = qos

        def create_client(self, kind, name):
            pass

        def create_subscription(self, kind, topic, callback, qos):
            subs[topic] = qos

    Inspect("/test")
    assert_history(pubs["/scout/points"], 8 if sync else 1)
    for qos in (pubs["/scout/odom"], pubs["/scout/execution_status"], subs["/scout/path"]):
        assert_history(qos, 1)
    assert ("/scout/navigation_status" in subs) == sync
    if sync:
        assert_history(subs["/scout/navigation_status"], 1)


def test_simulation_forwards_sync_to_both_children(monkeypatch):
    from scout_bringup import launch_system
    original = launch_system.get_package_share_directory

    def package_share(package):
        if package == "scout_sim":
            return str(Path(__file__).resolve().parents[2] / package)
        return original(package)

    monkeypatch.setattr(launch_system, "get_package_share_directory", package_share)
    ctx = LaunchContext()
    ctx.launch_configurations.update(weights="/test/model", variance_profile="cmu", terrain_profile="flat")
    perception, simulator = launch_system.sim_source(ctx)
    assert dict(simulator.launch_arguments)["sim_sync_nav"] == "true"
    actions = perception.execute(ctx)
    for action in actions[:-1]:
        action.execute(ctx)
    for item in actions[-1].entities:
        if isinstance(item, LaunchNode):
            params, = evaluate_parameters(ctx, item._Node__parameters)
            assert params["source"] == "sim" and params["sync_nav"] is True
            assert params["weights"] == "/test/model"
            return
        item.execute(ctx)
    pytest.fail("Missing perception launch node")
