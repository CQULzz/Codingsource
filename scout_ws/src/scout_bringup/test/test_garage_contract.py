"""Offline checks for Garage presentation and the public launch boundary."""
from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch_ros.actions import Node
import pytest

from scout_bringup.garage import garage, garage_view


def resolve(**params):
    context = LaunchContext()
    context.launch_configurations.update(params)
    for action in garage().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        else:
            assert isinstance(action, OpaqueFunction)
            return context, action.execute(context)
    raise AssertionError("missing launch adapter")


def test_xyz_rendering_and_plan_projection():
    visual = garage_view()["Visualization Manager"]
    layers = {x.get("Topic", {}).get("Value"): x for x in visual["Displays"]}
    assert "/scout/trajectory" not in layers
    assert layers["/scout/garage/trajectory"]["Offset"]["Z"] == 0
    for topic in ("/scout/garage/trajectory", "/scout/garage/vehicle"):
        assert layers[topic]["Enabled"]
        assert layers[topic]["Topic"]["Durability Policy"] == "Transient Local"
        assert layers[topic]["Topic"]["Depth"] == 1
    for topic in ("/scout/roadmap", "/scout/path", "/scout/global_path", "/scout/goal"):
        assert layers[topic]["Name"].endswith("(XY)")
    assert visual["Views"]["Current"]["Target Frame"] == "map"
    assert visual["Views"]["Current"]["Focal Point"]["Z"] == pytest.approx(3.1)
    assert {x["Name"] for x in visual["Views"]["Saved"]} >= {"Garage overhead", "Slope profile"}


@pytest.mark.parametrize("params", [{"domain_id": "77"}, {"domain_id": "85"}, {"use_sim_time": "false"}])
def test_garage_rejects_other_sessions(params):
    with pytest.raises(ValueError, match="Garage requires local domain"):
        resolve(**params)


def test_garage_rejects_discovery_overrides(monkeypatch):
    monkeypatch.setenv("ROS_DISCOVERY_SERVER", "example.invalid:11811")
    with pytest.raises(ValueError, match="clean local discovery"):
        resolve()


@pytest.mark.parametrize("visual", ["true", "false"])
def test_garage_has_one_adapter_and_no_other_control_process(monkeypatch, tmp_path, visual):
    # Only the wrapper is prepared. No child launch, DDS participant or binary
    # runs in this test. Point to the real source tree and its installed plugin.
    from scout_bringup.garage import source_directory
    monkeypatch.delenv("ROS_DISCOVERY_SERVER", raising=False)
    monkeypatch.delenv("CYCLONEDDS_URI", raising=False)
    try:
        directory = source_directory()
    except FileNotFoundError:
        pytest.skip("separate Garage adapter unavailable")
    if not (directory / ".build/libgarage_aede.so").is_file():
        pytest.skip("separate Garage plugin has not been built")
    context, actions = resolve(rviz=visual, sim_record_dir=str(tmp_path / "new"))
    assert context.launch_configurations["hold"] == visual
    assert context.launch_configurations["goal"] == "0.0,3.6,1.5707963267948966"
    assert context.launch_configurations["domain_id"] == "79"
    assert sum(isinstance(x, IncludeLaunchDescription) for x in actions) == 1
    assert sum(isinstance(x, Node) for x in actions) == (2 if visual == "true" else 0)
    assert isinstance(actions[0], SetEnvironmentVariable)
    assert not (tmp_path / "new").exists()


@pytest.mark.parametrize("grade", ["down", "up"])
@pytest.mark.parametrize("prefix", ["progress", "probe"])
def test_registered_grade_arguments_and_view(grade, prefix, tmp_path):
    import json
    from pathlib import Path
    from launch.utilities import perform_substitutions
    from scout_bringup.garage import source_directory
    case = Path(__file__).resolve().parents[3]/"evidence/garage/probe_protocol_01"/f"{grade}_{prefix}.json"
    if not case.exists() or not (source_directory()/".build/libgarage_aede.so").is_file():
        pytest.skip("Needs the recorded Garage protocol and local adapter")
    original = json.loads(case.read_text())["arguments"]
    context, actions = resolve(grade=grade, prefix_profile=prefix, direction_audit="true",
                               rviz="false", sim_record_dir=str(tmp_path/"unopened"))
    child, = (a for a in actions if isinstance(a, IncludeLaunchDescription))
    passed = {k: perform_substitutions(context, v) if not isinstance(v, str) else v
              for k, v in child.launch_arguments}
    for k, v in original.items():
        if k in passed:
            assert passed[k] == v, k
    assert {k: passed[k] for k in ("spawn_xyz", "spawn_yaw", "goal", "max_frames", "prefix_profile")} == {
        k: original[k] for k in ("spawn_xyz", "spawn_yaw", "goal", "max_frames", "prefix_profile")}
    assert not (tmp_path/"unopened").exists()
    view = garage_view(grade)["Visualization Manager"]
    card = view["Views"]["Current"]
    sign = 1 if grade == "down" else -1
    assert card["Focal Point"]["Y"] == sign*5 and card["Distance"] == 14.
    top, = (v for v in view["Views"]["Saved"] if v["Name"] == "Garage overhead")
    assert top["Y"] == sign*5 and top["Scale"] == 46
    headings, = (d["Displays"] for d in view["Displays"] if d["Name"] == "HT headings")
    assert [h["Color Layer"] for h in headings if h["Enabled"]] == ["s2" if sign > 0 else "s6"]


@pytest.mark.parametrize("params", [
    {"grade": "up", "mode": "exploration"}, {"grade": "down", "spawn": "flat"},
    {"grade": "up", "goal": "0,10,0"}, {"grade": "up", "max_frames": "160"},
    {"grade": "none", "direction_audit": "true"},
    {"grade": "up", "direction_audit": "true", "sim_record_dir": ""},
])
def test_no_partial_grade_presets(params):
    with pytest.raises(ValueError, match="registered|direction_audit"):
        resolve(**params)


@pytest.mark.parametrize("visual", ["true", "false"])
def test_turn_uses_one_goal_on_the_recorded_grade(visual, tmp_path):
    from launch.utilities import perform_substitutions
    from scout_bringup.garage import source_directory
    if not (source_directory()/".build/libgarage_aede.so").is_file():
        pytest.skip("Needs the separate Garage adapter")
    ctx, jobs = resolve(grade="turn", rviz=visual, sim_record_dir=str(tmp_path/"unopened"))
    child, = (a for a in jobs if isinstance(a, IncludeLaunchDescription))
    args = {k: perform_substitutions(ctx, v) if not isinstance(v, str) else v
            for k, v in child.launch_arguments}
    assert args == dict(mode="navigation", weights=ctx.launch_configurations["weights"],
                        spawn="slope", spawn_xyz="40,39,3.17",
                        spawn_yaw="1.5707963267948966", goal="3.2,2.4,0", max_frames="320",
                        policy="pair", prefix_profile="probe", direction_audit="false",
                        sim_record_dir=str(tmp_path/"unopened"), show_vehicle=visual, hold=visual)
    assert ctx.launch_configurations["sigterm_timeout"] == "20"
    view = garage_view("turn")["Visualization Manager"]
    assert view["Views"]["Current"]["Focal Point"] == {"X": 1.6, "Y": 1.2, "Z": 3.05}
    top, = (v for v in view["Views"]["Saved"] if v["Name"] == "Garage overhead")
    assert (top["X"], top["Y"]) == (1.6, 1.2)
    layers, = (d["Displays"] for d in view["Displays"] if d["Name"] == "HT headings")
    assert [h["Color Layer"] for h in layers if h["Enabled"]] == ["s0"]
    assert not (tmp_path/"unopened").exists()


@pytest.mark.parametrize("params", [
    {"spawn": "upper"}, {"prefix_profile": "progress"}, {"mode": "exploration"},
    {"direction_audit": "true"}, {"goal": "0,10,0"}, {"max_frames": "160"},
])
def test_turn_cannot_silently_change_registered_inputs(params):
    with pytest.raises(ValueError, match="registered|direction_audit"):
        resolve(grade="turn", **params)
