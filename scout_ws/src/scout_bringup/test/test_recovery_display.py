"""The archive display consumes real CDR only and cannot fill missing historical data."""
from pathlib import Path
from math import dist
import json
import sys
import pytest

WORK = Path(__file__).resolve().parents[3]
HERE = WORK/"evidence/sim/indoor_door_recovery01"
pytestmark = pytest.mark.skipif(not (HERE/"location.json").is_file(), reason="Requires local recovery01")


@pytest.fixture(scope="module")
def archive():
    if not Path(json.loads((HERE/"location.json").read_bytes())["archive"]).is_dir():
        pytest.skip("Original CDR recordings are not mounted")
    sys.path.insert(0, str(WORK/"tools"))
    try:
        import recovery_display_archive as source
        import check_mission_display as display
        bounds = source.context()
        yield source, display, bounds, list(source.frames(bounds, display.check_topic_sample))
    finally:
        sys.path.remove(str(WORK/"tools"))


def test_archived_route_never_interpolates_through_holes(archive):
    source, display, bounds, samples = archive
    panel = display.ArchiveDisplay(False, False, bounds, False, True)
    texts = {}
    for i, row, transforms, data in samples:
        lines = panel.lines(row)
        if not transforms:
            assert not lines and not data
            continue
        assert "global_path" not in data and "roadmap" not in data and "points" not in data
        assert len(data["trajectory"].poses) == i-754+1
        assert data["ht"].header == data["odom"].header == data["path"].header
        assert data["ht"].header.frame_id == "map"
        assert len(data["path"].poses) == {776:23, 798:69, 805:67, 900:46, 1027:29, 1055:23, 1097:0}[i]
        texts[i] = "\n".join(lines)
        if data["path"].poses:
            a, b = data["path"].poses[0].pose.position, data["trajectory"].poses[-1].pose.position
            assert dist((a.x, a.y), (b.x, b.y)) < 1.e-7
    assert set(texts) == set(source.KEYS)
    assert "计划首动作  前进" in texts[776] and "上步实测  倒车" in texts[776]
    assert "已退 0.88 m" in texts[798] and "计划首动作  左转" in texts[798]
    assert "上步实测  前进" in texts[805] and "绕行中" in texts[805]
    assert "已退 1.12 m" in texts[1055] and "上步实测  倒车" in texts[1055]
    assert "直距 2.38 m" in texts[1097] and "局部路径为空" in texts[1097]


def test_unsupported_observations_cannot_be_selected(archive):
    source, display, bounds, _ = archive
    for i in (349, 351, 553, 1098):
        with pytest.raises(ValueError, match="verified recovery frame"):
            list(source.frames(bounds, display.check_topic_sample, i))
    frames = list(source.frames(bounds, display.check_topic_sample, 798))
    assert [(i, bool(tf)) for i, _, tf, _ in frames] == [(797, False), (798, True)]
    config = source.visual_config(bounds)["Visualization Manager"]
    enabled = {d.get("Topic", {}).get("Value") for d in config["Displays"] if d.get("Enabled")}
    assert "/scout/door_audit" in enabled and "/scout/path" in enabled
    assert not enabled.intersection({"/scout/global_path", "/scout/selected_leg", "/scout/roadmap"})
    assert not any(t["Class"].endswith(("SetGoal","SetInitialPose","PublishPoint")) for t in config["Tools"])
