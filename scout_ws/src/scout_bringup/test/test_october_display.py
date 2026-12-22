"""Test the sealed October scene without starting DDS, RViz or GPU inference."""
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture(scope="module")
def review():
    if not (ROOT/"evidence/perception/october_resume.bPRqj6uf/oct86_visual_manifest.json").is_file():
        pytest.skip("Local October review files are not mounted")
    sys.path.insert(0, str(ROOT/"tools"))
    try:
        import october_display_archive as source
        import check_mission_display as display
        if not source.ARCHIVE.is_dir():
            pytest.skip("The original October CDR recording is not mounted")
        yield source, display, list(source.frames(display.check_topic_sample))
    finally:
        sys.path.pop(0)


def test_october_authorized_and_withdrawn_paths(review):
    from scout_bringup.mission_display import selected_leg
    source, display, frames = review
    panel = display.ArchiveDisplay(True, False, None, False, october=True)
    seen = {}
    for i,row,transforms,data in frames:
        text = "\n".join(panel.lines(row))
        if not transforms:
            assert not data
            continue
        assert "十月实录" in text and "无控制" in text and f"v{i} " in text
        assert {t.child_frame_id for t in transforms} == {"rslidar","base_footprint"}
        assert all(t.header == data["odom"].header for t in transforms)
        assert data["points"].header.frame_id == "rslidar"
        assert data["points"].header.stamp == data["ht"].header.stamp
        assert "roadmap" not in data and "observed" not in data
        assert len(data["trajectory"].poses) == i
        assert len(data["path"].poses) == {20:47,21:31,22:34,23:0}[i]
        assert len(data["global_path"].poses) == (0 if i == 23 else 2)
        assert any(m.action == m.ADD for m in selected_leg(data["global_path"]).markers) == row["ok"]
        assert all(m.header == data["ht"].header for m in data["route_checks"].markers)
        seen[i] = text
    assert tuple(seen) == source.KEYS
    assert "撤销 1 条边" in seen[23] and "无硬障标记" in seen[23] and "质量检查否决" in seen[23]


def test_october_new_support_does_not_reinstate_the_plan(review):
    source, display, _ = review
    selected = [(i,row,data) for i,row,tf,data in source.frames(display.check_topic_sample,26) if tf]
    (i,row,data), = selected
    assert i == 26 and not row["ok"] and not data["path"].poses and not data["global_path"].poses
    assert source.flag(display.decode_grid(data["ht"]),i)["fresh"]
    vis = source.visual_config()["Visualization Manager"]
    enabled = {d.get("Topic",{}).get("Value") for d in vis["Displays"] if d.get("Enabled")}
    assert {"/scout/route_checks","/scout/points","/scout/path","/scout/global_path"} <= enabled
    assert not enabled.intersection({"/scout/roadmap","/scout/observed","/scout/untraversed"})
    assert not any(t["Class"].endswith(("SetGoal","SetInitialPose","PublishPoint")) for t in vis["Tools"])
    with pytest.raises(ValueError, match="verified October"):
        list(source.frames(display.check_topic_sample,198))
