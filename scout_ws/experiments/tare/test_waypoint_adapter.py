"""Offline regression against the two unmodified TARE recordings and real Scout packets."""
from contextlib import closing
from math import atan2, cos, sin
import json
import numpy as np
import pytest
from adapter_summary import stable
from offline_waypoints import EVIDENCE, HT, RAW, advance, bag, replay, summarize
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine
from waypoint_adapter import GROUP_TOPICS, WaypointAdapter


def require_recording(label, frames, *, inputs=False):
    """Check the files used by this case. Corrupt recordings still fail in the readers."""
    folder = EVIDENCE / label
    paths = [folder / "observations.jsonl"]
    if inputs:
        paths.append(folder / "inputs.json")
    paths.extend(HT / f"frame_{i:04d}.npz" for i in range(1, frames + 1))
    for path in paths:
        if not path.exists():
            pytest.skip(f"Requires recorded TARE/HT fixture {path.parent.name}/{path.name}")
    if not RAW.exists() or (RAW.is_dir() and not any(RAW.glob("*.db3"))):
        pytest.skip("Requires the original September SQLite recording")


def log(label):
    with (EVIDENCE / label / "observations.jsonl").open() as lines:
        return [json.loads(line) for line in lines]


@pytest.mark.parametrize("label", ["upstream15", "real15"])
def test_recorded_and_no_more_tare(label):
    require_recording(label, 21, inputs=True)
    events = stable(list(replay(label)))
    summary = summarize(events)
    rows = {e["frame"]: e for e in events if e["event"] == "map"}
    hints = {e["source_frame"]: e for e in events if e["event"] == "latched"}
    actual = log(label)
    inputs = [e for e in actual if e["topic"] == "input"]
    assert list(rows) == list(range(1, 22))
    assert len(inputs) == 15 and list(hints) == [5, 10, 15]
    assert events[0]["event"] == "excluded_initialization"
    assert events[0]["sensor_xyz"] == actual[0]["xyz"]
    assert summary["motion_issued"] is False
    assert summary["recorded"]["planning_status"] == {"unsafe_ingress": 10}
    assert summary["no_more_tare"]["planning_status"] == {"unsafe_ingress": 5}
    assert [rows[i]["measured_cells"] for i in (15, 20, 21)] == [19227, 24101, 26105]
    assert rows[6]["ingress_why"] == ["unknown", [-14, -6], -1.]
    for i, row in rows.items():
        if i <= 15:
            assert row["scope"] == "recorded"
            for k in ("raw_sha256", "registered_sha256", "stamp_ns", "bracket_ns"):
                assert row[k] == inputs[i-1][k]
        else:
            assert row["scope"] == "no_more_tare"
        assert row["transform_error"] <= 1.e-12
        assert row["prior_cells"] == 0 and not row["executed"] and row["stop_required"]
        assert row["path"] == [] and not row["ingress"] and row["ingress_why"][0] == "unknown"
        if i <= 5 or i == 21:
            assert row["outcome"] == "waiting" and row["navigation"] is None
            assert row["source_frame"] is None and row["goal"] is None
            assert row["action"] == ("expired_wait" if i == 21 else "wait_for_computed_hint")
            assert row["expired_source"] == (15 if i == 21 else None)
            continue
        n = ((i-1)//5)*5
        nav = row["navigation"]
        assert row["source_frame"] == n and row["outcome"] == "rejected"
        assert row["action"] == ("plan_new_hint" if i == n+1 else "retry_after_rejection")
        assert row["goal"] == hints[n]["goal"] == nav["requested_goal"]
        assert nav["stamp_ns"] == row["stamp_ns"] and nav["version"] == i
        assert nav["measured_pose"][:3] == row["body_xyyaw"]
        assert not nav["ok"] and not nav["revalidated"] and nav["path_poses"] == 0
        assert nav["status"] == "unsafe_ingress" and nav["stats"]["searches"] == 0
        assert nav["execution"] == "idle" and not nav["word"]
    for n, hint in hints.items():
        group = [e for e in actual if e["topic"] in GROUP_TOPICS and e["prefix_frames"] == n]
        point, = [e for e in group if e["topic"] == "way_point"]
        assert len(group) == 6 and hint["complete_s"] == group[-1]["elapsed_s"]
        assert hint["sensor_xyz"] == point["xyz"] and hint["received_s"] == point["elapsed_s"]
        assert hint["source_ns"] == rows[n]["stamp_ns"] != hint["published_wall_ns"]
        assert hint["source_pose"] == rows[n]["body_xyyaw"]
        assert (hint["valid_from"], hint["valid_through"]) == (n+1, n+5)
        x, y, yaw = hint["goal"]
        dx, dy, _ = hint["mount_xyz"]
        a, b, _ = rows[n]["lidar_xyz"]
        px, py, _ = point["xyz"]
        assert yaw == pytest.approx(atan2(py-b, px-a), abs=1.e-12)
        assert (x + cos(yaw)*dx - sin(yaw)*dy,
                y + sin(yaw)*dx + cos(yaw)*dy) == pytest.approx((px, py), abs=1.e-12)
    assert hints[5]["goal"] == pytest.approx((3.276106308, -.925003774, -.321750554), abs=1.e-8)
    if label == "upstream15":
        prefix = stable(list(replay(label, include_tail=False)))
        assert prefix == events[:events.index(hints[15])+1]
        assert "no_more_tare" not in summarize(prefix)


@pytest.mark.parametrize("fault", ["incomplete", "duplicate", "future", "stale_input"])
def test_recorded_stream_fails_closed(fault):
    require_recording("upstream15", 6 if fault == "stale_input" else 5)
    raw = log("upstream15")
    adapter = WaypointAdapter(Engine())
    adapter.receive(raw[0])
    inputs = [e for e in raw if e["topic"] == "input"]
    outputs = [e for e in raw if e["topic"] in GROUP_TOPICS and e["prefix_frames"] == 5]
    with closing(bag.frames(RAW)) as stream:
        for observation in inputs[:5]:
            assert advance(adapter, stream, observation)["navigation"] is None
        mission, graph = adapter.engine.mission, adapter.engine.graph
        for event in outputs[:-1]:
            assert adapter.receive(event) is None and adapter.hint is None
        if fault == "incomplete":
            with pytest.raises(ValueError, match="before completion"):
                advance(adapter, stream, inputs[5])
        else:
            assert adapter.receive(outputs[-1])["source_frame"] == 5
            assert adapter.hint is not None
            if fault == "duplicate":
                with pytest.raises(ValueError, match="completed group"):
                    adapter.receive(outputs[-1])
            elif fault == "future":
                next_group = next(e for e in raw if e["topic"] in GROUP_TOPICS and e["prefix_frames"] == 10)
                with pytest.raises(ValueError, match="future output"):
                    adapter.receive(next_group)
            else:
                assert advance(adapter, stream, inputs[5])["outcome"] == "rejected"
                path = HT / "frame_0006.npz"
                packet, pose = load_packet(path)
                with np.load(path, allow_pickle=False) as src, pytest.raises(ValueError, match="duplicate HT"):
                    adapter.ingest(packet, pose, src["base"], src["lidar"])
        assert adapter.engine.mission is mission and adapter.engine.graph is graph
        assert adapter.fault and adapter.hint is None and not adapter.pending
        assert not adapter.engine.path and not adapter.engine.word and not adapter.engine.goal
        assert adapter.engine.target is None and adapter.engine.result is None
        with pytest.raises(ValueError, match="invalidated stream"):
            adapter.receive(outputs[-1])


def test_no_prior_or_automatic_substitute():
    for engine in (Engine(sim_prior=True), Engine(goal="auto"), Engine(mode="exploration")):
        with pytest.raises(ValueError, match="fresh empty navigation"):
            WaypointAdapter(engine)
