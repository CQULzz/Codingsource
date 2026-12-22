"""Real CDR fixtures only. Run as a script for the compact reproducibility record."""
import json
from pathlib import Path
from zipfile import ZipFile

import pytest

from tunnel_observations import (HT, ODOM, TICK, audit_observations, check_odom, digest,
                                 index_frames, measured, payload, unique)

SIM = Path(__file__).resolve().parents[3]/"evidence/sim"
FROZEN = SIM/"pair87_capture/frozen87/observations.json"
PROBE = SIM/"indoor_door_probe01/rejection_cdr.json"
DETOUR = SIM/"indoor_door_detour01/rejection_cdr.json"


def inputs(path):
    if not path.is_file() or not path.with_suffix(".zip").is_file():
        pytest.skip("requires sealed observation archive "+str(path))
    with (path.parent/"trajectory.jsonl").open() as f:
        return [json.loads(row, object_pairs_hook=unique) for row in f]


def compare(path):
    track = inputs(path)
    result = audit_observations(path, path.with_suffix(".zip"), track, intervals=len(track)-1)
    with (path.parent/"audit.jsonl").open() as f:
        nav = [row["result"] for row in map(json.loads, f) if row["topic"] == "navigation_status"]
    versions = {x["version"]: x for x in nav}
    assert len(nav) == len(versions)
    missing = []
    for i, count in enumerate(result["cell_counts"], 1):
        if i not in versions:
            missing.append(i)
            continue
        status = versions[i]
        assert status["stamp_ns"] == i*TICK and status["measured_cells"] == count
        assert abs(status["measured_m2"] - count/625) < 1.e-7
    result.update(run=path.parent.name, trajectory_sha256=digest(path.parent/"trajectory.jsonl"),
                  audit_sha256=digest(path.parent/"audit.jsonl"), missing_passive_status=missing,
                  passive_matches=result["paired_count"]-len(missing))
    return result


def check_frozen():
    r = compare(FROZEN)
    assert r["paired_count"] == r["passive_matches"] == 87
    assert not r["complete"] and r["right_censored"] and r["missing_cdr_versions"] == [88]
    assert r["cell_counts"][0] == 2382 and r["cell_counts"][-1] == 22289
    return r


def check_probe():
    r = compare(PROBE)
    assert r["paired_count"] == r["passive_matches"] == r["compared_embedded_status"] == 946
    assert not r["complete"] and r["right_censored"] and r["first_missing_version"] == 947
    assert r["rejected_versions_with_embedded_status"] == list(range(939, 947))
    assert r["cell_counts"][-8:] == [59268, 59269, 59269, 59269, 59269, 59270, 59270, 59270]
    return r


def check_detour():
    r = compare(DETOUR)
    assert r["paired_count"] == 470 and r["passive_matches"] == 469
    assert not r["complete"] and r["missing_passive_status"] == [470]
    assert r["missing_cdr_versions"] == list(range(471, 484))
    return r


def test_frozen_missing_terminal():
    check_frozen()


def test_probe_refusal_measurements():
    check_probe()


def test_missing_passive_status_does_not_invent_a_cdr_gap():
    check_detour()


def test_exact_observation_horizon_on_recorded_prefix_only():
    # Only the observation API is under test. This slice lacks a terminal
    # execution receipt and is never a completed exploration trial.
    track = inputs(FROZEN)
    r = audit_observations(FROZEN, FROZEN.with_suffix(".zip"), track[:87], intervals=86)
    assert r["complete"] and r["observed_intervals"] == 86 and not r["right_censored"]
    assert r["first_missing_version"] is None and r["paired_count"] == len(r["cell_counts"]) == 87
    over = audit_observations(FROZEN, FROZEN.with_suffix(".zip"), track, intervals=86)
    assert not over["complete"] and over["overrun_entities"] == 1
    json.dumps(r, allow_nan=False)


@pytest.mark.parametrize("field", ["source_version", "stamp_ns", "nav_ack_ns"])
def test_bad_entity_sequence(field):
    track = inputs(FROZEN)
    track[12][field] += 1
    with pytest.raises(ValueError, match="mismatch"):
        audit_observations(FROZEN, FROZEN.with_suffix(".zip"), track)


def test_mismatched_real_pose_and_cdr_stamp():
    track = inputs(FROZEN)
    pair = json.loads(FROZEN.read_bytes())["frames"][str(TICK)]
    with ZipFile(FROZEN.with_suffix(".zip")) as z:
        with pytest.raises(ValueError, match="odometry disagrees"):
            check_odom(payload(z, pair[ODOM]), TICK, track[1])
        with pytest.raises(ValueError, match="stamp/frame"):
            measured(payload(z, pair[HT]), 2*TICK)


def test_wrong_archive_and_packet_digest():
    track = inputs(FROZEN)
    with pytest.raises(ValueError, match="archive digest"):
        audit_observations(FROZEN, FROZEN.parent/"trajectory.jsonl", track)
    pair = json.loads(FROZEN.read_bytes())["frames"][str(TICK)]
    with ZipFile(FROZEN.with_suffix(".zip")) as z:
        for name in (ODOM, HT):
            with pytest.raises(ValueError, match="CDR digest"):
                payload(z, dict(pair[name], sha256="0"*64))


def test_gap_is_not_closed_by_later_real_pairs():
    track = inputs(FROZEN)
    index = json.loads(FROZEN.read_bytes())
    del index["frames"][str(5*TICK)]
    index.update(count=4, total_pairs=86)
    frames, _, prefix = index_frames(index, len(track))
    assert prefix == 4 and len(frames) == 86 and 6 in frames
    with pytest.raises(ValueError, match="prefix/total"):
        index_frames(dict(index, count=86), len(track))
    del index["frames"][str(6*TICK)][HT]
    with pytest.raises(ValueError, match="prefix/total"):
        index_frames(index, len(track))
    frames, _, prefix = index_frames(dict(index, total_pairs=85), len(track))
    assert prefix == 4 and frames[6].keys() == {ODOM}


def test_single_topic_and_empty_tail_preserve_earlier_pairs():
    track = inputs(FROZEN)
    index = json.loads(FROZEN.read_bytes())
    del index["frames"][str(87*TICK)][ODOM]
    index["frames"][str(88*TICK)] = {}
    index.update(count=86, total_pairs=86)
    frames, names, prefix = index_frames(index, len(track))
    assert prefix == 86 and len(names) == 173 and not frames[88] and HT in frames[87]


def test_duplicated_index_and_reused_member():
    track = inputs(FROZEN)
    index = json.loads(FROZEN.read_bytes())
    with pytest.raises(ValueError, match="duplicate JSON"):
        unique(list(index.items()) + [("frames", index["frames"])])
    index["frames"][str(TICK)][HT] = index["frames"][str(2*TICK)][HT]
    with pytest.raises(ValueError, match="duplicate CDR"):
        index_frames(index, len(track))


if __name__ == "__main__":
    print(json.dumps(dict(scope="Archived Indoor observations only. No terminal receipt or full trial inferred.",
                          runs=[check_frozen(), check_probe(), check_detour()]),
                     separators=(",", ":"), allow_nan=False))
