"""Offline tests on frozen data. No recorder, simulation or terrain model."""
import json
from pathlib import Path

import pytest

from tunnel_metrics import _episodes, metrics


SIM = Path(__file__).resolve().parents[3] / "evidence/sim"


def _read(name):
    p = SIM / name
    if not all((p/f).is_file() for f in ("trajectory.jsonl","audit.jsonl")):
        pytest.skip("requires archived trial "+name)
    with (p/"trajectory.jsonl").open() as f:
        trace = list(map(json.loads, f))
    with (p/"audit.jsonl").open() as f:
        nav = [r["result"] for r in map(json.loads, f) if r["topic"] == "navigation_status"]
    return trace, nav


@pytest.mark.parametrize("name,n,auc,arrivals", [
    ("tunnel_explorelongcmu01", 389, 2964.73168, [22,42,62,193,297,322]),
    ("tunnel_explorewirecmu01", 61, 227.81088, [22,42,62]),
])
def test_archived_tunnel_prefix(name, n, auc, arrivals):
    trace, nav = _read(name)
    result = metrics(trace, nav)
    assert not result["complete"] and result["integral_m2_s"] is None
    assert not result["independent_counts"]
    assert result["prefix_frames"] == n and result["motion_intervals"] == n
    assert result["prefix_integral_m2_s"] == auc
    assert result["arrival_versions"] == arrivals
    assert result["recovery"]["invalidation"]["translation"]["fraction"] is None
    assert result["area_events"]["200"]["observed_until_s"] == (n-1)/10
    assert result["area_events"]["200"]["censored"] and result["time_to_area_s"]["200"] is None
    assert result["pivot_intervals"]+result["no_motion"]["total_intervals"] == result["no_translation"]["total_intervals"]
    if n == 389:
        assert result["outcomes"] == {"reached":6, "censored":1}
        assert result["successors"]["observable"] == result["successors"]["not_matched"] == 2
        assert result["time_to_area_s"] == {"25":1., "50":9., "75":18.7, "100":25.3,
                                           "125":None, "150":None, "175":None, "200":None}
        assert result["no_growth"]["longest_intervals"] == 29
        assert result["first_crossing"]["whole_body"]["version"] == 182
        assert result["first_crossing"]["planner_envelope"]["time_s"] == 18.1
        assert result["first_crossing"]["center"]["time_s"] == 16.7
        assert result["no_motion"]["longest_intervals"] == 1
        assert result["no_translation"]["longest_intervals"] == 8
    else:
        assert result["first_crossing"]["whole_body"]["censored"]
        assert result["arrival_versions"][-1] == n+1
        assert result["outcomes"] == {"reached":3}
    json.dumps(result, allow_nan=False)
    print(name, "paired frames", n, "prefix only", auc, "arrivals", arrivals)


def test_390_interval_arithmetic_on_a_longer_record():
    # A 391-observation slice tests only the 390-interval arithmetic. It is
    # neither a complete Tunnel arm nor a TARE run. Reused counts are a unit
    # test of the optional cross-check argument, not an independent HT audit.
    trace, nav = _read("indoor_door_probe01")
    trace, nav = trace[:391], nav[:391]
    counts = [x["measured_cells"] for x in nav]
    ok = metrics(trace, nav, intervals=390, cell_counts=counts)
    assert ok["complete"] and ok["prefix_intervals"] == ok["motion_intervals"] == 390
    assert ok["integral_m2_s"] == (2*sum(counts)-counts[0]-counts[-1])/12500
    for ts, ns, cs in ((trace,nav[:-1],counts),(trace[:-1],nav,counts),(trace,nav,counts[:-1])):
        cut = metrics(ts, ns, intervals=390, cell_counts=cs)
        assert not cut["complete"] and cut["integral_m2_s"] is None and cut["prefix_frames"] == 390
    missed = metrics(trace, nav[:100]+nav[101:], intervals=390)
    assert not missed["complete"] and missed["prefix_frames"] == 100
    wrong = counts.copy()
    wrong[40] += 1
    rejected = metrics(trace, nav, intervals=390, cell_counts=wrong)
    assert rejected["problems"] == ["ht_count_mismatch"] and rejected["prefix_frames"] == 40
    assert not metrics(trace, nav, intervals=389)["complete"]


def test_standing_refusals_remain_in_the_observed_series():
    trace, nav = _read("tunnel_explore01")
    r = metrics(trace, nav)
    assert r["refusals"]["longest_intervals"] == r["no_motion"]["total_intervals"] == 8
    assert r["refusals"]["runs"][0]["ongoing_at_cutoff"]
    assert r["refusal_statuses"] == {"no_predicted_frontier":8}
    assert r["prefix_integral_m2_s"] == 3.36712 and r["new_m2"] == .0016
    assert r["recovery"]["refusal"]["translation"]["censored"] == 1
    assert r["recovery"]["refusal"]["measured_growth"]["recovered"] == 1
    assert r["recovery"]["refusal"]["new_plan"]["episodes"][0]["delay_s"] is None


def test_terminal_proposal_does_not_count_as_dispatch():
    trace, nav = _read("tunnel_explorelongcmu01")
    # A prefix ending at a selection provides no subsequent step for it.
    cut = metrics(trace[:62], nav[:62])
    assert cut["new_dispatch_versions"] == [1, 22, 42]
    assert cut["arrival_versions"] == [22, 42, 62]
    assert not cut["complete"]
    missing_next = metrics(trace[:193], nav[:193])
    assert missing_next["successors"]["no_opportunity"] == 1
    assert missing_next["successors"]["not_matched"] == 0


def test_withdrawal_is_not_an_active_failure():
    r = metrics(*_read("indoor_explorewire01"))
    assert r["withdrawals"] == [dict(version=23, edges=2, carried=True)]
    assert r["withdrawn_edges"] == 2 and not r["invalidations"]
    assert r["recovery"]["withdrawal"]["translation"]["episodes"][0]["end_version"] == 24
    assert r["recovery"]["invalidation"]["new_plan"]["episodes"] == []
    stalled = metrics(*_read("indoor_a01"))
    assert stalled["withdrawn_edges"] == 1
    assert stalled["recovery"]["withdrawal"]["translation"]["censored"] == 1
    assert stalled["recovery"]["withdrawal"]["measured_growth"]["recovered"] == 1


def test_no_reset_and_no_imputed_recovery():
    # Test the event-time arithmetic directly, without fabricating log rows.
    actual = _episodes([2, 3, 5, 12], [2, 7], 12)
    assert actual["recovered"] == actual["censored"] == 1
    assert actual["episodes"][0] == dict(start_version=2, end_version=7, delay_s=.5,
                                          followup_s=.5, repeat_versions=[3,5], censored=False)
    assert actual["episodes"][1]["censored"] and actual["episodes"][1]["followup_s"] == 0.
    assert _episodes([2], [2], 2, same_version=True)["episodes"][0]["delay_s"] == 0.
    assert _episodes([], [], 0)["fraction"] is None
    empty = metrics([], [])
    assert empty["prefix_integral_m2_s"] is None and not empty["complete"]
    json.dumps(empty, allow_nan=False)
