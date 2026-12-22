"""Metric checks use only line geometry. No synthetic terrain or HT scores."""
from math import isclose
from pathlib import Path

import pytest

from compare_closed_loop import compare, longest, retrace


def test_retrace_partial_overlap_crossing_pivot_and_reverse():
    # Diagonal halves share one centreline even with different segment lengths.
    path = [(0, 0), (1, 0), (.8, 0), (.8, 1), (.8, -1), (.8, 0), (2, 0),
            (2, 0), (3, 1), (2.5, .5), (3.5, 1.5)]
    observed = retrace([dict(x=x, y=y) for x,y in path])
    expected = [0., 0., .2, 0., 1., 1., .2, 0., 0., .5**.5, .5**.5]
    assert all(isclose(x, y, abs_tol=1.e-8) for x,y in zip(observed, expected, strict=True))


def test_longest_plateau():
    assert longest(enumerate((False, True, False, True, True), 2)) == dict(ticks=2, first=5, last=6)
    assert longest([]) == dict(ticks=0, first=None, last=None)


def test_archived_simulation_pair():
    sim = Path(__file__).resolve().parents[3] / "evidence/sim"
    if not all((sim/("indoor_explorelongrviz"+p+"39")/"sweep.json").is_file()
               for p in ("pair","rate")):
        pytest.skip("Requires both sealed frozen 39 second runs")
    result = compare(sim)
    assert result["same_branch_winners_and_scores"]
    for run in result["runs"].values():
        whole = run["whole"]
        assert whole["retraced_m"] <= whole["path_m"]
        assert abs(sum(d["retraced_m"] for d in run["decisions"])-whole["retraced_m"]) < 1.e-5
        assert abs(sum(d["reverse_m"] for d in run["decisions"])-whole["reverse_m"]) < 1.e-5
