#!/usr/bin/env python3
"""Reproduce detour02 or probe01 reports in scratch space. No ROS participant or simulation is launched."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from recover import RECORDS, recover


def verify(mesh=None, label="detour02"):
    # The historical scripts use sibling directories. Only expose their named inputs.
    with TemporaryDirectory(prefix="scout_door_verify_") as work:
        tmp = Path(work)
        installed = recover(tmp, install=True)
        for source in ("baseline01", "detour01", "detour02", "probe01"):
            name = "indoor_door_" + source
            (tmp / name).symlink_to(RECORDS / name, target_is_directory=True)
        launch, geo = tmp / "door_launch", tmp / "door_preflight"
        run = tmp / ("indoor_door_" + label)
        followup = tmp / "door_followup"
        fixture = RECORDS / "door_preflight/geometry.json"
        if mesh:
            subprocess.run([sys.executable, "-B", geo / "preflight.py", mesh],
                           check=True, stdout=subprocess.DEVNULL)
            if (geo / "geometry.json").read_bytes() != fixture.read_bytes():
                raise ValueError("Mesh reference does not match the archived preflight")
        else:
            (geo / "geometry.json").symlink_to(fixture)
        reports = {}

        def compare(script, expected, *arguments):
            raw = subprocess.check_output([sys.executable, "-B", script, *arguments])
            if raw != expected.read_bytes():
                raise ValueError(f"Recomputed result differs from {expected.name}")
            reports[expected.name] = sha256(raw).hexdigest()

        compare(launch / "test_async.py", RECORDS / "door_launch/test_async.json")
        if label == "probe01":
            compare(followup / "compare.py", run / "comparison.json", run)
            compare(followup / "gate_review.py", run / "gate_review.json", run)
        else:
            compare(launch / "reproduction.py", run / "reproduction.json", run)
            compare(launch / "compare_prefix.py", run / "comparison.json", run)
        for script, output in (("check_receipts", "controller"),
                               ("execution_cost", "execution_cost"), ("check_history", "integrity"),
                               ("verdict", "verdict"),
                               ("trajectory_summary", "decisions")):
            compare(launch / (script + ".py"), run / (output + ".json"), run)
        compare(geo / "check_passage.py", run / "passage.json", run)
        compare(geo / "overlap.py", run / "finite_overlap.json", run / "trajectory.jsonl")
        if mesh:
            compare(geo / "continuous_overlap.py", run / "continuous_overlap.json", run, mesh)
        return dict(scope="Historical CPU analysis on existing local records only",
                    run=run.name, restored=installed, mesh_recomputed=mesh is not None, identical_sha256=reports)


if __name__ == "__main__":
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("--mesh", type=Path, help="Also reconstruct the geometry and check continuous overlap")
    cli.add_argument("--run", choices=("detour02", "probe01"), default="detour02")
    options = cli.parse_args()
    print(json.dumps(verify(options.mesh, options.run), indent=2))
