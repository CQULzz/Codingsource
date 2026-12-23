"""Unit checks and optional regressions against closed, unmodified Scout logs.

Run python3 -B -O tools/test_check_mission.py -v from the workspace.
SCOUT_MISSION_LEGACY points at the closed HANDOFF directory containing
navigation.jsonl, exploration.jsonl and the corresponding *-sim/ directories.
SCOUT_MISSION_UNIFIED points at the signed unified_entry_01 directory.
SCOUT_MISSION_NAV points directly at a signed, complete short navigation folder.
The optional cases work on copies in a temporary directory, never on live files.
"""
from contextlib import redirect_stdout
from hashlib import sha256
import io
import json
import math
import os
from pathlib import Path
import tempfile
import unittest

if __package__:
    from . import check_mission as mission
else:
    import check_mission as mission


class GeometryAndControl(unittest.TestCase):
    def test_box_not_centre(self):
        origin = (0., 0., 0.)
        self.assertFalse(mission.outside((3.4, 0., 0.), origin, .04)[1])
        self.assertFalse(mission.outside((3.485, 0., 0.), origin, .04)[1])
        self.assertTrue(mission.outside((3.4, 0., math.pi/2), origin, .04)[1])
        part, full = mission.outside((3.5, 0., 0.), origin, -.04)
        self.assertFalse(full)
        self.assertAlmostEqual(part, .015, places=6)

    def test_angle_wrap(self):
        self.assertTrue(mission.same([0, 0, -math.pi], [0, 0, math.pi]))
        self.assertFalse(mission.same([0, 0, 0], [0, 0, math.pi]))

    def test_refusal_can_precede_empty_path_but_cannot_move(self):
        r = dict(x=0., y=0., z=0., yaw=0.)
        step = dict(r, signed_m=0., turn_rad=0., source_version=1,
                    nav_ack_ns=mission.STEP, source_plan_ns=-1, state="stopped")
        mission.verify_control(1, r, step, {"ok": False})
        for motion in (dict(x=.04, signed_m=.04), dict(yaw=.1, turn_rad=.1)):
            with self.assertRaisesRegex(ValueError, "after refusal"):
                mission.verify_control(1, r, dict(step, **motion), {"ok": False})

    def test_incomplete_or_nonfinite_line(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"partial"
            for bad in ('{"topic":"ht"}', '{"stamp_ns":NaN}\n', '{"x":1e999}\n', '{\n',
                        '{"result":{"ok":false,"ok":true}}\n'):
                path.write_text(bad)
                with self.assertRaises(ValueError):
                    list(mission.records(path))


class ClosedRuns(unittest.TestCase):
    def load(self, mode, *, unified=False, complete=False):
        key = "SCOUT_MISSION_NAV" if complete else (
            "SCOUT_MISSION_UNIFIED" if unified else "SCOUT_MISSION_LEGACY")
        root = os.getenv(key)
        if not root:
            self.skipTest(f"set {key} to run the closed-log regression")
        self.mode = mode
        name = "exploration" if mode == "return" else mode
        if unified or complete:
            folder = Path(root) if complete else Path(root)/name
            seal = json.loads((folder/"release.json").read_bytes())
            self.assertTrue(seal["verified_free"] and seal["free"] and seal["launch_clean"])
            self.assertFalse(seal["alive"] or seal["ports"])
            events, trajectory = folder/"audit.jsonl", folder/"feedback/trajectory.jsonl"
            self.assertEqual(sha256(events.read_bytes()).hexdigest(), seal["hashes"]["audit.jsonl"])
        else:
            events = Path(root)/(name+".jsonl")
            trajectory = Path(root)/(name+"-sim")/"trajectory.jsonl"
        self.events = list(mission.records(events))
        self.rows = list(mission.records(trajectory))

    def audit(self, code, *extra):
        with tempfile.TemporaryDirectory() as tmp:
            args = ["--mode", self.mode, *extra]
            for key, values in (("events", self.events), ("trajectory", self.rows)):
                path = Path(tmp)/key
                path.write_text("".join(json.dumps(v, allow_nan=False)+"\n" for v in values))
                args.extend(["--"+key, str(path)])
            stream = io.StringIO()
            with redirect_stdout(stream):
                actual = mission.main(args)
            result = json.loads(stream.getvalue())
            self.assertEqual(actual, code, result)
            self.assertEqual(result["ok"], code == 0)
            return result

    def test_navigation(self):
        self.load("navigation")
        out = self.audit(0, "--goal", "1.2", "0", "0")
        self.assertEqual(out["distance_m"], 1.2)
        self.assertFalse(out["source_status_recorded"])
        self.assertIn("navigation_status", out["unconsumed_tail_missing"])
        self.audit(1, "--goal", "1.3", "0", "0")
        self.audit(1, "--require-outside-prior")

    def test_bound_navigation_and_false_receipts(self):
        self.load("navigation", complete=True)
        out = self.audit(0, "--goal", "1.2", "0", "0")
        self.assertTrue(out["source_status_recorded"])
        self.audit(2, "--sim-speed", "0.3")
        self.audit(2, "--sim-turn-rate", "2")
        nav = next(e["result"] for e in self.events if e["topic"] == "navigation_status")
        for key, bad in (("ok", 1), ("version", True), ("intermediate", 0),
                         ("at_final_goal", "false"), ("stamp_ns", float(mission.STEP))):
            value = nav[key]
            nav[key] = bad
            self.audit(2)
            nav[key] = value
        self.rows[1]["source_version"] = True
        self.audit(2)

    def test_execution_callback_order_and_conflicts(self):
        self.load("navigation", complete=True)
        messages = [e["result"] for e in self.events if e["topic"] == "execution_status"]
        self.assertTrue(any(e["state"] == "reached" for e in messages))
        # An identical extra reached callback may be legal. A different
        # entity pose at the same simulation time can never be legal.
        last = next(e for e in reversed(self.events) if e["topic"] == "execution_status")
        self.assertEqual(last["result"]["state"], "reached")
        duplicate = json.loads(json.dumps(last))
        self.events.append(duplicate)
        self.audit(0)
        duplicate["result"]["entity_xyyaw"][0] += .01
        self.audit(2)
        self.events.pop()
        first = next(e for e in messages if e["nav_ack_ns"] != e["path_stamp_ns"])
        first["source_version"] = 1
        self.audit(2)
        del first["source_version"]
        bound = next(e for e in messages if "source_version" in e)
        del bound["source_version"]
        self.audit(2)

    def test_return(self):
        self.load("return")
        out = self.audit(0)
        self.assertEqual(out["return_switch_version"], 31)
        self.assertEqual(out["distance_m"], 2.32)
        self.assertEqual(out["reverse_m"], 1.16)
        self.assertEqual(out["measured_m2"], 32.7056)
        self.assertEqual(out["last_xyyaw"], [0., 0., 0.])
        self.mode = "navigation"
        self.audit(1)
        self.mode = "return"
        item = next(e["result"] for e in self.events if e["topic"] == "navigation_status"
                    and e["result"]["version"] == 31)
        item["handoff"]["switch_version"] += 1
        self.audit(2)

    def test_actual_reselection_and_receipt(self):
        self.load("exploration", unified=True)
        out = self.audit(0)
        self.assertEqual(out["autonomous_stop"]["feedback_version"], 22)
        self.assertEqual(out["resumed_motion"]["feedback_version"], 23)
        self.rows[-1]["source_status"]["version"] -= 1
        self.audit(2)

    def test_audit_gaps_are_not_filled_from_receipts(self):
        self.load("navigation", unified=True)
        out = self.audit(2)
        self.assertTrue(out["mission_satisfied"])
        self.assertFalse(out["evidence_complete"])
        self.assertEqual(out["missing_consumed_versions"], {"points": [21, 28], "ht": [30]})

    def test_bad_stamps_version_and_motion(self):
        self.load("navigation")
        for key in ("stamp_ns", "source_plan_ns", "nav_ack_ns", "source_version",
                    "turn_rad", "signed_m", "x", "yaw"):
            with self.subTest(key=key):
                original = self.rows[1][key]
                self.rows[1][key] = original + 1
                self.audit(2)
                self.rows[1][key] = original

    def test_path_mismatch_and_missing(self):
        self.load("navigation")
        path = next(e for e in self.events if e["topic"] == "path")
        path["end"][0] += .02
        self.audit(2)
        self.events.remove(path)
        self.assertEqual(self.audit(2)["missing_consumed_versions"], {"path": [1]})

    def test_arrival_without_subsequent_readback(self):
        self.load("navigation")
        # Keep the real arrival publication but no following zero step.
        first = next(e["result"]["version"] for e in self.events
                     if e["topic"] == "navigation_status" and e["result"]["at_final_goal"])
        self.rows = self.rows[:first]
        self.events = [e for e in self.events
                       if e.get("result", e).get("stamp_ns", 0) <= first*mission.STEP]
        self.assertIsNone(self.audit(1)["final_stop_feedback_version"])

    def test_station_alone_does_not_prove_resumption(self):
        self.load("exploration", unified=True)
        self.rows.pop()
        self.events = [e for e in self.events
                       if e.get("result", e).get("stamp_ns", 0) <= len(self.rows)*mission.STEP]
        self.assertIsNone(self.audit(1)["resumed_motion"])


if __name__ == "__main__":
    unittest.main()
