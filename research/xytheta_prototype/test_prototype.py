"""Small CPU-only regression checks. Run from the workspace root with python3 -B."""
import io
import json
import unittest
import numpy as np
from . import Explorer, Mission, Roadmap, from_world
from .__main__ import run
from .demo import ROOT, HIGH, direction_cases, exploration, hybrid_case, narrow, observe, rect, trace
from .terrain import T, template


class MapTests(unittest.TestCase):
    def test_npz_navigation_entry(self):
        packet = io.BytesIO()
        mask = np.zeros((241, 241), dtype=bool)
        mask[68:144, 97:144] = True
        scores = np.full((8, 241, 241), .9, dtype=np.float32)
        scores[0, 120-24, 120] = .1
        scores[4, 120, 120] = .1
        np.savez(packet, ns=5, xy=(0., 0., T.S), ph=mask, v=mask, me=mask,
                 h=mask.astype(float), ob=np.zeros_like(mask), s=scores, root_m=(0., 0., 0.),
                 task="npz-test", gear=0, parent=0)
        packet.seek(0)
        result, = run([packet], "npz-test", (24, 0, 0), False, "pair")
        self.assertTrue(result["decision"]["ok"])
        self.assertEqual(result["decision"]["segments"][0]["method"], "hybrid")
        json.dumps(result, allow_nan=False)

    def test_native_axes_history_and_lifetime(self):
        m = Mission("ht", ROOT)
        mask = np.zeros((241, 241), bool)
        mask[117, 125] = True
        values = np.zeros((8, 241, 241), np.float32)
        values[6, 117, 125] = .875
        p = dict(ns=5, xy=(0., 0., T.S), ph=mask, v=mask, me=mask, h=mask.astype(float),
                 ob=np.zeros_like(mask), s=values)
        m.ingest_ht(p, task="ht", parent=0, root=ROOT)
        self.assertEqual(m.direct, {(3, -5)})
        self.assertEqual(m.scores[3, -5][6], .875)
        with self.assertRaises(ValueError):
            m.ingest_ht(dict(p, ns=6, map_yaw=.1), task="ht", parent=1, root=ROOT)
        p.update(ns=7, xy=(12., 0., T.S))
        m.ingest_ht(p, task="ht", parent=1, root=ROOT)
        self.assertEqual(m.direct, {(3, -5), (303, -5)})
        mask[:] = False
        p["ns"] = 8
        m.ingest_ht(p, task="ht", parent=2, root=ROOT)
        self.assertEqual(m.direct, {(3, -5)})
        self.assertEqual(len(m.seen), 2)
        self.assertNotIn((303, -5), m.scores)

    def test_public_scores_not_delivered(self):
        m = Mission("public", ROOT, sim_prior=True)
        a = np.zeros((241, 241), bool)
        d = a.copy()
        d[120, 132] = True
        p = dict(run_id="public", frame_id="map", cell=T.S, reference="front",
                 origin=(0., 0.), phase="published", parent=None, i=0, version=1,
                 token="unit-test-only", map_token="unit-test-only", ready_ns=7, end_ns=7,
                 center=(0., 0.), root=(0., 0., 0., 0), low=(-120, -120), direct=d, veto=a,
                 scorable=d, evaluated=a, scores=np.full((241, 241, 8), np.nan),
                 veto_world=(), risk_keys=())
        m.ingest_public(p)
        self.assertEqual(m.layer.why(ROOT, "F")[0], "unpaid_score")
        with self.assertRaises(ValueError):
            m.ingest_public(p)
        ev = np.full((241, 241, 8), np.nan)
        ev[120, 132] = HIGH
        p.update(i=1, version=2, parent=p["token"], token="next", map_token="next",
                 ready_ns=8, end_ns=8, ht_delivery_ns=8, evaluated=d, scores=ev)
        m.ingest_public(p)
        self.assertTrue(m.layer.ok(ROOT, "F"))
        self.assertEqual(m.scores[12, 0], HIGH)

    def test_fixed_prior_with_obstacle_and_low_veto(self):
        m = Mission("prior", ROOT, sim_prior=True)
        with self.assertRaises(ValueError):
            Roadmap(m)
        observe(m, ())
        self.assertEqual(len(m.seen), 0)
        self.assertFalse(Roadmap(m).sites)
        self.assertTrue(m.layer.ok(ROOT, "F"))
        self.assertFalse(m.layer.ok((70, 0, 0, 1)))
        observe(m, (), ns=1, changed={(13, 0): (.1,)+HIGH[1:]})
        self.assertFalse(m.layer.ok(ROOT, "F"))
        m.update(task=m.task, parent=2, ns=2, root=ROOT, direct=(), scores={}, replace=[(13, 0)])
        self.assertFalse(m.layer.ok(ROOT, "F"))
        observe(m, (), ns=3, veto={(0, 9)})
        self.assertFalse(m.layer.ok(ROOT))
        observe(m, {(0, 9)}, ns=4)
        self.assertFalse(m.layer.ok(ROOT))
        self.assertEqual(len(m.seen), 1)

    def test_reject_bad_frames_stale_routes_and_off_grid_pose(self):
        m = Mission("safe", ROOT)
        observe(m, rect(-18, 48, -18, 18))
        graph = Roadmap(m)
        old = graph.plan((24, 0, 0))
        layer = m.layer
        self.assertTrue(old["ok"])
        for task, parent, ns in [("wrong", 1, 2), ("safe", 0, 2), ("safe", 1, 0)]:
            with self.assertRaises(ValueError):
                m.update(task=task, parent=parent, ns=ns, root=ROOT, direct=(), scores={})
        with self.assertRaises(ValueError):
            observe(m, (), ns=1, changed={(0, 0): (float("nan"),)*8})
        self.assertEqual(m.version, 1)
        with self.assertRaises(ValueError):
            from_world(.019, 0., 0., 0)
        observe(m, (), ns=1, veto={(13, 0)})
        with self.assertRaises(ValueError):
            graph.prefix(old, 1)
        with self.assertRaises(ValueError):
            layer.ok(ROOT)
        self.assertFalse(m.layer.replay(ROOT, old["word"])["ok"])

    def test_missing_support_and_thresholds(self):
        m = Mission("strict", ROOT)
        observe(m, rect(-22, 35, -22, 22), changed={(12, 0): (.6,)+HIGH[1:]})
        self.assertTrue(m.layer.ok(ROOT, "F"))
        self.assertFalse(m.layer.ok(ROOT, "+"))
        m.update(task=m.task, parent=1, ns=1, root=ROOT, direct={(12, 0)}, scores={},
                 replace={(12, 0)})
        self.assertEqual(m.layer.why(ROOT, "F")[0], "no_score")
        self.assertFalse(m.layer.ok((33, 0, 0, 0), "S"))


class PlannerTests(unittest.TestCase):
    def test_direction_and_unchanged_control(self):
        original, same, blocked, restored = direction_cases()
        self.assertEqual(original["plan"]["word"], "F"*72)
        self.assertEqual(same["plan"]["word"], original["plan"]["word"])
        self.assertEqual(blocked["graph"]["changes"], dict(withdrawn=1, rechecked=2))
        self.assertIn("R", blocked["plan"]["word"])
        self.assertEqual(restored["plan"]["word"], original["plan"]["word"])

    def test_narrow_whole_sweep_and_unvisited(self):
        z = narrow()
        self.assertEqual(z["uniform"]["status"], "hybrid_budget")
        self.assertTrue(z["plan"]["ok"])
        self.assertGreater(z["graph"]["unvisited_sites"], 0)
        self.assertIn((36, 21), z["portals"])
        self.assertEqual(z["graph"]["changes"]["withdrawn"], 3)
        states = trace(ROOT, z["plan"]["word"])
        wall = set()
        for left, bottom, right, top in z["wall_boxes"]:
            wall |= rect(left, right, bottom, top)
        # Literal cell enumeration, bypassing the planner's span index.
        for (x, y, h, _), c in zip(states, z["plan"]["word"]+"S"):
            self.assertFalse(any((x+i, y+j) in wall for i, j in template(h, c)[2]))
        self.assertTrue(any(x == 36 and 11 <= y <= 31 for x, y, _, _ in states))

    def test_hybrid_produces_spatial_detour(self):
        plan = hybrid_case()
        self.assertTrue(plan["ok"])
        self.assertEqual(plan["segments"][0]["method"], "hybrid")
        self.assertEqual(plan["segments"][0]["cluster"]["valid_tried"], 0)
        self.assertGreater(max(abs(u[1]) for u in trace(ROOT, plan["word"])), 0)
        self.assertEqual(plan["end"][:3], (24, 0, 0))

    def test_no_solution_claim_on_exhaustion(self):
        m = Mission("cap", ROOT)
        observe(m, rect(-20, 100, -25, 25))
        g = Roadmap(m)
        self.assertEqual(g.plan((72, 0, 0), astar_cap=0)["status"], "astar_budget")
        self.assertFalse(g.plan((145, 0, 0))["ok"])
        self.assertEqual(g.plan(ROOT)["word"], "")
        self.assertIsNone(Explorer(m).decide(budget_ns=1, shortlist=1)["plan"])

    def test_closed_feedback_in_fixture(self):
        a, b = exploration()
        c, d = exploration(wall=False)
        self.assertEqual(a["after"], b["before"])
        self.assertEqual(a["executed_in_fixture"], c["executed_in_fixture"])
        self.assertGreater(b["before"]["veto"], 0)
        self.assertNotEqual(b["decision"]["choice"]["goal"], d["decision"]["choice"]["goal"])
        self.assertGreater(b["decision"]["continuation_trials"], 0)
        self.assertGreater(b["newly_seen"], 0)


if __name__ == "__main__":
    unittest.main()
