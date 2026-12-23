"""Geometry regressions only. These constructed pose pairs are not simulated runs."""
import json
import math
import unittest

import numpy as np

import audit_pose as check


class GarageGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not check.GARAGE.exists():
            raise unittest.SkipTest("Requires the external CMU Garage mesh (SCOUT_ARCHIVE)")
        cls.mesh = check.load_mesh(check.GARAGE)

    @staticmethod
    def on_plane(x=40., y=39., yaw=math.pi/2):
        # Independent geometric reference from evidence/perception/garage_geometry.json.
        grade = (2.3835852653277194 - 3.169197572714666) / 10.
        ny, nz = -grade / math.hypot(1., grade), 1. / math.hypot(1., grade)
        roll = -math.asin(ny * math.cos(yaw))
        pitch = math.atan2(ny * math.sin(yaw), nz)
        return [x, y, 3.169197572714666 + grade*(y-39.), roll, pitch, yaw]

    def pair(self, start, end):
        return check.audit(self.mesh, np.array([start, end]), [0, check.TICK])

    def test_incline_and_downhill(self):
        for x in (40., 50.):
            pair = self.pair(self.on_plane(x), self.on_plane(x, 39.06))
            self.assertTrue(pair['ok'], pair)
            self.assertLess(pair['delta_z_m'], 0.)
            self.assertLess(abs(pair['ground']['min_dz_m']), 2.e-6)
            self.assertEqual(pair['ground']['probes'], 12*(pair['envelope']['intervals'] + 1))

    def test_bank_and_wrapped_yaw(self):
        self.assertTrue(self.pair(self.on_plane(yaw=0.), self.on_plane(40.05, yaw=0.))['ok'])
        turn = self.pair(self.on_plane(yaw=math.pi - .06), self.on_plane(yaw=.06 - math.pi))
        self.assertTrue(turn['ok'], turn)
        self.assertAlmostEqual(turn['absolute_turn_rad'], .12)

    def test_obstacle(self):
        bad = self.pair(self.on_plane(45.), self.on_plane(45., 39.06))
        self.assertFalse(bad['ok'])
        self.assertGreater(bad['envelope']['flagged_intervals'], 0)
        self.assertIn('ground', bad['first_flags'])

    def test_wrong_attitude_and_floating(self):
        p = self.on_plane()
        p[4] = 0.
        self.assertGreater(self.pair(p, p)['envelope']['flagged_intervals'], 0)
        p = self.on_plane()
        p[2] += .05
        self.assertGreater(self.pair(p, p)['ground']['height_flags'], 0)

    def test_input(self):
        fields = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
        tick = dict(zip(fields, self.on_plane()), stamp_ns=0)
        for changed in (dict(stamp_ns=2*check.TICK), dict(stamp_ns=0),
                        dict(stamp_ns=check.TICK, z=None),
                        dict(stamp_ns=check.TICK, pitch='0')):
            with self.assertRaises(ValueError):
                check.read_poses(json.dumps(tick) + '\n' + json.dumps({**tick, **changed}))
        poses, stamps = check.read_poses(json.dumps(tick) + '\n' +
                                        json.dumps(dict(tick, stamp_ns=check.TICK)))
        self.assertEqual(poses.shape, (2, 6))
        self.assertEqual(stamps, [0, check.TICK])
        with self.assertRaises(ValueError):
            self.pair(self.on_plane(), self.on_plane(40., 39.2))


if __name__ == '__main__':
    unittest.main()
