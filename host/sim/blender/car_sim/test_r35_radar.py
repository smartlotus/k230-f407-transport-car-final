import math
from pathlib import Path
import unittest

from r35_radar import blocked, north_detour, scan, world_points
from road_metrics import RoadJudge
from round_plan import _sweep
from route_control import BodyPose


ROOT = Path(__file__).resolve().parents[2]


class RadarTests(unittest.TestCase):
    def test_activation_and_occlusion(self):
        near = {"name": "near", "center_m": [0., .55], "radius_m": .03, "active_from_tick": 8}
        far = {"name": "far", "center_m": [0., 1.], "radius_m": .035}
        body = BodyPose(0., 0., 0.)
        before = dict(scan(body, [near, far], 7).returns)
        after = dict(scan(body, [near, far], 8).returns)
        self.assertAlmostEqual(min(before.values()), .965)
        self.assertAlmostEqual(min(after.values()), .520)
        self.assertTrue(all(0. <= value < 1.6 for value in after.values()))

    def test_estimated_pose_transforms_body_ranges(self):
        obstacle = {"name": "surrogate", "center_m": [0., .55], "radius_m": .03}
        packet = scan(BodyPose(0., 0., math.pi / 2), [obstacle], 0)
        self.assertAlmostEqual(dict(packet.returns)[0.], .520)
        projected = dict(zip((angle for angle, _ in packet.returns),
                             world_points(packet, BodyPose(.012, 0., math.pi / 2))))
        self.assertAlmostEqual(projected[0.][0], .012)
        self.assertAlmostEqual(projected[0.][1], .520)

    def test_measured_blocker_reroutes_both_directions_and_mask_agrees(self):
        obstacle = {"name": "blocker", "center_m": [0., .55], "radius_m": .030}
        body = BodyPose(0., 0., 0.)
        points = world_points(scan(body, [obstacle], 0), body)
        judge = RoadJudge(ROOT, [obstacle])
        direct = [(0., 0., 0.), (0., .86, 0.)]
        self.assertTrue(any(judge.footprint(p)["collision"] for p in _sweep([direct], .280, .295)))
        for path in (direct, direct[::-1]):
            self.assertTrue(blocked(path, points))
            lane, revised = north_detour(path, points)
            self.assertEqual(lane, "WEST")
            self.assertFalse(blocked(revised, points))
            for p in _sweep([revised], .280, .295):
                verdict = judge.footprint(p, allow_blue=True)
                self.assertFalse(any(verdict[k] for k in ("collision", "out_of_mask", "forbidden_pixels")))

    def test_both_alternate_corridors_blocked(self):
        path = [(0., 0., 0.), (0., .86, 0.)]
        self.assertIsNone(north_detour(path, ((0., .55), (-.875, .45), (.95, .45))))


if __name__ == "__main__":
    unittest.main()
