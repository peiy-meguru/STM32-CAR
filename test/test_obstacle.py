"""Range-aware obstacle scenarios around the firmware's 10 ms mission loop."""
import math
import unittest

from trail_lab.sim import Plant

from trail_lab.obstacle import Obstacle, score, simulate


class ObstacleScenarios(unittest.TestCase):
    def test_clear_course_completes_without_a_detour(self):
        result = score(list(simulate("clear")))
        self.assertTrue(result["success"])
        self.assertTrue(result["reached"])
        self.assertFalse(result["detour"])
        self.assertIsNone(result["min_clearance_mm"])

    def test_bypass_returns_to_center_with_collision_margin(self):
        rows = list(simulate("bypass", offset_ms=1520))
        result = score(rows)
        self.assertTrue(result["success"], result)
        self.assertTrue(result["detour"])
        self.assertTrue(result["reacquired"])
        self.assertGreaterEqual(result["min_clearance_mm"], 20)
        self.assertGreaterEqual(result["progress_mm"], 1500)

    def test_safety_fault_injection_stops_the_mission(self):
        expected = {"blocked": 0x2006, "dropout": 0x2005, "lost": 0x2004}
        for scenario, fault in expected.items():
            with self.subTest(scenario=scenario):
                result = score(list(simulate(scenario, offset_ms=1520)))
                self.assertEqual(result["fault"], fault)
                self.assertFalse(result["collision"])
                self.assertFalse(result["success"])

    def test_initial_footprint_overlap_brakes_immediately(self):
        rows = list(simulate("collision"))
        result = score(rows)
        self.assertEqual(len(rows), 1)
        self.assertTrue(result["collision"])
        self.assertFalse(result["success"])

    def test_malformed_scenario_and_geometry_are_rejected(self):
        with self.assertRaises(ValueError):
            Obstacle(radius_mm=0)
        with self.assertRaises(ValueError):
            Obstacle(x_mm=math.inf)
        with self.assertRaises(ValueError):
            Obstacle(y_mm=True)
        for kwargs in ({"ticks": True}, {"side": True},
                       {"max_range": math.nan}, {"start_y": "left"},
                       {"obstacles": None, "scenario": "unknown"},
                       {"obstacles": [Obstacle()] * 65}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                list(simulate(**kwargs))
        with self.assertRaises(ValueError):
            list(simulate(plant=Plant(left_gain_permille=3000)))
        with self.assertRaises(ValueError):
            score([], goal_x=1500)


if __name__ == "__main__":
    unittest.main()
