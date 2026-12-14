import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree

from trail_lab import controller, mesh, sim
from trail_lab.controller import Tuning, Controller
from trail_lab.experiments import check
from trail_lab.plot import plot
from trail_lab.track import centerline


class LibraryLookup(unittest.TestCase):
    def test_installed_package_ignores_neighboring_build(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder).resolve()
            library = root / "build/host/trail_sim.dll"
            library.parent.mkdir(parents=True)
            library.touch()
            (root / "CMakeLists.txt").touch()
            (root / "apps").mkdir()
            (root / "apps/bridge.cpp").touch()
            module = Path("trail_lab/controller.py")
            self.assertIsNone(controller._source_library(root / "site-packages" / module))
            self.assertEqual(controller._source_library(root / "lab" / module), library)


class Dynamics(unittest.TestCase):
    def test_mirrored_turns(self):
        left = list(sim.simulate("left"))
        right = list(sim.simulate("entry_r400"))
        self.assertLess(left[-1]["y"], -400)
        self.assertAlmostEqual(left[-1]["y"], -right[-1]["y"])
        self.assertLess(sim.score(left)["rms_mm"], 8)
        weak = sim.score(list(sim.simulate("left", Tuning(kp=0, ki=0, kd=0))))
        self.assertGreater(weak["rms_mm"], 100)

    def test_calibration_and_step(self):
        plant = sim.calibrate(1000, 2, 500, 150, 600, 300, 60)
        self.assertEqual((plant.left_mm_s, plant.axle_mm), (1000, 100))
        plant = sim.replace(plant, left_gain_permille=500)
        rows = list(sim.simulate("straight", Tuning(), plant, "step"))
        self.assertEqual(len(rows), 25)
        self.assertEqual(sum(r["brake"] for r in rows), 12)
        # The controller emits equal logical commands; only the virtual board
        # profile applies the measured left-wheel gain to physical motion.
        self.assertEqual(rows[0]["left"], rows[0]["right"])
        self.assertLess(rows[-1]["angle"], 0)
        with self.assertRaises(ValueError):
            Controller(Tuning(peak=1100))
        for freshness in (True, 0, 60001):
            with self.assertRaises(ValueError):
                Controller(range_freshness_ms=freshness)
        with self.assertRaises(ValueError):
            sim.Plant(range_freshness_ms=0)
        with self.assertRaises(ValueError):
            Controller(geometry=(-1000, 200, 100, 1000))

    def test_long_lived_controller_and_rejects_narrowing_inputs(self):
        with Controller() as car:
            for tick in range(100000):
                output = car.tick(6, tick == 0)
                self.assertEqual(output.phase, 1)
                self.assertEqual(output.fault, 0)
                self.assertLessEqual(max(abs(output.left), abs(output.right)), 500)
        for invalid in (True, -1, 16, 2**32, 1.0):
            with self.assertRaises(ValueError):
                with Controller() as car:
                    car.tick(invalid)
        with Controller() as car:
            with self.assertRaises(ValueError):
                car.tick(6, pressed=1)
            for invalid in (True, -1, 1_000_001, 1.5):
                with self.assertRaises(ValueError):
                    car.tick(6, range_mm=invalid)

    def test_transitions(self):
        self.assertEqual(check(2, 17)["transitions"], 768)

    def test_model_rejects_nonfinite_and_boolean_parameters(self):
        for values in ((float("nan"), 2, 500, 150, 600, 300, 60),
                       (1000, 2, 500, 150, 600, 300, float("inf")),
                       (1000, True, 500, 150, 600, 300, 60)):
            with self.assertRaises(ValueError):
                sim.calibrate(*values)
        for values in ((float("nan"), 800, 130, 60, 30, 55, 80),
                       (800, 800, 130, 60, 30, True, 80)):
            with self.assertRaises(ValueError):
                sim.Plant(*values)
        for kwargs in ({"left_gain_permille": 0}, {"right_gain_permille": True},
                       {"probe_offsets_mm": (-1, -2, 3, 4)}):
            with self.assertRaises(ValueError):
                sim.Plant(**kwargs)
        self.assertEqual(sim.Plant(probe_offsets_mm=[-60, -15, 15, 60]).line_geometry,
                         (-1000, -250, 250, 1000))
        with self.assertRaises(ValueError):
            list(sim.simulate(ticks=True))
        with self.assertRaises(ValueError):
            sim.score([])

    def test_exports(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            count = mesh.export(path / "car.obj")["vertices"]
            lines = (path / "car.obj").read_text().splitlines()
            self.assertEqual(max(int(s.split()[-1]) for s in lines if s.startswith("f ")), count)
            plot(path / "turn.svg", centerline("s"), list(sim.simulate()))
            self.assertTrue(ElementTree.parse(path / "turn.svg").getroot().tag.endswith("svg"))
