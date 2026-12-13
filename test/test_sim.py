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
        rows = list(sim.simulate("straight", Tuning(left_scale=500), plant, "step"))
        self.assertEqual(len(rows), 25)
        self.assertEqual(sum(r["brake"] for r in rows), 12)
        self.assertLess(rows[0]["left"], rows[0]["right"])
        self.assertLess(rows[-1]["angle"], 0)
        with self.assertRaises(ValueError):
            Controller(Tuning(peak=1100))

    def test_transitions(self):
        self.assertEqual(check(2, 17)["transitions"], 768)

    def test_exports(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            count = mesh.export(path / "car.obj")["vertices"]
            lines = (path / "car.obj").read_text().splitlines()
            self.assertEqual(max(int(s.split()[-1]) for s in lines if s.startswith("f ")), count)
            plot(path / "turn.svg", centerline("s"), list(sim.simulate()))
            self.assertTrue(ElementTree.parse(path / "turn.svg").getroot().tag.endswith("svg"))
