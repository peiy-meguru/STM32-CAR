"""Round trips through the same recorder linked by the firmware."""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from trail_lab import analysis, codec

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import capture


class Interchange(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "samples.bin"
            subprocess.run([os.environ["TRAIL_RECORDER"], path], check=True)
            cls.data = path.read_bytes()
        cls.rows = codec.decode(cls.data)

    def test_step_and_motion(self):
        step, motion = analysis.runs(self.rows)
        self.assertEqual([r["step_phase"] for r in step], [1]*12 + [2]*12 + [3])
        self.assertEqual(step[-1]["step_ms"], 240)
        self.assertEqual(step[0]["error_milli"], -244)
        self.assertEqual(motion[0]["pwm_tick"], 33)
        for summary in analysis.report(self.rows, 10)["runs"]:
            self.assertEqual((summary["sequence_gaps"], summary["irregular"]), (0, 0))
        self.assertEqual(analysis.metrics(motion[::2], 10)["sequence_gaps"], 3)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "history.csv"
            codec.save(path, self.rows)
            self.assertEqual(codec.load(path), self.rows)
            with self.assertRaises(FileExistsError):
                codec.save(path, step)

    def test_torn_slots(self):
        ram = self.data[80:156] + bytes(76) + self.data[:76]
        self.assertEqual([r["sequence"] for r in codec.decode(ram, "ram")], [1, 2])
        region = codec.HEADER.ljust(256, b"\0") + bytes(80) + self.data
        rows = codec.decode(region.ljust(2**20, b"\xff"), "region")
        self.assertEqual(rows[0]["slot"], 1)
        self.assertEqual(len(rows), 32)
        with self.assertRaises(ValueError):
            codec.decode(self.data[:-1])

    def test_turn_boundaries(self):
        rows = self.rows[:8]
        rows[2] = dict(rows[2], black_mask=6)
        self.assertEqual([len(t) for t in analysis.windows(rows, "left")], [8])
        rows[4] = dict(rows[4], fault_code=1)
        self.assertEqual([len(t) for t in analysis.windows(rows, "left")], [4, 3])

    def test_identify(self):
        rows = [dict(self.rows[0], flags=17, error_milli=i*8, integral_milli=i*i*16,
                     derivative_milli_per_s=(-1)**i*1024, applied_left=500,
                     correction_milli=4*i+i*i+(-1)**i*10+2) for i in range(12)]
        self.assertEqual([round(g) for g in analysis.fit(rows)["q10"]], [512, 64, 10])
        with self.assertRaises(ValueError):
            analysis.fit([rows[0]] * 10)

    def test_restore_after_failed_transfer(self):
        with tempfile.TemporaryDirectory() as folder:
            dest = Path(folder)
            exporter, app = dest / "export.elf", dest / "record.elf"
            exporter.touch()
            app.touch()
            with patch.object(capture, "symbol", return_value=0x20000000), patch.object(
                    subprocess, "run", side_effect=[None, OSError(), None]) as run:
                with self.assertRaises(OSError):
                    capture.capture(exporter, dest / "new", "flash", app, "ocd", "nm")
                self.assertIn("record.elf", run.call_args.args[0][-1])
