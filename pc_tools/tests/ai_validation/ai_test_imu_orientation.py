"""AI VALIDATION ONLY: synthetic robot poses and fake serial state; no hardware is opened.
Checks drawing directions, stale-data behaviour and display-only heading alignment.
Physical mounting must still be checked by tilting the real robot.
"""
import copy
import json
import math
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import imu_test_ui as ui
from imu_orientation_panel import rotate_points, chassis_bounds

FIXTURE = None
if "--fixture" in sys.argv:
    position = sys.argv.index("--fixture")
    FIXTURE = json.loads(Path(sys.argv[position+1]).read_text(encoding="utf-8"))
    del sys.argv[position:position+2]


class RotationChecks(unittest.TestCase):
    def test_roll_pitch_yaw_match_robot_right_hand_axes(self):
        #Positive roll raises the left; positive pitch lowers the front.
        for sign in (-1, 1):
            left = rotate_points([(0, 1, 0)], (sign*0.2, 0, 0))[0]
            front = rotate_points([(1, 0, 0)], (0, sign*0.2, 0))[0]
            turn = rotate_points([(1, 0, 0)], (0, 0, sign*0.2))[0]
            self.assertGreater(sign*left[2], 0)
            self.assertLess(sign*front[2], 0)
            self.assertGreater(sign*turn[1], 0)

    def test_combined_tilt_and_heading_preserve_height_and_length(self):
        points = [(1, 2, 0), (-1, 2, 0), (1, -2, 0)]
        pose = (0.25, -0.3, 0.6)
        world = rotate_points(points, pose)
        aligned = rotate_points(points, pose, pose[2])
        for original, a, b in zip(points, world, aligned):
            self.assertAlmostEqual(a[2], b[2])
            self.assertAlmostEqual(sum(v*v for v in original), sum(v*v for v in a))
            self.assertAlmostEqual(sum(v*v for v in original), sum(v*v for v in b))

    def test_no_invented_geometry(self):
        for bad in (None, {}, {"verified": False}, {"verified": True, "min_B_m": [0, 0, 0], "max_B_m": [1, 1, 0]}):
            with self.assertRaises(ValueError):
                chassis_bounds(bad)


class OrientationWindowChecks(unittest.TestCase):
    def setUp(self):
        if FIXTURE is None:
            self.skipTest("Pass --fixture from ai_test_imu.ps1.")
        ui.list_ports = lambda: ["MOCK_PORT"]
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = ui.ImuTestApp(self.root)
        self.root.after_cancel(self.app.timer)
        class FakePort:
            def close(self): pass
        self.app.link.port = FakePort()
        self.message = copy.deepcopy(FIXTURE)
        self.app.accept_message(self.message)
        self.panel = self.app.orientation
        self.root.update_idletasks()

    def tearDown(self):
        if hasattr(self, "app"):
            self.root.update_idletasks()
            self.app.close()

    def test_real_firmware_snapshot_is_drawn_with_three_tabs(self):
        self.assertTrue(self.panel.live)
        self.assertEqual(self.panel.rpy, tuple(self.message["status"]["body_rpy_rad"]))
        self.assertEqual(self.panel.bounds, chassis_bounds(self.message["status"]["chassis"]))
        tabs = self.panel.parent.master
        self.assertIsInstance(tabs, ttk.Notebook)
        self.assertEqual([tabs.tab(tab, "text") for tab in tabs.tabs()],
                         ["Live readings and timing", "Calibrate / save / verify", "Robot orientation"])
        self.assertEqual([label.get_text() for label in self.panel.labels],
                         ["FRONT / +x", "REAR", "LEFT / +y", "RIGHT"])
        self.assertGreater(self.panel.forward_points[1][0], self.panel.bounds[1][0])

    def test_align_is_display_only_and_never_uses_sensor_euler(self):
        self.app.status["body_rpy_rad"] = [0.2, -0.3, 0.7]
        self.app.status["sensor_rpy_rad"] = [1.1, 0.9, -1.2]
        before = copy.deepcopy(self.app.status)
        calibration = copy.deepcopy(self.app.calibration.export_record())
        queue = bytes(self.app.link.tx)
        self.panel.align_heading()
        self.assertEqual(self.panel.heading, 0.7)
        self.assertEqual(self.panel.rpy, (0.2, -0.3, 0.7))
        self.assertEqual(self.app.status, before)
        self.assertEqual(self.app.calibration.export_record(), calibration)
        self.assertEqual(bytes(self.app.link.tx), queue)
        self.assertIn("+40.11", self.panel.values.get()) #Reported yaw was not zeroed.

    def test_stale_or_invalid_orientation_freezes_last_pose(self):
        signature = self.panel.signature
        for field, value in (("state", "RETRY_WAIT"), ("mounting_verified", False),
                             ("body_orientation_quality", "INVALID_VALUE"), ("body_rpy_rad", [None]*3)):
            saved = copy.deepcopy(self.app.status)
            self.app.status[field] = value
            self.panel.refresh()
            self.assertFalse(self.panel.live)
            self.assertEqual(self.panel.signature, signature)
            self.assertEqual(str(self.panel.align_button["state"]), "disabled")
            self.app.status = saved
            self.panel.refresh()
            self.assertTrue(self.panel.live)
        self.app.status["orientation"]["fresh"] = False
        self.panel.refresh()
        self.assertFalse(self.panel.live)
        self.assertEqual(self.panel.signature, signature)

    def test_pc_timeout_and_disconnect_are_not_live(self):
        signature = self.panel.signature
        self.app.last_rx = time.monotonic()-10
        self.panel.refresh()
        self.assertFalse(self.panel.live)
        self.panel.align_heading()
        self.assertIsNone(self.panel.heading)
        self.assertEqual(self.panel.signature, signature)
        self.app.last_rx = time.monotonic()
        self.panel.refresh()
        self.assertTrue(self.panel.live)
        self.app.link.close()
        self.panel.refresh()
        self.assertFalse(self.panel.live)

    def test_reset_or_new_session_clears_display_heading(self):
        self.panel.align_heading()
        self.assertIsNotNone(self.panel.heading)
        self.app.status["reference_epoch"] += 1
        self.panel.refresh()
        self.assertIsNone(self.panel.heading)
        self.assertIn("changed", self.panel.heading_note.get())
        self.panel.align_heading()
        self.app.session = "another-session"
        self.panel.refresh()
        self.assertIsNone(self.panel.heading)

    def test_old_firmware_geometry_only_affects_new_tab(self):
        self.message["status"].pop("chassis")
        self.app.accept_message(self.message)
        self.assertFalse(self.panel.live)
        self.assertIn("upload", self.panel.state.get())
        self.app.calibration.capture_baseline()
        self.assertIsNotNone(self.app.calibration.export_record()["baseline"])

    def test_unchanged_status_does_not_redraw_each_ui_poll(self):
        calls = []
        self.panel.canvas.draw_idle = lambda: calls.append(1)
        self.panel.refresh()
        self.panel.refresh()
        self.assertEqual(calls, [])
        self.app.status["body_rpy_rad"][0] += 0.1
        self.panel.refresh()
        self.assertEqual(len(calls), 1)


if __name__ == "__main__":
    unittest.main()
