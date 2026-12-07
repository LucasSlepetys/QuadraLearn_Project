"""AI VALIDATION ONLY: actual firmware JSON fixtures, fake link, no COM port."""
import copy
import json
from pathlib import Path
import sys
import tkinter as tk
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import crawl_test_ui as ui
import robot_ui
from walking_panel import motion_params

fixture = Path(sys.argv.pop(1))
INFO, STATUS = [json.loads(line) for line in fixture.read_text().splitlines()]


class Port:
    def write(self, data): return len(data)
    def read(self, n): return b""
    def close(self): pass
    in_waiting = 0


class CrawlUiTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        with patch.object(robot_ui, "list_ports", return_value=[]):
            self.app = ui.CrawlTestApp(self.root)
        self.app.link.port = Port()
        info = copy.deepcopy(INFO)
        info["request_command"] = "get_info"
        self.app.receive(info)
        self.app.heartbeat_confirmed = True
        self.app.receive(copy.deepcopy(STATUS))
        self.app.refresh_controls()
        self.root.update_idletasks()

    def tearDown(self):
        for timer in self.root.tk.call("after", "info"):
            self.root.after_cancel(timer)
        self.root.destroy()

    def test_defaults_and_limited_route(self):
        self.assertEqual(self.app.cycles.get(), "1")
        speed = INFO["info"]["crawl_settings"]["default_forward_m_s"]
        self.assertAlmostEqual(float(self.app.walking_panel.forward.get()), speed*1000)
        self.assertEqual(str(self.app.run_button["state"]), "normal")
        self.assertEqual(str(self.app.walking_panel.apply_button["state"]), "disabled")
        self.app.run()
        self.assertEqual(self.app.queued_action, ("run", dict(cycles=1, duration_s=0.0,
                                                            forward_m_s=speed, yaw_rate_rad_s=0), "crawl_test"))
        self.assertIn("COMPLETED_HOLD", self.app.test_text.get())
        self.assertIn("4 / 4", self.app.test_text.get())
        self.assertTrue(self.app.walking_panel.canvas.find_all())
        settings = INFO["info"]["crawl_settings"]
        self.assertIn(f"{settings['support_margin_m']*1000:g} mm", self.app.walking_panel.settings_text.get())
        self.assertIn("Shared joint command cap", self.app.walking_panel.settings_text.get())

    def test_units_bounds_and_stable_entries(self):
        settings = INFO["info"]["crawl_settings"]
        self.assertEqual(motion_params("-0.5", "0", settings), dict(forward_m_s=-.0005, yaw_rate_rad_s=0))
        with self.assertRaises(ValueError):
            motion_params(str(settings['max_stride_m']/settings['cycle_s']*1000+1), "0", settings)
        with self.assertRaises(ValueError):
            motion_params("nan", "0", settings)
        self.app.walking_panel.forward.set("0.3")
        self.app.receive(copy.deepcopy(STATUS));self.app.refresh_controls()
        self.assertEqual(self.app.walking_panel.forward.get(), "0.3")
        self.app.run()
        self.assertAlmostEqual(self.app.queued_action[1]["forward_m_s"], .0003)

    def test_stop_locks_start_and_fault_stays_visible(self):
        message = copy.deepcopy(STATUS)
        message["status"].update(state="STATE_STOPPING", ready_for_start=False)
        self.app.receive(message);self.app.refresh_controls()
        self.assertEqual(str(self.app.run_button["state"]), "disabled")
        self.assertEqual(str(self.app.walking_panel.start_button["state"]), "disabled")
        self.assertIn("RETURNING TO NOMINAL", self.app.walking_panel.action_text.get())
        self.app.receive(dict(type="reply", accepted=False, code="LOCO_SUPPORT_MARGIN"))
        self.app.receive(copy.deepcopy(STATUS));self.app.refresh_controls()
        self.assertIn("LOCO_SUPPORT_MARGIN", self.app.error.get())

    def test_incompatible_firmware_and_zero_cannot_start(self):
        self.app.walking_panel.forward.set("0")
        self.app.walking_panel.yaw.set("0")
        self.app.run()
        self.assertIsNone(self.app.queued_action)
        self.assertIn("nonzero", self.app.error.get())
        self.app.info["crawl_test_settings"].pop("finish_action")
        self.app.refresh_controls()
        self.assertEqual(str(self.app.run_button["state"]), "disabled")
        self.app.run()
        self.assertIsNone(self.app.queued_action)
        self.assertIn("Upload", self.app.error.get())

    def test_active_attempt_allows_motion_update_and_shows_landing(self):
        message = copy.deepcopy(STATUS)
        message["status"].update(state="STATE_WALKING", start_active=True)
        message["status"]["crawl_test"].update(armed=True, result="RUNNING")
        self.app.receive(message);self.app.refresh_controls()
        self.assertEqual(str(self.app.walking_panel.apply_button["state"]), "normal")
        self.assertEqual(str(self.app.run_button["state"]), "disabled")
        message["status"].update(state="STATE_PAUSING")
        message["status"]["crawl_test"].update(armed=False, landing=True, result="LANDING_TO_HOLD")
        self.app.receive(message);self.app.refresh_controls()
        self.assertIn("LANDING TO HOLD", self.app.walking_panel.action_text.get())
        self.assertEqual(str(self.app.run_button["state"]), "disabled")
        self.assertEqual(str(self.app.walking_panel.apply_button["state"]), "disabled")

    def test_zero_and_stop_use_production_api(self):
        self.app.walking_panel.zero()
        self.assertEqual(self.app.queued_action, ("set_motion", dict(forward_m_s=0.0, yaw_rate_rad_s=0.0)))
        self.app.queued_action = None
        self.app.refresh_controls()
        self.app.walking_panel.stop_button.invoke()
        self.assertEqual(self.app.queued_action, ("stop", None))

    def test_export_history_marks_truncation(self):
        self.app.history = [];self.app.history_limit = 3
        for n in range(5):
            self.app.record("received", dict(n=n))
        self.assertEqual(len(self.app.history), 3)
        self.assertEqual(self.app.history_dropped, 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
