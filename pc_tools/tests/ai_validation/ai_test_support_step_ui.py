"""AI VALIDATION ONLY: mocked link and firmware-produced fixtures; never opens a COM port."""
import copy
import json
import math
from pathlib import Path
import sys
import tkinter as tk
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import support_step_ui as ui
import robot_ui

FIXTURE_PATH = Path(sys.argv.pop(1))
MESSAGES = [json.loads(line) for line in FIXTURE_PATH.read_text().splitlines()]
INFO = next(m for m in MESSAGES if "info" in m)
STATUS = next(m for m in MESSAGES if m.get("type") == "status")


class Port:
    def write(self, data): return len(data)
    def read(self, n): return b""
    def close(self): pass
    in_waiting = 0


class SupportUiTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        with patch.object(robot_ui, "list_ports", return_value=[]):
            self.app = ui.SupportStepApp(self.root)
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

    def test_defaults_and_stable_tuning(self):
        self.assertEqual(self.app.leg.get(), "FR")
        self.assertEqual(float(self.app.fields["swing_lift_m"].get()), INFO["info"]["settings"]["swing_lift_m"]*1000)
        self.app.fields["swing_lift_m"].set("25")
        self.app.receive(copy.deepcopy(STATUS))
        self.assertEqual(self.app.fields["swing_lift_m"].get(), "25")
        self.app.attempt(True)
        self.assertIsNone(self.app.queued_action)
        self.assertIn("Apply the edited tuning", self.app.error.get())
        self.app.apply_tuning()
        command, params, module = self.app.queued_action
        self.assertEqual((module, command), ("support_step", "apply_settings"))
        self.assertEqual(params["swing_lift_m"], .025)
        wire = dict(version=1, type="request", id=4294967295, module=module, command=command, params=params)
        length = len(json.dumps(wire, separators=(",", ":"))) + 1
        print("Typical tuning request:", length, "bytes")
        self.assertLess(length, 1024)

    def test_shared_tuning_refreshes_walking_without_changing_speed_entry(self):
        self.app.walking_panel.forward.set("14")
        values = copy.deepcopy(self.app.accepted_settings)
        values["margin_m"] = .024
        self.app.receive(dict(type="reply", accepted=True, code="LOCO_OK", module="support_step",
                              request_command="apply_settings", settings=values))
        self.assertEqual(self.app.queued_action, ("get_info", {}, "system"))
        info = copy.deepcopy(INFO)
        info["request_command"] = "get_info"
        info["info"]["settings"] = values
        info["info"]["crawl_settings"]["support_margin_m"] = .024
        self.app.receive(info)
        self.app.refresh_controls()
        self.assertIn("margin 24 mm", self.app.walking_panel.settings_text.get())
        self.assertEqual(self.app.walking_panel.forward.get(), "14")

    def test_units_bounds_and_per_leg_trim(self):
        self.app.fields["trim_left_m"].set("12.5")
        self.assertEqual(self.app.params()["trim_left_m"], .0125)
        self.app.fields["swing_lift_m"].set("1000")
        with self.assertRaises(ValueError): self.app.params()
        self.app.fields["swing_lift_m"].set("nan")
        with self.assertRaises(ValueError): self.app.params()
        self.app.accepted_settings["trim_left_m"] = [.001, .002, .003, .004]
        self.app.leg.set("RR")
        self.app.load_trims()
        self.assertEqual(self.app.fields["trim_left_m"].get(), "4")

    def test_trial_routing_and_posture_lock(self):
        self.app.attempt(False)
        self.assertEqual(self.app.queued_action, ("preview", {"leg": "FR", "mode": "shift_only"}, "support_step"))
        self.app.tick()
        self.assertEqual(self.app.link.pending[1:3], ("support_step", "preview"))
        m = copy.deepcopy(STATUS)
        m["status"]["support_step"].update(busy=True, phase="CHECKING", result="IN_PROGRESS")
        self.app.receive(m)
        self.app.refresh_controls()
        self.assertEqual(str(self.app.apply_button["state"]), "disabled")
        self.assertEqual(str(self.app.stop_trial_button["state"]), "normal")
        self.assertEqual(str(self.app.disable_button["state"]), "normal")

    def test_explicit_recovery_and_persistent_error(self):
        m = copy.deepcopy(STATUS)
        s = m["status"]
        s["state"] = "STATE_FAULT_HOLD"
        s["support_step"].update(paused=True, busy=False, phase="PAUSED", result="FAILED", code="LOCO_IMU_STALE", request_id=55)
        self.app.receive(m)
        self.app.refresh_controls()
        self.assertEqual(str(self.app.apply_button["state"]), "disabled")
        self.assertEqual(str(self.app.recover_button["state"]), "normal")
        self.assertIn("Recover / land / hold", self.app.progress_text.get())
        self.assertIsNone(self.app.queued_action)
        error = self.app.error.get()
        self.app.receive(copy.deepcopy(STATUS))
        self.assertEqual(error, self.app.error.get())

    def test_readable_layout_and_model_drawing(self):
        self.assertGreater(len(self.app.support_canvas.find_all()), 10)
        #The stop/recovery buttons are outside the scrolling settings area.
        self.assertIs(self.app.stop_trial_button.master.master, self.app.tabs.nametowidget(self.app.tabs.tabs()[0]))
        self.assertGreater(self.app.run_button.winfo_reqwidth(), 80)

    def test_received_settings_retain_other_leg_values_for_export(self):
        values = copy.deepcopy(self.app.accepted_settings)
        values["trim_left_m"][3] = .015
        self.app.receive(dict(type="reply", accepted=True, code="LOCO_OK", module="support_step",
                              request_command="apply_settings", settings=values))
        self.assertEqual(self.app.info["settings"]["trim_left_m"][3], .015)
        self.app.error.set("persistent")
        self.app.receive(copy.deepcopy(STATUS))
        self.assertEqual(self.app.error.get(), "persistent")


if __name__ == "__main__":
    unittest.main()
