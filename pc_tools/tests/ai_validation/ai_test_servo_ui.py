"""AI VALIDATION ONLY: optional/removable Tk/protocol tests. Never opens a COM port."""
import copy
import json
from pathlib import Path
import sys
import time
import tkinter as tk
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import servo_test_ui as ui
from serial_link import SerialLink

FIXTURES = []
if "--fixture" in sys.argv:
    at = sys.argv.index("--fixture")
    FIXTURES = [json.loads(line) for line in Path(sys.argv[at+1]).read_text().splitlines()]
    del sys.argv[at:at+2]


class FakePort:
    def close(self): pass
    def write(self, data): return len(data)
    def read(self, size): return b""
    @property
    def in_waiting(self): return 0


class WindowTests(unittest.TestCase):
    def setUp(self):
        if not FIXTURES:
            self.skipTest("Supply --fixture produced by ai_test_servo_output.ps1.")
        ui.list_ports = lambda: ["MOCK_PORT"]
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = ui.ServoTestApp(self.root)
        self.app.link.port = FakePort()
        self.root.update_idletasks()

    def tearDown(self):
        if hasattr(self, "app"):
            self.app.close()

    def message(self, state="HOLDING"):
        records = [r for r in FIXTURES if r["status"].get("state") == state]
        self.assertTrue(records)
        return copy.deepcopy(records[-1])

    def test_all_real_firmware_records_render(self):
        for record in FIXTURES:
            self.app.apply_message(copy.deepcopy(record))
        self.assertEqual(len(self.app.table.get_children()), 12)
        self.assertIn("MOCK_PORT", self.app.ports["values"])

    def test_hardware_settings_supply_step_and_limits(self):
        m = self.message()
        m["status"]["settings"].update(step_deg=7, max_step_deg=12, speed_deg_s=4)
        self.app.apply_message(m)
        self.assertEqual(float(self.app.step_var.get()), 7)
        self.assertIn("12 deg", self.app.settings_text.get())
        self.assertIn("4 deg/s", self.app.settings_text.get())
        #The UI uses firmware settings; no hidden Python movement limit.
        self.app.step_var.set("11")
        self.app.move(1)
        request = json.loads(self.app.link.tx)
        self.assertEqual(request["params"]["delta_deg"], 11)
        self.assertEqual(request["module"], "servo_test")

    def test_selection_and_error_survive_telemetry(self):
        m = self.message()
        self.app.apply_message(m)
        self.app.table.selection_set("3:2")
        self.app.select_row()
        self.app.error.set("Keep this readable")
        m["type"] = "status"
        m["status"]["last_error"] = ""
        self.app.apply_message(m)
        self.assertEqual(self.app.table.selection(), ("3:2",))
        self.assertEqual(self.app.leg_var.get(), "RR")
        self.assertEqual(self.app.joint_var.get(), "Knee pitch")
        self.assertEqual(self.app.error.get(), "Keep this readable")

    def test_whole_hold_does_not_queue_movements(self):
        self.app.apply_message(self.message())
        self.app.link.pending = (55, "move_by", time.monotonic())
        self.app.refresh_controls()
        self.assertTrue(self.app.plus_button.instate(["disabled"]))
        self.assertTrue(self.app.hold_button.instate(["!disabled"]))
        self.assertTrue(self.app.disable_button.instate(["!disabled"]))

    def test_background_read_does_not_blink_movement_controls(self):
        self.app.apply_message(self.message())
        self.app.link.pending = (55, "heartbeat", time.monotonic())
        self.app.refresh_controls()
        self.assertTrue(self.app.plus_button.instate(["!disabled"]))
        self.app.move(1)
        self.assertEqual(self.app.queued_action[0], "move_by")
        self.assertTrue(self.app.plus_button.instate(["disabled"]))
        self.app.request("hold", urgent=True)
        self.assertIsNone(self.app.queued_action)
        self.assertEqual(self.app.link.pending[1], "hold")

    def test_urgent_preserves_partial_json_framing(self):
        link = ui.ServoTestLink()
        link.port = FakePort()
        link.request("get_status")
        sent = bytes(link.tx[:31])
        del link.tx[:31]
        link.urgent("disable_pwm")
        messages = [json.loads(line) for line in (sent+bytes(link.tx)).splitlines()]
        self.assertEqual([m["command"] for m in messages], ["get_status", "disable_pwm"])
        self.assertEqual(link.pending[1], "disable_pwm")
        link.close()

    def test_reconnect_read_and_paused_status_never_command_motion(self):
        m = self.message()
        m["status"]["pc_paused"] = True
        self.app.apply_message(m)
        self.assertIn("new explicit move", self.app.info.get())
        self.assertEqual(bytes(self.app.link.tx), b"")
        self.assertIsNone(self.app.queued_action)

    def test_feedback_warning_keeps_move_available(self):
        m = self.message()
        for row in m["status"]["joints"]:
            row["fresh"] = False
        self.app.apply_message(m)
        self.assertIn("PWM unchanged", self.app.warning.get())
        self.assertTrue(self.app.plus_button.instate(["!disabled"]))

    def test_wrong_session_cancels_waiting_operator_request(self):
        m = self.message()
        self.app.apply_message(m)
        self.app.queued_action = ("move_by", {})
        m["status"]["session"] += 1
        self.app.apply_message(m)
        self.assertIsNone(self.app.queued_action)
        #No enable is sent on a reset; the displayed firmware status remains authoritative.
        self.assertEqual(bytes(self.app.link.tx), b"")

    def test_original_calibration_link_is_unchanged(self):
        self.assertEqual(SerialLink().module, "calibration")
        link = ui.ServoTestLink()
        m = self.message()
        m["type"] = "status"
        wire = (json.dumps(m)+"\n").encode()
        self.assertEqual(link.feed(wire[:57]), [])
        self.assertEqual(len(link.feed(wire[57:])), 1)
        self.assertEqual(SerialLink().feed(wire), [])


if __name__ == "__main__":
    unittest.main()
