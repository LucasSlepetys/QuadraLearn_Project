"""AI VALIDATION ONLY: optional hidden-window tests; never opens a physical port."""
import argparse
import copy
import json
from pathlib import Path
import sys
import time
import tkinter as tk
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import servo_test_ui as pwm
import leg_visualization_ui as leg

SERVO = LEG = None
IMAGE = None


class FakePort:
    def close(self): pass
    def write(self, data): return len(data)
    def read(self, size): return b""
    @property
    def in_waiting(self): return 0


class OffsetWindows(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = None
        pwm.list_ports = leg.list_ports = lambda: ["MOCK_PORT"]

    def tearDown(self):
        self.root.update_idletasks()
        self.app.close()

    def servo(self):
        self.app = pwm.ServoTestApp(self.root)
        self.app.link.port = FakePort()
        self.app.apply_message(copy.deepcopy(SERVO))
        return self.app

    def visualization(self):
        self.app = leg.LegVisualizationApp(self.root)
        self.root.after_cancel(self.app.timer)
        self.app.link.port = FakePort()
        self.app.leg.set(LEG["status"]["leg"])
        self.app.handle_message(copy.deepcopy(LEG))
        return self.app

    def test_apply_sends_both_values_and_current_reference(self):
        app = self.servo()
        app.offset_panel.feedback.set("0.04")
        app.offset_panel.pwm.set("-20")
        app.offset_panel.submit()
        sent = json.loads(app.link.tx)
        self.assertEqual(sent["command"], "set_s14_offsets")
        self.assertEqual(sent["params"]["feedback_V"], 0.04)
        self.assertEqual(sent["params"]["pwm_us"], -20)
        self.assertEqual(sent["params"]["session"], SERVO["status"]["session"])
        self.assertEqual(sent["params"]["control_epoch"], SERVO["status"]["control_epoch"])
        self.assertNotIn("enable_hold", str(app.link.tx))

    def test_live_status_does_not_replace_user_typing(self):
        app = self.servo()
        app.offset_panel.feedback.set("0.02")
        app.offset_panel.pwm.set("-")
        for _ in range(10):
            app.apply_message(copy.deepcopy(SERVO))
        self.assertEqual(app.offset_panel.feedback.get(), "0.02")
        self.assertEqual(app.offset_panel.pwm.get(), "-")
        self.assertIn("+0 V", app.offset_panel.applied.get())

    def test_disabled_gate_keeps_explicit_disable_available(self):
        app = self.servo()
        blocked = copy.deepcopy(SERVO)
        blocked["status"]["s14_offsets"]["editable"] = False
        app.apply_message(blocked)
        self.assertTrue(app.offset_panel.apply_button.instate(["disabled"]))
        self.assertTrue(app.disable_button.instate(["!disabled"]))
        self.assertIn("Disable S14", app.offset_panel.applied.get())

    def test_rejection_keeps_values_and_explains_the_reason(self):
        app = self.servo()
        rejected = copy.deepcopy(SERVO)
        rejected.update(accepted=False, code="OFFSET_MAKES_TABLE_VOLTAGE_NEGATIVE")
        rejected["status"]["last_error"] = rejected["code"]
        app.apply_message(rejected)
        self.assertIn("table voltage negative", app.error.get())
        self.assertEqual(app.offset_panel.active, (0, 0))
        self.assertTrue(app.link.connected)

    def test_pending_heartbeat_queues_one_offset_request(self):
        app = self.servo()
        app.link.pending = (1000, "heartbeat", time.monotonic())
        app.offset_panel.feedback.set("0.03")
        app.offset_panel.pwm.set("5")
        app.offset_panel.submit()
        self.assertEqual(app.queued_action[0], "set_s14_offsets")
        self.assertEqual(app.queued_action[1]["pwm_us"], 5)
        self.assertEqual(bytes(app.link.tx), b"")

    def test_invalid_input_never_sends_a_request(self):
        app = self.servo()
        app.offset_panel.pwm.set("nan")
        app.offset_panel.submit()
        self.assertEqual(bytes(app.link.tx), b"")
        self.assertIn("finite", app.error.get())

    def test_side_view_changes_camera_only(self):
        app = self.visualization()
        before = [list(v) for v in app.plot.bone.get_data_3d()]
        app.plot.set_view(True)
        self.assertEqual(app.plot.axes.elev, 0)
        self.assertEqual(app.plot.axes.azim, -90)
        self.assertTrue(app.plot.forward_label.get_visible())
        self.assertEqual(before, [list(v) for v in app.plot.bone.get_data_3d()])
        if IMAGE:
            app.plot.figure.savefig(IMAGE, dpi=120)
        app.plot.set_view(False)
        self.assertEqual(app.plot.axes.elev, 20)
        self.assertFalse(app.plot.forward_label.get_visible())
        self.assertEqual(bytes(app.link.tx), b"")

    def test_visualization_reset_preserves_current_pwm_value(self):
        app = self.visualization()
        m = copy.deepcopy(LEG)
        m["status"]["s14_offsets"].update(feedback_V=0.05, pwm_us=-20)
        app.handle_message(m)
        app.offset_panel.reset()
        request = json.loads(app.link.tx)
        self.assertEqual(request["params"]["feedback_V"], 0)
        self.assertEqual(request["params"]["pwm_us"], -20)
        self.assertTrue(app.offset_panel.pwm_entry.instate(["readonly"]))

    def test_visualization_rejected_offset_keeps_connection_and_pose(self):
        app = self.visualization()
        rejected = copy.deepcopy(LEG)
        rejected.update(accepted=False, command="set_s14_offsets", code="OFFSET_INVALIDATES_HOME_OTHER_OR_LIMITS")
        app.handle_message(rejected)
        self.assertTrue(app.link.connected)
        self.assertTrue(app.plot.live)
        self.assertIn("HOME/OTHER", app.error.get())

    def test_explicit_reset_requests_zero_without_sending_pwm(self):
        app = self.servo()
        m = copy.deepcopy(SERVO)
        m["status"]["s14_offsets"].update(feedback_V=0.05, pwm_us=20)
        app.apply_message(m)
        app.offset_panel.reset()
        request = json.loads(app.link.tx)
        self.assertEqual(request["command"], "set_s14_offsets")
        self.assertEqual(request["params"]["feedback_V"], 0)
        self.assertEqual(request["params"]["pwm_us"], 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--servo-fixture", type=Path, required=True)
    parser.add_argument("--leg-fixture", type=Path, required=True)
    parser.add_argument("--plot-image", type=Path)
    args = parser.parse_args()
    SERVO = next(json.loads(line) for line in args.servo_fixture.read_text().splitlines()
                 if json.loads(line)["status"].get("state") == "DISABLED")
    LEG = json.loads(args.leg_fixture.read_text())
    IMAGE = args.plot_image
    unittest.main(argv=[sys.argv[0]], verbosity=2)
