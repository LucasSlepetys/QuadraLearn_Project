"""AI VALIDATION ONLY: fake serial/window checks; no COM port is opened.
Optional --firmware-fixture consumes the actual C++ bench's JSON reply.
Optional --plot-image saves the synthetic/test pose for visual inspection.
"""
import argparse
import copy
import json
import sys
import time
import tkinter as tk
import unittest
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import leg_visualization_ui as ui
from serial_link import SerialLink


def example():
    # Synthetic display coordinates only; never used as robot settings.
    return dict(version=1, type="reply", module="leg_visualization", session=123, id=1,
                accepted=True, code="OK", status=dict(
                    leg="FR", now_us=200000, live=True, code="OK", affected_joint=-1,
                    q_rad=[.1, -.4, .8], quality=["VALID"]*3, sampled_at_us=[160000]*3,
                    points_B_m=dict(H=[.1,-.1,0], P=[.1,-.12,-.01], K=[.05,-.13,-.08], F=[.1,-.14,-.15]),
                    settings=dict(display_period_us=100000, max_feedback_age_us=250000, stream_timeout_us=1000000, pwm_available=False),
                    geometry=dict(ball_radius_m=.02, plot_min_B_m=[-.1,-.3,-.2], plot_max_B_m=[.3,.1,.2])))


MESSAGE = example()


class FakePort:
    def __init__(self):
        self.output = bytearray()
        self.is_closed = False
    @property
    def in_waiting(self): return 0
    def read(self, _n): return b""
    def write(self, data): self.output.extend(data); return len(data)
    def close(self): self.is_closed = True


class ProtocolTests(unittest.TestCase):
    def test_module_selection_preserves_calibration_default(self):
        old = SerialLink()
        old.port = FakePort()
        old.request("get_status")
        self.assertEqual(json.loads(old.tx)["module"], "calibration")
        self.assertEqual(old.feed((json.dumps(MESSAGE)+"\n").encode()), [])
        new = SerialLink(module="leg_visualization")
        new.port = FakePort()
        new.request("select_leg", {"leg":"FR"})
        self.assertEqual(json.loads(new.tx)["module"], "leg_visualization")
        data = copy.deepcopy(MESSAGE)
        data["id"] = new.pending[0]
        received = new.feed((json.dumps(data)+"\n").encode())
        self.assertEqual(len(received), 1)
        self.assertIsNone(new.pending)
        self.assertEqual(received[0]["status"]["leg"], "FR")


class WindowTests(unittest.TestCase):
    def setUp(self):
        self.port_names = ["COM8", "COM12"]
        ports = patch.object(ui, "list_ports", side_effect=lambda: list(self.port_names))
        ports.start()
        self.addCleanup(ports.stop)
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = ui.LegVisualizationApp(self.root)
        self.root.after_cancel(self.app.timer)
        self.app.link.port = FakePort()
        self.app.leg.set("FR")
        self.app.select_leg()
        self.message = copy.deepcopy(MESSAGE)

    def tearDown(self):
        self.root.update_idletasks()  # Finish queued drawing before destroying each test window.
        self.app.close()

    def test_port_names_and_refresh_preserve_or_replace_selection(self):
        # The shared helper returns strings, not pyserial port objects.
        self.assertEqual(tuple(self.app.ports["values"]), ("COM8", "COM12"))
        self.assertEqual(self.app.port.get(), "COM8")
        self.app.port.set("COM12")
        self.app.refresh_ports()
        self.assertEqual(self.app.port.get(), "COM12")
        self.port_names[:] = ["COM8"]
        self.app.refresh_ports()
        self.assertEqual(self.app.port.get(), "COM8")
        self.port_names.clear()
        self.app.refresh_ports()
        self.assertEqual(self.app.port.get(), "")
        self.assertFalse(self.app.ports["values"])

    def test_live_draws_firmware_points_without_extra_transform(self):
        self.app.handle_message(self.message)
        self.assertTrue(self.app.plot.live)
        data = self.app.plot.bone.get_data_3d()
        for axis in range(3):
            expected = [self.message["status"]["points_B_m"][p][axis]*1000 for p in ("H","P","K","F")]
            self.assertEqual(list(data[axis]), expected)
        self.assertAlmostEqual(self.app.plot.radius_mm, self.message["status"]["geometry"]["ball_radius_m"]*1000)
        self.assertIn("LIVE", self.app.status.get())

    def test_invalid_frame_keeps_last_pose_and_recovers(self):
        self.app.handle_message(self.message)
        before = [list(v) for v in self.app.plot.bone.get_data_3d()]
        bad = copy.deepcopy(self.message)
        bad["type"] = "status"
        bad["status"].update(live=False, code="READ_ERROR", affected_joint=2, points_B_m=None)
        bad["status"]["quality"][2] = "READ_ERROR"
        self.app.handle_message(bad)
        self.assertFalse(self.app.plot.live)
        self.assertEqual([list(v) for v in self.app.plot.bone.get_data_3d()], before)
        self.assertIn("Knee pitch", self.app.status.get())
        self.app.handle_message(self.message)
        self.assertTrue(self.app.plot.live)

    def test_change_leg_clears_previous_pose_and_ignores_old_reply(self):
        self.app.handle_message(self.message)
        self.app.leg.set("RL")
        self.app.select_leg()
        self.app.handle_message(self.message)  # FR's old reply cannot become an RL pose.
        self.assertFalse(self.app.plot.has_pose)
        self.assertEqual(len(self.app.plot.bone.get_data_3d()[0]), 0)
        self.assertIsNone(self.app.confirmed_leg)

    def test_no_live_pose_before_geometry_reply(self):
        m = copy.deepcopy(self.message)
        m["type"] = "status"
        self.app.handle_message(m)
        self.assertFalse(self.app.plot.has_pose)

    def test_silence_marks_last_drawing_not_live(self):
        self.app.handle_message(self.message)
        self.app.request_at = None
        self.app.last_message_at = time.monotonic() - self.app.stream_timeout_s - .1
        self.app.poll()
        self.assertFalse(self.app.plot.live)
        self.assertIn("no recent telemetry", self.app.status.get())

    def test_disconnect_and_reboot_do_not_claim_live_data(self):
        self.app.handle_message(self.message)
        changed = copy.deepcopy(self.message)
        changed["session"] += 1
        self.app.handle_message(changed)
        self.assertFalse(self.app.link.connected)
        self.assertFalse(self.app.plot.live)
        self.assertIn("restarted", self.app.error.get())

    def test_rejection_persists_without_retries(self):
        self.app.handle_message(self.message)
        rejected = copy.deepcopy(self.message)
        rejected.update(accepted=False, code="INVALID_LEG")
        self.app.handle_message(rejected)
        self.assertFalse(self.app.link.connected)
        self.assertIsNone(self.app.request_at)
        self.assertIn("INVALID_LEG", self.app.error.get())

    def test_nonfinite_point_does_not_replace_valid_plot(self):
        self.app.handle_message(self.message)
        bad = copy.deepcopy(self.message)
        bad["status"]["points_B_m"]["F"][0] = float("nan")
        before = [list(v) for v in self.app.plot.bone.get_data_3d()]
        with self.assertRaises(ValueError):
            self.app.handle_message(bad)
        self.assertEqual([list(v) for v in self.app.plot.bone.get_data_3d()], before)


def main():
    global MESSAGE
    parser = argparse.ArgumentParser()
    parser.add_argument("--firmware-fixture", type=Path)
    parser.add_argument("--plot-image", type=Path)
    args = parser.parse_args()
    if args.firmware_fixture:
        MESSAGE = json.loads(args.firmware_fixture.read_text())
    suite = unittest.TestSuite([unittest.defaultTestLoader.loadTestsFromTestCase(c) for c in (ProtocolTests, WindowTests)])
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        raise SystemExit(1)
    if args.plot_image:
        root = tk.Tk()
        root.withdraw()
        app = ui.LegVisualizationApp(root)
        app.leg.set("FR")
        app.select_leg()
        app.handle_message(copy.deepcopy(MESSAGE))
        root.update_idletasks()
        app.plot.figure.savefig(args.plot_image, dpi=120)
        app.close()
    print("AI HOST PASS: Python display and selectable protocol; no physical serial port opened.")


if __name__ == "__main__":
    main()
