"""AI VALIDATION ONLY: optional transport/UI checks; no COM port is opened."""
import argparse
import copy
import json
import math
import pathlib
import sys
import tkinter as tk
import unittest
from unittest.mock import patch

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "robot_ui"))
import robot_link
import robot_ui

FIXTURE = None


class FakePort:
    def __init__(self):
        self.sent = bytearray()
        self.chunk = 10000
    def write(self, data):
        n = min(len(data), self.chunk)
        self.sent.extend(data[:n])
        return n
    def read(self, n):
        return b""
    @property
    def in_waiting(self):
        return 0
    def close(self):
        pass


def reply(request, **extra):
    return dict(version=1, type="reply", id=request["id"], module=request["module"],
                accepted=True, code="COMM_OK", **extra)


class LinkTests(unittest.TestCase):
    def setUp(self):
        self.link = robot_link.RobotLink()
        self.link.port = FakePort()

    def test_fragmented_reply_without_status(self):
        request = self.link.request("system", "heartbeat")
        raw = (json.dumps(reply(request)) + "\n").encode()
        self.assertEqual(self.link.feed(raw[:12]), [])
        self.assertIsNotNone(self.link.pending)
        messages = self.link.feed(raw[12:])
        self.assertIsNone(self.link.pending)
        self.assertEqual(messages[0]["request_command"], "heartbeat")

    def test_status_does_not_complete_request(self):
        self.link.request("locomotion", "prepare")
        raw = b'{"version":1,"type":"status","module":"locomotion","status":{}}\n'
        self.assertEqual(len(self.link.feed(raw)), 1)
        self.assertIsNotNone(self.link.pending)

    def test_only_one_normal_request_and_no_nonfinite_values(self):
        self.link.request("locomotion", "get_status")
        with self.assertRaises(RuntimeError):
            self.link.request("locomotion", "prepare")
        self.link.pending = None
        with self.assertRaises(ValueError):
            self.link.request("locomotion", "set_posture", {"height_m": float("nan")})

    def test_disable_discards_unsent_prepare(self):
        self.link.request("locomotion", "prepare")
        self.link.request("locomotion", "disable_pwm", urgent=True)
        self.link.poll()
        messages = [json.loads(line) for line in self.link.port.sent.splitlines()]
        self.assertEqual([m["command"] for m in messages], ["disable_pwm"])

    def test_disable_finishes_partially_sent_line(self):
        self.link.port.chunk = 8
        self.link.request("locomotion", "prepare")
        self.link.poll()
        self.link.request("locomotion", "disable_pwm", urgent=True)
        for _ in range(100):
            self.link.poll()
        messages = [json.loads(line) for line in self.link.port.sent.splitlines()]
        self.assertEqual([m["command"] for m in messages], ["prepare", "disable_pwm"])

    def test_timeout_closes_without_replay(self):
        with patch.object(robot_link.time, "monotonic", return_value=0):
            self.link.request("locomotion", "prepare")
        with patch.object(robot_link.time, "monotonic", return_value=10):
            with self.assertRaises(TimeoutError):
                self.link.poll()
        self.assertFalse(self.link.connected)
        self.assertEqual(len(self.link.frames), 0)

    def test_conversion_and_error_details(self):
        p = robot_ui.posture_from_entries("160.8", "5", "-3")
        self.assertAlmostEqual(p["height_m"], .1608)
        self.assertAlmostEqual(p["roll_rad"], math.radians(5))
        with self.assertRaises(ValueError):
            robot_ui.posture_from_entries("nan", "0", "0")
        message = dict(code="LOCO_JOINT_LIMIT", details=dict(leg=0, joint=1,
                       has_angle_details=True, angle_rad=.2, minimum_rad=-1, maximum_rad=.1))
        self.assertIn("FL hip pitch", robot_ui.describe_result(message))


@unittest.skipIf(FIXTURE is None, "A firmware-produced status fixture is supplied by the runner.")
class UiTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        with patch.object(robot_ui, "list_ports", return_value=[]):
            self.app = robot_ui.RobotApp(self.root)
        self.app.link.port = FakePort()
        self.app.info = dict(heartbeat_interval_us=250000, heartbeat_timeout_us=1500000,
                             status_period_us=200000)
        self.app.heartbeat_confirmed = True
        self.app.receive(copy.deepcopy(FIXTURE))
        self.root.update_idletasks()

    def tearDown(self):
        for timer in self.root.tk.call("after", "info"):
            self.root.after_cancel(timer)
        self.root.destroy()

    def test_actual_wire_snapshot_and_stable_entries(self):
        self.assertEqual(float(self.app.height.get()), FIXTURE["status"]["requested_posture"]["height_m"]*1000)
        self.app.height.set("155")
        self.app.receive(copy.deepcopy(FIXTURE))
        self.assertEqual(self.app.height.get(), "155")
        self.assertEqual(self.app.operations.item("prepare", "values")[2], "OP_IN_PROGRESS")

    def test_error_stays_visible_through_good_status(self):
        self.app.receive(dict(type="reply", accepted=False, code="LOCO_FEEDBACK_INVALID",
                              details=dict(leg=3, joint=2)))
        self.app.receive(copy.deepcopy(FIXTURE))
        self.assertIn("RR knee pitch", self.app.error.get())

    def test_operator_request_not_starved_by_due_heartbeat(self):
        self.app.last_heartbeat_sent = 0
        self.app.queued_action = ("get_status", None)
        self.app.tick()
        self.assertEqual(self.app.link.pending[2], "get_status")

    def test_restart_requires_new_connection(self):
        changed = copy.deepcopy(FIXTURE)
        changed["status"]["boot_id"] += 1
        with self.assertRaises(RuntimeError):
            self.app.receive(changed)

    def standing(self, fault=None):
        message = copy.deepcopy(FIXTURE)
        s = message["status"]
        s.update(state="STATE_STANDING", floor_confirmed=True, prepared=True, start_active=False,
                 pwm_state="PWM_ENABLED", planned_posture_valid=True, problem=[])
        s["crawl"].update(valid=True, all_feet_down=True)
        s["planned_posture"] = dict(height_m=0.162, roll_rad=.02, pitch_rad=0)
        self.app.info["grounded_posture_available"] = True
        if fault:
            s["state"] = "STATE_FAULT_HOLD"
            s["problem"] = [dict(code=fault, severity="FAULT")]
        self.app.receive(message)
        self.app.refresh_controls()

    def test_grounded_apply_and_planned_display(self):
        self.standing()
        self.assertEqual(str(self.app.apply_button["state"]), "normal")
        self.assertIn("162.00", self.app.planned_text.get())
        self.app.height.set("165")
        self.app.apply_posture()
        self.assertEqual(self.app.queued_action, ("set_posture", dict(height_m=.165, roll_rad=0, pitch_rad=0)))

    def test_attitude_panel_and_retained_sensor_reason(self):
        self.standing()
        message = copy.deepcopy(FIXTURE)
        s = message["status"]
        s.update(state="STATE_FAULT_HOLD", floor_confirmed=True, prepared=True,
                 planned_posture_valid=True, pwm_state="PWM_ENABLED", timestamp_us=1000000, update_seq=22,
                 problem=[dict(code="LOCO_IMU_STALE", severity="FAULT")])
        s["crawl"].update(valid=True, all_feet_down=True)
        self.app.info["attitude_settings"] = dict(kp=[.5,.5], kd_s=[.04,.04], ki_per_s=[0,0],
            max_imu_age_us=150000, max_correction_rad=[.1,.1], max_rate_rad_s=[.08,.08])
        s["attitude"]=dict(enabled=True, active=False, recovery_required=True, limited=False,
            reference_posture=dict(height_m=.16, roll_rad=.02, pitch_rad=0),
            measured_roll=dict(value_rad=.03, quality="VALID", sampled_at_us=990000),
            measured_pitch=dict(value_rad=-.01, quality="VALID", sampled_at_us=990000),
            gyro_quality="VALID", gyro_sampled_at_us=830000, correction_rad=[-.005,.005],
            p_rad=[-.005,.005], d_rad=[0,0], i_rad=[0,0], limit_flags=[0,0])
        s["last_fault"]=dict(valid=True, occurred_at_us=1000000, code="LOCO_IMU_STALE",
            imu=dict(stream="gyro", cause="STALE", sampled_at_us=830000, maximum_age_us=150000))
        self.app.receive(message)
        self.assertIn("gyro / STALE", self.app.error.get())
        self.assertIn("170 ms", self.app.error.get())
        self.assertIn("150 ms", self.app.error.get())
        self.assertIn("PAUSED", self.app.attitude_panel.mode.get())
        row=self.app.attitude_panel.rows.item("roll", "values")
        self.assertEqual(row[3], "+1.72")
        self.assertEqual(row[7], "+0.00")
        self.assertIsNone(self.app.queued_action)
        self.app.attitude_panel.master.select(self.app.attitude_panel)
        self.root.geometry("1000x780")
        self.root.update_idletasks()
        self.assertGreater(self.app.attitude_panel.canvas.winfo_reqheight(), 50)
        self.app.refresh_controls()
        self.assertEqual(str(self.app.apply_button["state"]), "normal")
        self.app.error.set("No errors.")
        self.app.receive(message)
        self.assertIsNone(self.app.queued_action)
        self.assertEqual(self.app.status["state"], "STATE_FAULT_HOLD")

    def test_only_recoverable_fault_allows_fresh_grounded_request(self):
        self.standing("LOCO_CONTROL_LINK_LOST")
        self.assertEqual(str(self.app.apply_button["state"]), "normal")
        self.assertIn("Stop / return to nominal", self.app.progress_text.get())
        for code in ("LOCO_IMU_INVALID", "LOCO_IMU_STALE"):
            self.standing(code)
            self.assertEqual(str(self.app.apply_button["state"]), "normal")
        self.standing("LOCO_TIMING_ERROR")
        self.assertEqual(str(self.app.apply_button["state"]), "disabled")
        self.assertEqual(str(self.app.disable_button["state"]), "normal")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--fixture")
    args = parser.parse_args()
    if args.fixture:
        FIXTURE = json.loads(pathlib.Path(args.fixture).read_text())
        UiTests.__unittest_skip__ = False
    unittest.main(argv=[sys.argv[0]], verbosity=2)
