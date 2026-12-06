"""AI VALIDATION ONLY: optional/removable window/protocol checks; no COM port is opened."""
import copy
import json
from pathlib import Path
import sys
import tkinter as tk
import unittest
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import imu_test_ui as ui
from imu_calibration_panel import CalibrationRecord
from serial_link import SerialLink

FIXTURE = None
if "--fixture" in sys.argv:
    position = sys.argv.index("--fixture")
    FIXTURE = json.loads(Path(sys.argv[position + 1]).read_text(encoding="utf-8"))
    del sys.argv[position:position + 2]


class ImuWindowChecks(unittest.TestCase):
    def setUp(self):
        if FIXTURE is None:
            self.skipTest("Pass --fixture from ai_test_imu.ps1 to check firmware-to-window compatibility.")
        ui.list_ports = lambda: ["MOCK_PORT"]
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = ui.ImuTestApp(self.root)
        self.root.update_idletasks()
        self.message = copy.deepcopy(FIXTURE)

    def tearDown(self):
        if hasattr(self, "app"):
            self.app.close()

    def test_real_firmware_record_and_units(self):
        self.app.accept_message(self.message)
        self.root.update_idletasks()
        self.assertIn("STREAMING", self.app.state.get())
        self.assertIn("mapping is configured", self.app.mount.get())
        self.assertTrue(self.app.values["body_rpy_rad"][3].get().startswith("LIVE"))
        self.assertIn("LIVE", self.app.values["sensor_rpy_rad"][3].get())
        self.assertEqual(ui.format_angle(3.141592653589793 / 2), "+90.00")
        self.assertFalse(self.app.link.connected)

    def test_error_survives_normal_telemetry_and_disconnect(self):
        self.app.accept_message(self.message)
        self.app.error.set("Operator-readable error")
        self.app.accept_message(self.message)
        self.assertEqual(self.app.error.get(), "Operator-readable error")
        self.app.mark_not_live("NOT LIVE — disconnected")
        for values in self.app.values.values():
            self.assertIn("NOT LIVE", values[3].get())

    def test_bad_values_are_rejected(self):
        bad = copy.deepcopy(self.message["status"])
        bad["sensor_rpy_rad"][0] = float("nan")
        with self.assertRaises(ValueError):
            ui.validate_status(bad)
        bad = copy.deepcopy(self.message["status"])
        bad["settings"]["stream_timeout_us"] = 0
        with self.assertRaises(ValueError):
            ui.validate_status(bad)

    def test_flag_mismatch_is_explained_and_keeps_save_unconfirmed(self):
        m = copy.deepcopy(self.message)
        s = m["status"]
        s["problem_count"] += 1
        s["last_problem"] = "CALIBRATION_COMMAND_FAILED"
        s["calibration"].update(action="CONFIGURE", result="SETTINGS_MISMATCH", sensor_status=0, settings_known=True)
        s["calibration"]["requested_profile"]["on_table_gyroscope"] = True
        s["calibration"]["settings"]["on_table_gyroscope"] = False
        self.app.accept_message(m)
        self.assertIn("on_table_gyroscope: requested True, reported False", self.app.error.get())
        self.assertIn("STREAMING", self.app.state.get())
        self.app.calibration.record.baseline(m["session"], s)
        with self.assertRaises(ValueError):
            self.app.calibration.record.before_save(m["session"], s, True)
        self.assertIsNone(self.app.calibration.export_record()["save_receipt"])

    def test_bno085_zero_flag_allows_review_without_claiming_saved(self):
        self.message["status"]["calibration"].update(action="CONFIGURE", result="SUCCEEDED", sensor_status=0)
        self.app.accept_message(self.message)
        panel = self.app.calibration
        self.assertIn("Extra on-table flag: 0", panel.flags.get())
        self.assertIn("stationary gyro calibration is automatic", panel.flags.get())
        self.assertNotIn("stationary gyro=off", panel.flags.get())
        panel.record.baseline(self.message["session"], self.message["status"])
        panel.record.before_save(self.message["session"], self.message["status"], True)
        self.assertIsNone(panel.export_record()["save_receipt"])
        self.assertEqual(panel.export_record()["verification"], "NOT_VERIFIED")

    def test_missing_accelerometer_calibration_still_blocks_save(self):
        s = copy.deepcopy(self.message["status"])
        s["calibration"]["settings"]["accelerometer"] = False
        record = CalibrationRecord()
        record.baseline(self.message["session"], s)
        with self.assertRaises(ValueError):
            record.before_save(self.message["session"], s, True)

    def test_fragmented_json_link_does_not_change_calibration_default(self):
        link = SerialLink("imu_test")
        message = copy.deepcopy(self.message)
        message["type"] = "status"
        wire = (json.dumps(message) + "\n").encode()
        self.assertEqual(link.feed(wire[:31]), [])
        self.assertEqual(len(link.feed(wire[31:])), 1)
        self.assertEqual(SerialLink().module, "calibration")
        self.assertEqual(SerialLink().feed(wire), [])

    def test_calibration_window_records_without_motors(self):
        self.app.accept_message(self.message)
        # A fake connected port permits record controls; it never opens hardware.
        class FakePort:
            def close(self): pass
        self.app.link.port = FakePort()
        panel = self.app.calibration
        panel.capture_baseline()
        panel.reviewed.set(True)
        panel.capture_before()
        self.assertIsNone(panel.export_record()["save_receipt"])
        panel.control("save_calibration")
        outgoing = json.loads(self.app.link.tx.decode())
        self.assertEqual(outgoing["module"], "imu_test")
        self.assertEqual(outgoing["command"], "save_calibration")
        self.assertEqual(outgoing["params"], {"reviewed": True})
        self.assertEqual(panel.record.pending["action"], "SAVE")
        self.assertIsNone(panel.export_record()["save_receipt"])
        panel.interrupted("test disconnect")
        self.assertIn("unconfirmed", self.app.error.get())
        self.assertEqual(panel.export_record()["verification"], "NOT_VERIFIED")

    def test_stale_pc_readings_cannot_be_captured(self):
        self.app.accept_message(self.message)
        class FakePort:
            def close(self): pass
        self.app.link.port = FakePort()
        self.app.last_rx = time.monotonic() - 10
        with self.assertRaises(ValueError):
            self.app.calibration.capture_baseline()
        self.assertIsNone(self.app.calibration.export_record()["baseline"])


class CalibrationWorkflowChecks(unittest.TestCase):
    def setUp(self):
        if FIXTURE is None:
            self.skipTest("Supply the firmware fixture.")
        self.status = copy.deepcopy(FIXTURE["status"])
        self.session = FIXTURE["session"]
        self.record = CalibrationRecord()
        self.record.baseline(self.session, self.status)
        self.record.before_save(self.session, self.status, True)

    def message(self, result, action="SAVE", reply=True, request_id=55, operation_id=10, sensor_status=0):
        s = copy.deepcopy(self.status)
        s["calibration"].update(action=action, result=result, operation_id=operation_id, sensor_status=sensor_status)
        return {"status": s, "type": "reply" if reply else "status", "accepted": True,
                "id": request_id, "session": self.session}

    def save_success(self):
        self.record.begin("save_calibration", 55, self.session, self.status, 0)
        self.record.observe(self.message("PENDING"))
        self.assertIsNone(self.record.data["save_receipt"])
        self.record.observe(self.message("SUCCEEDED", reply=False))
        self.assertIsNotNone(self.record.data["save_receipt"])

    def test_complete_flow_requires_physical_review_and_real_restart_confirmation(self):
        self.save_success()
        self.assertEqual(self.record.data["verification"], "NOT_VERIFIED")
        with self.assertRaises(ValueError):
            self.record.after_restart(self.session, self.status, True)
        s = copy.deepcopy(self.status)
        s["reference_epoch"] += 1
        with self.assertRaises(ValueError):
            self.record.after_restart(self.session, s, False)
        self.record.after_restart(self.session, s, True)
        with self.assertRaises(ValueError):
            self.record.verify(False)
        self.record.verify(True)
        self.assertEqual(self.record.data["verification"], "OPERATOR_VERIFIED")

    def test_reset_and_failed_or_late_replies_do_not_claim_saved(self):
        for result, sensor_status in (("TIMED_OUT", -1), ("SENSOR_ERROR", 7), ("INTERRUPTED", -1)):
            with self.subTest(result=result):
                self.record.begin("save_calibration", 55, self.session, self.status, 0)
                self.record.observe(self.message("PENDING"))
                self.assertIn("unconfirmed", self.record.observe(self.message(result, reply=False, sensor_status=sensor_status)))
                self.record.observe(self.message("SUCCEEDED", reply=False))
                self.assertIsNone(self.record.data["save_receipt"])
        self.record.begin("save_calibration", 55, self.session, self.status, 0)
        m = self.message("PENDING"); m["status"]["reference_epoch"] += 1
        self.assertIn("reset", self.record.observe(m))

    def test_unmatched_reply_and_superseded_operation_do_not_claim_saved(self):
        self.record.begin("save_calibration", 55, self.session, self.status, 0)
        self.record.observe(self.message("SUCCEEDED", request_id=54))
        self.assertIsNone(self.record.data["save_receipt"])
        self.record.observe(self.message("PENDING"))
        self.assertIn("record changed", self.record.observe(self.message("SUCCEEDED", reply=False, operation_id=11)))
        self.assertIsNone(self.record.data["save_receipt"])

    def test_save_rejection_and_pc_timeout_are_not_retried(self):
        self.record.begin("save_calibration", 55, self.session, self.status, 0)
        m = self.message("IDLE"); m.update(accepted=False, code="IMU_NOT_READY")
        self.assertIn("IMU_NOT_READY", self.record.observe(m))
        self.assertIsNone(self.record.pending)
        self.record.begin("save_calibration", 56, self.session, self.status, 0)
        self.assertGreater(self.record.pending["deadline"], 0)
        self.record.fail("PC timeout")
        self.assertIsNone(self.record.pending)
        self.assertIsNone(self.record.data["save_receipt"])

    def test_accuracy_scores_do_not_replace_physical_review(self):
        self.status["orientation"]["accuracy"] = 0
        self.status["gyro"]["accuracy"] = 0
        self.record.before_save(self.session, self.status, True)
        self.save_success()
        self.assertEqual(self.record.data["verification"], "NOT_VERIFIED")
        with self.assertRaises(ValueError):
            self.record.before_save(self.session, self.status, False)

    def test_unconfirmed_profile_or_changed_mounting_blocks_comparison(self):
        s = copy.deepcopy(self.status); s["calibration"]["settings_known"] = False
        with self.assertRaises(ValueError):
            self.record.before_save(self.session, s, True)
        self.save_success()
        s = copy.deepcopy(self.status); s["reference_epoch"] += 1; s["mounting_verified"] = False
        with self.assertRaises(ValueError):
            self.record.after_restart(self.session, s, True)

    def test_export_import_preserves_receipt_without_sending_or_claiming_new_verification(self):
        self.save_success()
        loaded = CalibrationRecord()
        loaded.load(json.loads(json.dumps(self.record.data)))
        self.assertEqual(loaded.data, self.record.data)
        self.assertIsNone(loaded.pending)
        self.assertEqual(loaded.data["verification"], "NOT_VERIFIED")
        bad = copy.deepcopy(self.record.data); bad["before_save"]["rpy_rad"][0] = float("nan")
        with self.assertRaises(ValueError): loaded.load(bad)

    def test_new_calibration_clears_previous_verification(self):
        self.save_success()
        self.record.begin("configure_calibration", 56, self.session, self.status, 0)
        self.assertIsNone(self.record.data["before_save"])
        self.assertIsNone(self.record.data["save_receipt"])
        self.record.observe(self.message("SUCCEEDED", action="CONFIGURE", request_id=56))
        self.assertIsNone(self.record.pending)
        self.assertIsNotNone(self.record.data["baseline"])


if __name__ == "__main__":
    unittest.main()
