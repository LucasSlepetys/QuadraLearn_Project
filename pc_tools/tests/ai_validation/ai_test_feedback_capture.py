"""AI VALIDATION ONLY. Optional/removable; fake serial, no COM port is opened.
Run with the same Python environment as the UI. --show opens synthetic UI data.
An optional --firmware-fixture path checks a reply produced by the C++ host test.
"""
import argparse
import copy
import json
from pathlib import Path
import sys
import time
import tkinter as tk
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench_ui"))
import feedback_capture_ui as ui
from serial_link import SerialLink, MAX_LINE_BYTES


def records():
    ids = (("S13", "S14", "S03"), ("S04", "S05", "S06"), ("S07", "S08", "S09"), ("S10", "S11", "S12"))
    return [dict(leg=leg, joints=[dict(joint=j, servo=ids[i][j], home=None, other=None) for j in range(3)])
            for i, leg in enumerate(ui.LEGS)]


def message():
    settings = dict(adc_bits=12, attenuation_db=12, sample_period_us=10000, average_count=8,
                    capture_max_age_us=100000, preview_timeout_us=2000000, live_period_us=100000,
                    ignored_stored_endpoints=0, pwm_available=False)
    joints = [dict(joint=j, servo=("S13", "S14", "S03")[j], gpio=4+j, V=1.5+j*0.1,
                   min=1.496+j*0.1, max=1.504+j*0.1, a=90+j*10, n=8,
                   voltage_valid=True, angle_valid=True, problem="MAPPING_MISSING",
                   oldest_us=130000, newest_us=200000, interval_us=10000, max_interval_us=10100) for j in range(3)]
    capture = dict(state="READY", preview_id=1, code="PREVIEW_READY", affected_joint=-1, leg="FL", endpoint="HOME", joints=copy.deepcopy(joints))
    return dict(version=1, type="reply", module="calibration", session=123456, id=1, accepted=True, code="OK",
                request_command="get_status", status=dict(now_us=200500, leg="FL", settings=settings,
                records=records(), capture=capture, joints=joints,
                timing=dict(sample_mean_us=95, update_max_us=180, samples_per_s=1200)))


class FakePort:
    def __init__(self):
        self.input = bytearray()
        self.output = bytearray()
        self.is_closed = False
    @property
    def in_waiting(self):
        return len(self.input)
    def write(self, data):
        n = min(len(data), 7)  # Deliberately partial writes.
        self.output.extend(data[:n])
        return n
    def read(self, n):
        result = bytes(self.input[:n]); del self.input[:n]; return result
    def close(self):
        self.is_closed = True


class LogicTests(unittest.TestCase):
    def test_partial_json_and_boot_noise(self):
        link = SerialLink()
        wire = ("ESP32 starting\r\n" + json.dumps(message()) + "\n").encode()
        link.pending = (1, "get_status", time.monotonic())
        self.assertEqual(link.feed(wire[:81]), [])
        received = link.feed(wire[81:])
        self.assertEqual(len(received), 1)
        self.assertEqual(received[0]["request_command"], "get_status")
        self.assertIsNone(link.pending)

    def test_one_request_partial_writes_and_wrong_id(self):
        link = SerialLink(); link.port = FakePort()
        request_id = link.request("preview", dict(leg="FL", endpoint="HOME"))
        with self.assertRaises(RuntimeError): link.request("accept")
        for _ in range(40): link.poll()
        self.assertEqual(json.loads(link.port.output)["id"], request_id)
        wrong = message(); wrong["id"] = request_id + 1
        self.assertEqual(link.feed((json.dumps(wrong)+"\n").encode()), [])
        self.assertIsNotNone(link.pending)
        right = message(); right["id"] = request_id
        link.port.input.extend((json.dumps(right)+"\n").encode())
        self.assertEqual(link.poll()[0]["request_command"], "preview")
        self.assertIsNone(link.pending)

    def test_timeout_does_not_repeat_command(self):
        link = SerialLink(); port = FakePort(); link.port = port
        link.pending = (9, "accept", time.monotonic()-6)
        with self.assertRaises(TimeoutError): link.poll()
        self.assertIsNone(link.pending)
        self.assertEqual(port.output, b"")

    def test_overlong_line_recovers(self):
        link = SerialLink()
        self.assertEqual(link.feed(b"x"*(MAX_LINE_BYTES+5)), [])
        normal = message(); normal["type"] = "status"
        self.assertEqual(len(link.feed(b"\n"+(json.dumps(normal)+"\n").encode())), 1)

    def test_protocol_version_rejected(self):
        wrong = message(); wrong["version"] = 2
        with self.assertRaises(ValueError): SerialLink().feed((json.dumps(wrong)+"\n").encode())

    def test_export_preserves_unknown_and_precision(self):
        data = records(); data[0]["joints"][0]["home"] = dict(V=2.149912345678, a=133.567)
        text = ui.export_cpp(data)
        self.assertIn('{"S13", {1, 2.149912345678}, {0, NAN}}', text)
        self.assertEqual(text.count("{0, NAN}"), 23)
        self.assertIn("ROBOT_INSTALLED_ENDPOINTS[LEG_COUNT][JOINT_COUNT]", text)

    def test_export_rejects_bad_records(self):
        for change in ("nan", "duplicate", "wrong_leg", "missing"):
            data = records()
            if change == "nan": data[0]["joints"][0]["home"] = dict(V=float("nan"), a=90)
            elif change == "duplicate": data[0]["joints"][0]["servo"] = "S14"
            elif change == "wrong_leg": data[0]["leg"] = "RR"
            else: del data[0]["joints"][0]["other"]
            with self.subTest(change=change), self.assertRaises(ValueError): ui.export_cpp(data)

    def test_backup_copies_values(self):
        data = records(); backup = ui.session_record(data, {}, 123)
        data[0]["joints"][0]["home"] = dict(V=1.5, a=90)
        self.assertIsNone(backup["records"][0]["joints"][0]["home"])
        self.assertEqual(json.loads(json.dumps(backup, allow_nan=False))["version"], 1)


class WindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        ui.list_ports = lambda: ["AI mock — no serial hardware"]
        cls.root = tk.Tk(); cls.root.withdraw()
    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()
    def setUp(self):
        self.top = tk.Toplevel(self.root); self.top.withdraw()
        self.link = SerialLink(); self.link.port = FakePort()
        self.app = ui.FeedbackWindow(self.top, self.link, start_polling=False)
    def tearDown(self):
        self.link.close(); self.top.destroy()

    def test_ready_then_live_preserves_frozen_values(self):
        self.app.handle(message())
        before = self.app.preview_table.item("0", "values")
        live = message(); live["type"] = "status"
        live["status"].pop("records"); live["status"].pop("settings")
        live["status"]["capture"].pop("joints")
        live["status"]["joints"][0]["V"] = 2.0
        self.app.handle(live)
        self.assertEqual(self.app.preview_table.item("0", "values"), before)
        self.assertEqual(self.app.live_table.item("0", "values")[2], "2.0000")
        self.assertEqual(str(self.app.accept_button["state"]), "normal")
        self.assertEqual(str(self.app.leg_box["state"]), "disabled")

    def test_no_accept_without_visible_preview(self):
        m = message(); m["status"]["capture"].pop("joints")
        self.app.handle(m)
        self.assertEqual(str(self.app.accept_button["state"]), "disabled")

    def test_error_persists_but_clear_is_respected(self):
        bad = message(); bad["accepted"] = False; bad["code"] = "NO_READY_PREVIEW"
        self.app.handle(bad)
        self.app.handle(message())
        self.assertIn("NO_READY_PREVIEW", self.app.error_var.get())
        failed = message(); failed["status"]["capture"]["state"] = "FAILED"
        failed["status"]["capture"]["code"] = "PREVIEW_TIMEOUT"
        self.app.handle(failed)
        self.assertIn("PREVIEW_TIMEOUT", self.app.error_var.get())
        self.app.error_var.set("No errors."); self.app.handle(failed)
        self.assertEqual(self.app.error_var.get(), "No errors.")

    def test_accept_records_and_reboot(self):
        self.app.handle(message())
        accepted = message(); accepted["request_command"] = "accept"
        accepted["status"]["capture"] = dict(state="IDLE", preview_id=1, code="SAVED_IN_RAM")
        for entry in accepted["status"]["records"][0]["joints"]: entry["home"] = dict(V=1.5, a=90)
        self.app.handle(accepted)
        self.assertTrue(self.app.dirty)
        self.assertEqual(str(self.app.leg_box["state"]), "readonly")
        restarted = message(); restarted["session"] = 9999
        self.app.handle(restarted)
        self.assertFalse(self.link.connected)
        self.assertEqual(str(self.app.accept_button["state"]), "disabled")
        self.assertIsNotNone(self.app.records[0]["joints"][0]["home"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--show", action="store_true", help="Show a synthetic window for visual QA; closes after 5 minutes")
    parser.add_argument("--firmware-fixture", type=Path)
    parser.add_argument("--export-fixture", type=Path)
    args = parser.parse_args()
    if args.export_fixture:
        sample = records(); sample[0]["joints"][0]["home"] = dict(V=1.234567890123, a=78.9)
        args.export_fixture.write_text(ui.export_cpp(sample), encoding="utf-8")
    if not args.show:
        result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__]))
        if not result.wasSuccessful(): sys.exit(1)
    if args.show or args.firmware_fixture:
        ui.list_ports = lambda: ["AI mock — no robot"]
        root = tk.Tk()
        if not args.show: root.withdraw()
        link = SerialLink(); link.port = FakePort()
        app = ui.FeedbackWindow(root, link, start_polling=False)
        app.handle(message())
        if args.firmware_fixture:
            app.handle(json.loads(args.firmware_fixture.read_text()))
            assert str(app.accept_button["state"]) == "normal", "C++ READY reply must enable review/accept in Python"
            print("AI HOST PASS: C++ JSON reply consumed by Python UI.", flush=True)
        if args.show:
            root.title("AI VISUAL CHECK — synthetic readings — NO ROBOT CONNECTED")
            app.connection_var.set("AI synthetic data — no COM port opened")
            root.after(300000, root.destroy)
            root.mainloop()
        else: root.destroy()
