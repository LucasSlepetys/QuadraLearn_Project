"""IMU-only calibration record and guided controls. No motor or servo-calibration calls.
The BNO085 stores DCD; this PC record stores observations and its save acknowledgement.
Verification is an operator check after a real sensor power cycle, never an accuracy-score test.
"""
import copy
import json
import math
import time
from datetime import datetime, timezone
from tkinter import ttk, BooleanVar, StringVar, filedialog


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def new_record():
    return {"version": 1, "baseline": None, "before_save": None, "save_receipt": None,
            "after_restart": None, "verification": "NOT_VERIFIED", "verified_at": None, "notes": ""}


def same_boot(record, session, status):
    return record["session"] == session and record["reference_epoch"] == status["reference_epoch"]


def profile_confirmed(status):
    cal = status.get("calibration", {})
    return bool(cal.get("settings_known") and cal.get("settings") == cal.get("requested_profile"))


def observation(session, status):
    frame = "body" if status.get("mounting_verified") else "sensor"
    return {"session": session, "reference_epoch": status["reference_epoch"], "recorded_at": utc_now(),
            "now_us": status["now_us"], "frame": frame,
            "orientation_sampled_at_us": status["orientation"]["sampled_at_us"],
            "gyro_sampled_at_us": status["gyro"]["sampled_at_us"],
            "rpy_rad": copy.deepcopy(status[frame + "_rpy_rad"]),
            "gyro_rad_s": copy.deepcopy(status[frame + "_gyro_rad_s"]),
            "quaternion_WI": copy.deepcopy(status["quaternion_WI"]),
            "orientation_accuracy": status["orientation"]["accuracy"],
            "gyro_accuracy": status["gyro"]["accuracy"],
            "profile": copy.deepcopy(status["calibration"]["settings"])}


class CalibrationRecord:
    """Small PC workflow; sensor operations finish only through matched streamed replies."""
    def __init__(self):
        self.data = new_record()
        self.pending = None
        self.message = "Not verified. Record a physical reference before performing calibration motions."

    def baseline(self, session, status):
        self.data = new_record()
        self.data["baseline"] = observation(session, status)
        self.message = "Reference recorded. Configure, move through the orientations, then return to this reference."

    def before_save(self, session, status, reviewed):
        if not self.data["baseline"] or not reviewed:
            raise ValueError("Record a reference and check the physical review box first.")
        if not profile_confirmed(status):
            raise ValueError("Wait for the requested calibration flags to be confirmed by the sensor.")
        if self.data["baseline"]["frame"] != ("body" if status.get("mounting_verified") else "sensor"):
            raise ValueError("The mounting frame changed. Record a new reference.")
        self.data["before_save"] = observation(session, status)
        self.data["save_receipt"] = self.data["after_restart"] = None
        self.data["verification"] = "NOT_VERIFIED"
        self.data["verified_at"] = None
        self.message = "Before-save reading recorded. Save is a separate, explicit action."

    def begin(self, command, request_id, session, status, now):
        action = {"configure_calibration": "CONFIGURE", "read_calibration": "READ", "save_calibration": "SAVE"}[command]
        if self.pending:
            raise ValueError("Wait for the current IMU command to finish.")
        if action == "SAVE":
            before = self.data["before_save"]
            if not before or not same_boot(before, session, status) or not profile_confirmed(status):
                raise ValueError("Record and review a before-save reading in this sensor session first.")
            self.data["save_receipt"] = self.data["after_restart"] = None
            self.data["verification"] = "NOT_VERIFIED"
            self.data["verified_at"] = None
        if action == "CONFIGURE":
            self.data["before_save"] = self.data["save_receipt"] = self.data["after_restart"] = None
            self.data["verification"] = "NOT_VERIFIED"
            self.data["verified_at"] = None
        timeout = status["settings"]["save_timeout_us" if action == "SAVE" else "calibration_timeout_us"]
        self.pending = {"command": command, "action": action, "request_id": request_id, "session": session,
                        "reference_epoch": status["reference_epoch"], "operation_id": None,
                        "deadline": now + (timeout + status["settings"]["stream_timeout_us"]) / 1e6}
        self.message = f"{action} requested — awaiting sensor acknowledgement."

    def fail(self, reason):
        if self.pending:
            action = self.pending["action"]
            self.pending = None
            self.message = f"{action} unconfirmed: {reason}. No automatic retry."
            return self.message
        return None

    def observe(self, message):
        p = self.pending
        if not p:
            return None
        status = message["status"]
        if not same_boot(p, message.get("session"), status):
            return self.fail("sensor/ESP32 reset or reference changed")
        cal = status["calibration"]
        if message.get("type") == "reply" and message.get("id") == p["request_id"]:
            if not message.get("accepted"):
                return self.fail(message.get("code", "request rejected"))
            p["operation_id"] = cal["operation_id"]
        if p["operation_id"] is None:
            return None  # A status without the matching PC reply cannot identify our operation.
        if cal["operation_id"] != p["operation_id"] or cal["action"] != p["action"]:
            return self.fail("operation record changed before confirmation")
        if cal["result"] == "PENDING":
            return None
        if cal["result"] != "SUCCEEDED" or cal["sensor_status"] != 0:
            return self.fail(f"{cal['result']} (sensor status {cal['sensor_status']})")
        if p["action"] == "SAVE":
            self.data["save_receipt"] = {"session": p["session"], "reference_epoch": p["reference_epoch"],
                "operation_id": p["operation_id"], "sensor_status": 0, "acknowledged_at": utc_now(),
                "completed_at_us": cal["completed_at_us"]}
            self.message = "SAVED — sensor acknowledged DCD storage. Export the PC record, then power-cycle the IMU. Not verified yet."
        else:
            self.message = f"{p['action']} confirmed by the sensor. This is not a physical calibration pass."
        self.pending = None
        return None

    def after_restart(self, session, status, power_confirmed):
        receipt, before = self.data["save_receipt"], self.data["before_save"]
        if not receipt or not before:
            raise ValueError("A confirmed save and before-save reading are required.")
        if not power_confirmed:
            raise ValueError("Confirm that this same IMU was actually power-cycled, with its mounting unchanged.")
        if same_boot(receipt, session, status):
            raise ValueError("No new sensor reference/ESP32 session observed yet. Reopening Python is not a power cycle.")
        after = observation(session, status)
        if after["frame"] != before["frame"] or after["profile"] != before["profile"] or not profile_confirmed(status):
            raise ValueError("Frame or calibration profile differs. Use the same setup before comparing.")
        self.data["after_restart"] = after
        self.data["verification"] = "NOT_VERIFIED"
        self.data["verified_at"] = None
        self.message = "After-restart reading recorded. Compare roll/pitch and still gyro; repeat both tilt directions before marking verified."

    def verify(self, reviewed):
        if not self.data["after_restart"] or not reviewed:
            raise ValueError("Record after restart and complete the physical checks first.")
        self.data["verification"] = "OPERATOR_VERIFIED"
        self.data["verified_at"] = utc_now()
        self.message = "VERIFIED BY OPERATOR — physical reference, tilt signs and still gyro checked after a power cycle."

    def load(self, value):
        if not isinstance(value, dict) or value.get("version") != 1:
            raise ValueError("This is not a supported IMU calibration record.")
        for key in new_record():
            if key not in value:
                raise ValueError(f"Incomplete calibration record: {key}")
        for name in ("baseline", "before_save", "after_restart"):
            obs = value[name]
            if obs is None:
                continue
            if not isinstance(obs, dict) or obs.get("frame") not in ("body", "sensor"):
                raise ValueError(f"Invalid observation: {name}")
            for key in ("rpy_rad", "gyro_rad_s"):
                v = obs.get(key)
                if not isinstance(v, list) or len(v) != 3 or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in v):
                    raise ValueError(f"Invalid {name} {key}")
            if not all(key in obs for key in ("session", "reference_epoch", "profile")):
                raise ValueError(f"Missing session in {name}")
        receipt = value["save_receipt"]
        if receipt is not None and (not isinstance(receipt, dict) or receipt.get("sensor_status") != 0 or
            not all(k in receipt for k in ("session", "reference_epoch", "operation_id")) or not value["before_save"]):
            raise ValueError("Invalid save receipt.")
        if value["verification"] not in ("NOT_VERIFIED", "OPERATOR_VERIFIED") or not isinstance(value["notes"], str):
            raise ValueError("Invalid verification or observation notes.")
        if value["after_restart"] is not None and receipt is None:
            raise ValueError("After-restart observation has no save receipt.")
        if value["verification"] == "OPERATOR_VERIFIED" and (not value["after_restart"] or not value["verified_at"]):
            raise ValueError("Verified record is missing its after-restart observation.")
        self.data = copy.deepcopy({key: value[key] for key in new_record()})
        self.pending = None
        self.message = "PC record loaded. Nothing was sent to the sensor. Historical verification is not a new verification."


class CalibrationPanel:
    def __init__(self, parent, app):
        self.app = app
        self.record = CalibrationRecord()
        self.reviewed = BooleanVar(value=False)
        self.power_cycle = BooleanVar(value=False)
        self.post_reviewed = BooleanVar(value=False)
        self.notes = StringVar()
        self.live = StringVar(value="Waiting for live IMU readings.")
        self.flags = StringVar(value="Waiting for the sensor calibration configuration.")
        self.progress = StringVar(value=self.record.message)
        self.buttons = {}
        ttk.Label(parent, text="Calibration → save → power-cycle → verify", font=("Segoe UI", 13, "bold")).pack(anchor="w")
        ttk.Label(parent, text="Use a checked physical reference. Do not redefine level to hide an unexplained offset.\n"
            "With the IMU fixed in its final mount, support and rotate the robot through 4–6 distinct orientations,\n"
            "holding each for about 1 s. Then leave it completely still for 2–3 s. No figure-eight is needed for this Game test.",
            justify="left").pack(anchor="w", pady=7)
        ttk.Label(parent, textvariable=self.flags, wraplength=950).pack(anchor="w")
        ttk.Label(parent, textvariable=self.live, font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=8)
        controls = ttk.Frame(parent)
        controls.pack(fill="x")
        specs = [("baseline", "1 · Record reference / new PC record", self.capture_baseline),
                 ("configure", "2 · Apply calibration profile", lambda: self.control("configure_calibration")),
                 ("read", "Read sensor calibration flags", lambda: self.control("read_calibration"))]
        for key, label, callback in specs:
            self.buttons[key] = ttk.Button(controls, text=label, command=lambda f=callback: self.perform(f))
            self.buttons[key].pack(side="left", padx=(0, 7))
        ttk.Checkbutton(parent, text="Before saving: I checked the reference, known +/− tilts and the stationary gyroscope.",
                        variable=self.reviewed).pack(anchor="w", pady=(10, 4))
        row = ttk.Frame(parent); row.pack(fill="x")
        self.add_button(row, "before", "3 · Record before saving", self.capture_before)
        self.add_button(row, "save", "4 · Save DCD to IMU", lambda: self.control("save_calibration"))
        ttk.Label(parent, text="Wait for SAVED. Export the PC record before restarting. Switch IMU power off and on;\n"
            "closing Python or resetting only the ESP32 is insufficient. Reconnect and return to the same physical reference.",
            justify="left").pack(anchor="w", pady=(9, 3))
        ttk.Checkbutton(parent, text="I power-cycled this same IMU and kept its mounting unchanged.",
                        variable=self.power_cycle).pack(anchor="w")
        row = ttk.Frame(parent); row.pack(fill="x", pady=4)
        self.add_button(row, "after", "5 · Record after restart", self.capture_after)
        ttk.Checkbutton(parent, text="After restarting: I checked the reference, both tilt directions and still gyro again.",
                        variable=self.post_reviewed).pack(anchor="w")
        row = ttk.Frame(parent); row.pack(fill="x", pady=5)
        self.add_button(row, "verify", "6 · Mark operator-verified", lambda: self.record.verify(self.post_reviewed.get()))
        self.add_button(row, "reject", "Keep NOT verified", self.not_verified)
        self.table = ttk.Treeview(parent, columns=("stage", "frame", "roll", "pitch", "gyro"), show="headings", height=3)
        for key, title, width in (("stage", "Recorded observation", 180), ("frame", "Axes", 80), ("roll", "Roll [°]", 90),
                                  ("pitch", "Pitch [°]", 90), ("gyro", "Gyro x / y / z [°/s]", 270)):
            self.table.heading(key, text=title); self.table.column(key, width=width, stretch=True)
        self.table.pack(fill="x", pady=6)
        for key, title in (("baseline", "Before motions"), ("before_save", "Before save"), ("after_restart", "After restart")):
            self.table.insert("", "end", iid=key, values=(title, "—", "—", "—", "—"))
        self.delta = StringVar(value="Absolute Game yaw is intentionally not compared across restarts.")
        ttk.Label(parent, textvariable=self.delta).pack(anchor="w")
        row = ttk.Frame(parent); row.pack(fill="x", pady=6)
        ttk.Label(row, text="Reference / observations: ").pack(side="left")
        ttk.Entry(row, textvariable=self.notes).pack(side="left", fill="x", expand=True)
        self.add_button(parent, "load", "Load exported PC record…", self.load)

    def add_button(self, parent, key, label, callback):
        self.buttons[key] = ttk.Button(parent, text=label, command=lambda: self.perform(callback))
        self.buttons[key].pack(side="left", padx=(0, 7))

    def perform(self, callback):
        try:
            callback()
        except Exception as exc:
            self.app.error.set(str(exc))
        self.refresh()

    def fresh(self):
        s = self.app.status
        return bool(self.app.link.connected and s and self.app.last_rx is not None and
                    time.monotonic() - self.app.last_rx <= s["settings"]["stream_timeout_us"] / 1e6 and
                    s["state"] == "STREAMING" and s["orientation"].get("fresh") and s["gyro"].get("fresh") and
                    s["orientation"]["quality"] == "VALID" and s["gyro"]["quality"] == "VALID")

    def require_fresh(self):
        if not self.fresh():
            raise ValueError("Wait for fresh orientation and gyro readings from the connected IMU.")

    def capture_baseline(self):
        self.require_fresh()
        self.record.baseline(self.app.session, self.app.status)
        self.reviewed.set(False); self.power_cycle.set(False); self.post_reviewed.set(False)

    def capture_before(self):
        self.require_fresh()
        self.record.before_save(self.app.session, self.app.status, self.reviewed.get())
        self.power_cycle.set(False); self.post_reviewed.set(False)

    def capture_after(self):
        self.require_fresh()
        self.record.after_restart(self.app.session, self.app.status, self.power_cycle.get())
        self.post_reviewed.set(False)

    def control(self, command):
        self.require_fresh()
        if self.record.pending or self.app.link.pending is not None:
            raise ValueError("Wait for the current request to finish.")
        if command == "save_calibration":
            before = self.record.data["before_save"]
            if not self.reviewed.get() or not before or not same_boot(before, self.app.session, self.app.status) or not profile_confirmed(self.app.status):
                raise ValueError("Check the review box and record a before-save reading in this sensor session.")
        params = {"reviewed": True} if command == "save_calibration" else {}
        request_id = self.app.link.request(command, params)
        self.record.begin(command, request_id, self.app.session, self.app.status, time.monotonic())
        if command == "configure_calibration":
            self.reviewed.set(False); self.power_cycle.set(False); self.post_reviewed.set(False)

    def observe(self, message):
        error = self.record.observe(message)
        if error:
            self.app.error.set(error)
        self.refresh()

    def interrupted(self, reason):
        error = self.record.fail(reason)
        if error:
            self.app.error.set(error)

    def not_verified(self):
        self.post_reviewed.set(False)
        self.record.data["verification"] = "NOT_VERIFIED"
        self.record.data["verified_at"] = None
        self.record.message = "NOT VERIFIED — retain the observations and investigate before accepting the calibration."

    def export_record(self):
        self.record.data["notes"] = self.notes.get()
        return copy.deepcopy(self.record.data)

    def load(self):
        path = filedialog.askopenfilename(filetypes=[("IMU observation JSON", "*.json")])
        if path:
            with open(path, encoding="utf-8") as file:
                value = json.load(file)
            self.record.load(value.get("calibration_record"))
            self.notes.set(self.record.data["notes"])
            self.reviewed.set(False); self.power_cycle.set(False); self.post_reviewed.set(False)

    def refresh(self):
        p = self.record.pending
        if p and time.monotonic() > p["deadline"]:
            self.interrupted("no matching sensor confirmation arrived before the deadline")
        s = self.app.status or {}
        cal = s.get("calibration", {})
        flags = cal.get("settings", {})
        names = {"accelerometer": "3D accel", "gyroscope": "in-hand gyro", "magnetometer": "magnetic",
                 "planar_accelerometer": "planar accel"}
        self.flags.set("Calibration processes: " + (" | ".join(f"{label}={'ON' if flags.get(name) else 'off'}" for name, label in names.items())
                       if cal.get("settings_known") else "unknown / waiting") +
                       (f"\nExtra on-table flag: {int(flags['on_table_gyroscope'])} (BNO085 normally reports 0; not gyro ON/OFF)."
                        if cal.get("settings_known") else "") +
                       "\nBNO085 stationary gyro calibration is automatic; check the readings while still." +
                       f"\nLast command: {cal.get('action', '—')} / {cal.get('result', '—')}")
        frame = "body" if s.get("mounting_verified") else "sensor"
        fresh = self.fresh()
        angles = s.get(frame + "_rpy_rad", [None] * 3)
        if fresh:
            self.live.set(f"LIVE ({frame} axes): roll {math.degrees(angles[0]):+.2f}° | pitch {math.degrees(angles[1]):+.2f}° — no automatic zero")
        else:
            self.live.set("NOT LIVE — no new reference reading can be recorded yet.")
        ready = fresh and self.app.link.pending is None and not self.record.pending and cal.get("result") != "PENDING"
        for key in ("baseline", "configure", "read", "before", "save", "after"):
            self.buttons[key].configure(state="normal" if ready else "disabled")
        self.buttons["load"].configure(state="disabled" if self.record.pending else "normal")
        self.buttons["verify"].configure(state="normal" if self.record.data["after_restart"] and not self.record.pending else "disabled")
        self.buttons["reject"].configure(state="disabled" if self.record.pending else "normal")
        for key in ("baseline", "before_save", "after_restart"):
            obs = self.record.data[key]
            title = self.table.item(key)["values"][0]
            values = (title, "—", "—", "—", "—")
            if obs:
                values = (title, obs["frame"], f"{math.degrees(obs['rpy_rad'][0]):+.2f}", f"{math.degrees(obs['rpy_rad'][1]):+.2f}",
                          " / ".join(f"{math.degrees(x):+.2f}" for x in obs["gyro_rad_s"]))
            if tuple(str(v) for v in self.table.item(key)["values"]) != tuple(str(v) for v in values):
                self.table.item(key, values=values)
        before, after = self.record.data["before_save"], self.record.data["after_restart"]
        if before and after:
            delta = [math.degrees(math.atan2(math.sin(a - b), math.cos(a - b))) for a, b in zip(after["rpy_rad"], before["rpy_rad"])]
            self.delta.set(f"After − before save: roll {delta[0]:+.2f}°, pitch {delta[1]:+.2f}°. Same reference required; Game yaw is not compared.")
        else:
            self.delta.set("Absolute Game yaw is intentionally not compared across restarts.")
        self.progress.set(f"{self.record.data['verification']} · {self.record.message}")
