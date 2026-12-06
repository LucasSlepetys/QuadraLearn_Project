"""BNO085 measurement/calibration bench. Upload the imu_test firmware environment first.
Shared firmware supplies acquisition, quality, timing and mounting conversion.
Explicit calibration controls affect only the IMU. No PWM or automatic tilt zeroing.
"""

# $env:PATH = "C:\Users\lucas\miniconda3\envs\quadruped\Library\bin;" + $env:PATH
# & "C:\Users\lucas\miniconda3\envs\quadruped\python.exe" "C:\Users\lucas\Desktop\QuadraLearn Project\pc_tools\bench_ui\imu_test_ui.py"

import json
import math
import time
import tkinter as tk
from collections import deque
from tkinter import ttk, filedialog

from serial_link import SerialLink, list_ports
from imu_calibration_panel import CalibrationPanel
from imu_orientation_panel import OrientationPanel

POLL_MS = 25  # PC event-loop interval only; acquisition/display rules come from firmware.


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def format_angle(value):
    return f"{math.degrees(value):+.2f}" if finite(value) else "—"


def validate_status(status):
    for key in ("sensor_rpy_rad", "sensor_gyro_rad_s", "body_rpy_rad", "body_gyro_rad_s"):
        value = status.get(key)
        if not isinstance(value, list) or len(value) != 3 or not all(v is None or finite(v) for v in value):
            raise ValueError(f"Invalid IMU vector: {key}")
    for key in ("orientation", "gyro", "settings", "timing", "counts"):
        if not isinstance(status.get(key), dict):
            raise ValueError(f"Missing IMU record: {key}")
    for key in ("now_us", "problem_count", "reference_epoch", "reset_count", "recovery_count"):
        if not finite(status.get(key)) or status[key] < 0:
            raise ValueError(f"Invalid IMU diagnostic: {key}")
    for key in ("orientation", "gyro"):
        stream = status[key]
        for field in ("count", "sampled_at_us", "received_at_us", "accuracy", "gap_us", "max_gap_us"):
            if not finite(stream.get(field)) or stream[field] < 0:
                raise ValueError(f"Invalid {key} {field}")
    if not finite(status["settings"].get("stream_timeout_us")) or status["settings"]["stream_timeout_us"] <= 0:
        raise ValueError("Missing firmware stream timeout.")
    cal = status.get("calibration")
    if not isinstance(cal, dict):
        raise ValueError("IMU calibration fields missing. Upload the updated imu_test firmware.")
    for key in ("operation_id", "reference_epoch", "completed_at_us"):
        if not finite(cal.get(key)) or cal[key] < 0:
            raise ValueError(f"Invalid calibration {key}")
    if cal.get("action") not in ("NONE", "READ", "CONFIGURE", "SAVE") or cal.get("result") not in (
            "IDLE", "PENDING", "SUCCEEDED", "SENSOR_ERROR", "SETTINGS_MISMATCH", "TIMED_OUT", "INTERRUPTED"):
        raise ValueError("Invalid calibration operation.")
    if not finite(cal.get("sensor_status")):
        raise ValueError("Missing calibration sensor reply status.")
    for key in ("settings", "requested_profile"):
        flags = cal.get(key)
        if not isinstance(flags, dict) or set(flags) != {"accelerometer", "gyroscope", "magnetometer", "planar_accelerometer", "on_table_gyroscope"} or not all(isinstance(v, bool) for v in flags.values()):
            raise ValueError("Missing calibration process flags.")
    for key in ("calibration_timeout_us", "save_timeout_us"):
        if not finite(status["settings"].get(key)) or status["settings"][key] <= 0:
            raise ValueError(f"Missing firmware {key}.")
    return status


class ImuTestApp:
    def __init__(self, root):
        self.root = root
        root.title("QuadraLearn — IMU bench (no PWM)")
        root.geometry("1080x900")
        root.minsize(1040, 780)
        self.link = SerialLink("imu_test")
        self.status = None
        self.session = None
        self.last_rx = None
        self.problem_count = 0
        self.records = deque(maxlen=400)
        self.values = {}
        outer = ttk.Frame(root, padding=16)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="IMU feedback bench", font=("Segoe UI", 18, "bold")).pack(anchor="w")
        ttk.Label(outer, text="Game orientation + calibrated gyroscope • Explicit IMU calibration • No PWM").pack(anchor="w", pady=(2, 12))
        connection = ttk.Frame(outer)
        connection.pack(fill="x")
        self.port = ttk.Combobox(connection, width=15, state="readonly")
        self.port.pack(side="left", padx=(0, 6))
        ttk.Button(connection, text="Refresh ports", command=self.refresh_ports).pack(side="left", padx=4)
        self.connect_button = ttk.Button(connection, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=4)
        self.read_button = ttk.Button(connection, text="Read status", command=self.read_status)
        self.read_button.pack(side="left", padx=4)
        self.feedback = tk.BooleanVar(value=False)
        self.feedback_button = ttk.Checkbutton(connection, text="Sample all 12 servo feedbacks too",
                                               variable=self.feedback, command=self.set_feedback)
        self.feedback_button.pack(side="left", padx=14)
        self.state = tk.StringVar(value="Disconnected — upload environment imu_test, then connect.")
        ttk.Label(outer, textvariable=self.state, font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(12, 4))
        self.mount = tk.StringVar(value="Robot-axis mapping will be reported by the ESP32.")
        ttk.Label(outer, textvariable=self.mount).pack(anchor="w", pady=(0, 12))

        tabs = ttk.Notebook(outer)
        tabs.pack(fill="both", expand=True)
        live_tab = ttk.Frame(tabs, padding=10)
        calibration_page = ttk.Frame(tabs)
        tabs.add(live_tab, text="Live readings and timing")
        tabs.add(calibration_page, text="Calibrate / save / verify")
        canvas = tk.Canvas(calibration_page, highlightthickness=0)
        scrollbar = ttk.Scrollbar(calibration_page, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y"); canvas.pack(side="left", fill="both", expand=True)
        calibration_tab = ttk.Frame(canvas, padding=10)
        item = canvas.create_window((0, 0), window=calibration_tab, anchor="nw")
        calibration_tab.bind("<Configure>", lambda event: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(item, width=event.width))
        self.calibration = CalibrationPanel(calibration_tab, self)
        orientation_tab = ttk.Frame(tabs, padding=10)
        tabs.add(orientation_tab, text="Robot orientation")
        self.orientation = OrientationPanel(orientation_tab, self)
        #Keep save/verification outcomes visible even while the instructions are scrolled.
        ttk.Label(calibration_page, textvariable=self.calibration.progress, wraplength=1000,
                  foreground="#155c7c", padding=8).pack(side="bottom", fill="x", before=canvas)
        readings = ttk.LabelFrame(live_tab, text="Measurements — angles in degrees; rotational speeds in degrees/second", padding=12)
        readings.pack(fill="x")
        for j, title in enumerate(("", "Roll / ωx", "Pitch / ωy", "Yaw / ωz", "Quality / age")):
            ttk.Label(readings, text=title, font=("Segoe UI", 10, "bold")).grid(row=0, column=j, sticky="w", padx=10)
        for i, (key, title) in enumerate((("sensor_rpy_rad", "Sensor orientation"),
                                         ("body_rpy_rad", "Robot orientation"),
                                         ("sensor_gyro_rad_s", "Sensor gyroscope"),
                                         ("body_gyro_rad_s", "Robot gyroscope")), 1):
            ttk.Label(readings, text=title).grid(row=i, column=0, sticky="w", padx=10, pady=7)
            self.values[key] = [tk.StringVar(value="—") for _ in range(4)]
            for j, value in enumerate(self.values[key], 1):
                ttk.Label(readings, textvariable=value, width=17 if j < 4 else 34).grid(row=i, column=j, sticky="w", padx=10)
        ttk.Label(live_tab, text="Sensor axes ≠ robot axes until mounting is confirmed. Gyro components are not generally roll/pitch/yaw derivatives.").pack(anchor="w", pady=7)
        self.quality = tk.StringVar(value="Sensor quality: waiting. Game yaw may drift; it is not magnetic north.")
        ttk.Label(live_tab, textvariable=self.quality).pack(anchor="w")

        diagnostics = ttk.LabelFrame(live_tab, text="Acquisition and combined-load timing", padding=12)
        diagnostics.pack(fill="x", pady=12)
        self.timing = tk.StringVar(value="Waiting for timing measurements.")
        ttk.Label(diagnostics, textvariable=self.timing, justify="left").pack(anchor="w")
        self.counts = tk.StringVar(value="Waiting for packet counters.")
        ttk.Label(diagnostics, textvariable=self.counts, justify="left").pack(anchor="w", pady=(8, 0))
        self.note = tk.StringVar(value="Timestamps estimate sampling from host reception + report timing; UART buffering adds uncertainty.")
        ttk.Label(live_tab, textvariable=self.note, wraplength=990).pack(anchor="w")

        errors = ttk.LabelFrame(outer, text="Last warning / error — retained until you clear it", padding=10)
        errors.pack(fill="x", pady=12)
        self.error = tk.StringVar(value="No errors.")
        ttk.Label(errors, textvariable=self.error, foreground="#a62626", wraplength=870).pack(side="left", fill="x", expand=True)
        ttk.Button(errors, text="Clear display", command=lambda: self.error.set("No errors.")).pack(side="right")
        ttk.Button(outer, text="Export test record…", command=self.export).pack(anchor="w")
        ttk.Label(outer, text="A new reference epoch means recovery/reset may have changed yaw. No automatic tilt zeroing is performed.").pack(anchor="w", pady=9)
        self.refresh_ports()
        self.set_controls()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.timer = root.after(POLL_MS, self.poll)

    def refresh_ports(self):
        try:
            names = list_ports()  # Shared helper returns port-name strings.
            self.port["values"] = names
            if names and self.port.get() not in names:
                self.port.set(names[0])
        except Exception as exc:
            self.error.set(str(exc))

    def set_controls(self):
        ready = self.link.connected and self.link.pending is None
        state = "normal" if ready else "disabled"
        self.read_button.configure(state=state)
        self.feedback_button.configure(state=state)
        self.connect_button.configure(text="Disconnect" if self.link.connected else "Connect")
        self.calibration.refresh()
        self.orientation.refresh()

    def toggle_connection(self):
        self.mark_not_live("NOT LIVE — waiting for a connection")
        if self.link.connected:
            self.calibration.interrupted("PC disconnected before confirmation")
            self.link.close()
            self.state.set("Disconnected — displayed values are retained, not live.")
        else:
            try:
                self.link.connect(self.port.get())
                self.status = None
                self.last_rx = None
                self.session = None
                self.state.set("Connected — waiting for imu_test firmware.")
                self.link.request("get_status")
            except Exception as exc:
                self.error.set(str(exc))
        self.set_controls()

    def mark_not_live(self, message):
        self.orientation.mark_not_live(message)
        for values in self.values.values():
            values[3].set(message)

    def read_status(self):
        self.request("get_status")

    def set_feedback(self):
        self.request("set_feedback_test", {"enabled": self.feedback.get()})

    def request(self, command, params=None):
        try:
            self.link.request(command, params)
        except Exception as exc:
            self.error.set(str(exc))
        self.set_controls()

    def accept_message(self, message):
        status = validate_status(message["status"])
        session = message.get("session")
        if self.session != session:
            if self.session is not None:
                self.error.set("ESP32 restarted: measurements and timing counters belong to a new session.")
            self.session = session
            self.problem_count = 0
        self.status = status
        self.last_rx = time.monotonic()
        self.records.append(message)
        if message.get("type") == "reply" and not message.get("accepted", False):
            self.error.set(f"Request rejected: {message.get('code', 'UNKNOWN')}")
        elif status["problem_count"] > self.problem_count:
            if status.get("last_problem") == "CALIBRATION_COMMAND_FAILED":
                cal = status["calibration"]
                differences = [f"{name}: requested {wanted}, reported {cal['settings'].get(name)}"
                               for name, wanted in cal["requested_profile"].items() if cal["settings"].get(name) != wanted]
                detail = "; ".join(differences) if cal["result"] == "SETTINGS_MISMATCH" else f"sensor status {cal['sensor_status']}"
                self.error.set(f"IMU calibration {cal['action']} / {cal['result']}: {detail}. Measurements can continue; calibration is not confirmed.")
            else:
                self.error.set(f"IMU reported {status.get('last_problem')}. Inspect state and counters; this message is retained.")
        self.problem_count = status["problem_count"]
        self.feedback.set(bool(status.get("feedback_enabled")))
        self.calibration.observe(message)
        self.render()
        self.orientation.refresh()

    def render(self):
        s = self.status
        self.state.set(f"{s['state']} | current problem: {s.get('problem')} | reference epoch {s['reference_epoch']} | no PWM")
        self.mount.set("Robot-axis mapping is configured. Check directions in Robot orientation." if s.get("mounting_verified") else
                       "Mounting NOT confirmed: use sensor readings for this first test; robot-frame values are unavailable.")
        for key, variables in self.values.items():
            stream = s["gyro" if "gyro" in key else "orientation"]
            body = key.startswith("body")
            quality = s.get("body_gyro_quality" if "gyro" in key else "body_orientation_quality") if body else stream["quality"]
            for var, value in zip(variables[:3], s[key]):
                var.set(format_angle(value))
            age = max(0, s["now_us"] - stream["sampled_at_us"]) / 1000 if stream["count"] else None
            age_text = f"{age:.1f} ms" if age is not None else "no sample"
            live = stream.get("fresh") and quality == "VALID"
            variables[3].set(f"{'LIVE' if live else 'NOT LIVE'} | {quality} | {age_text}")
        o, g = s["orientation"], s["gyro"]
        self.quality.set(f"Sensor accuracy indicators (0–3): orientation {o['accuracy']}, gyro {g['accuracy']}. These are not error bounds.")
        t, c = s["timing"], s["counts"]
        self.timing.set(
            f"IMU update: {t.get('last_update_us')} µs latest / {t.get('max_update_us')} µs maximum  |  "
            f"largest service gap: {t.get('max_service_gap_us')} µs\n"
            f"Report gap: orientation {o['gap_us']/1000:.1f} ms (max {o['max_gap_us']/1000:.1f})  |  "
            f"gyro {g['gap_us']/1000:.1f} ms (max {g['max_gap_us']/1000:.1f})\n"
            f"RX backlog: {t.get('rx_pending')} bytes / {t.get('max_rx_pending')} peak  |  "
            f"feedback: {s.get('feedback_valid_channels')}/12 valid voltage channels\n"
            f"ADC update max: {t.get('max_feedback_update_us')} µs  |  "
            f"per-joint ADC gap max: {t.get('max_feedback_sample_gap_us')} µs")
        self.counts.set(f"Reports: orientation {o['count']} / gyro {g['count']}  |  resets {s['reset_count']} / recoveries {s['recovery_count']}\n"
                        f"Malformed packets {c.get('malformed')} | partial timeouts {c.get('packet_timeouts')} | "
                        f"UART errors {c.get('uart_errors')} | sequence gaps {c.get('sequence_gaps')}")

    def poll(self):
        try:
            for message in self.link.poll():
                self.accept_message(message)
        except Exception as exc:
            self.error.set(str(exc))
            self.calibration.interrupted(str(exc))
        if self.link.connected and self.last_rx is not None:
            limit = self.status["settings"]["stream_timeout_us"] / 1e6
            if time.monotonic() - self.last_rx > limit:
                self.state.set("STATUS STREAM STALE — displayed values are retained, not live.")
                self.mark_not_live("NOT LIVE — no recent PC status")
        self.set_controls()
        self.timer = self.root.after(POLL_MS, self.poll)

    def export(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", initialfile="imu_bench_observation.json",
                                          filetypes=[("JSON record", "*.json")])
        if path:
            try:
                with open(path, "w", encoding="utf-8") as file:
                    json.dump({"test": "imu_test", "pwm_available": False,
                               "calibration_record": self.calibration.export_record(), "messages": list(self.records)},
                              file, indent=2, allow_nan=False)
            except Exception as exc:
                self.error.set(str(exc))

    def close(self):
        self.root.after_cancel(self.timer)
        self.link.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    ImuTestApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
