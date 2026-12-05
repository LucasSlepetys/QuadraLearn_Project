"""Desktop bench: view feedback, preview a whole leg, then accept HOME / OTHER.
The ESP32 performs averaging and voltage-to-angle conversion; Python displays them.
Accepted records can be saved as JSON or exported directly as installed_endpoints.cpp.
No PWM commands are present. Diagram tabs 10 and 11 describe this application.
"""

# & "C:\Users\lucas\miniconda3\envs\quadruped\python.exe" "C:\Users\lucas\Desktop\QuadraLearn Project\pc_tools\bench_ui\feedback_capture_ui.py" 


import copy
import json
import math
import re
import time
from datetime import datetime, timezone
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from serial_link import SerialLink, list_ports

LEGS = ("FL", "FR", "RL", "RR")
JOINTS = ("Hip roll", "Hip pitch", "Knee pitch")


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def value_text(value, digits=4):
    return f"{value:.{digits}f}" if finite(value) else "--"


def validate_records(records):
    """Validate file shape only; the firmware is responsible for calibration validity."""
    if not isinstance(records, list) or len(records) != 4:
        raise ValueError("Expected four leg records.")
    used_servos = set()
    for leg, record in zip(LEGS, records):
        if not isinstance(record, dict) or record.get("leg") != leg:
            raise ValueError("Records must be ordered FL, FR, RL, RR.")
        joints = record.get("joints")
        if not isinstance(joints, list) or len(joints) != 3:
            raise ValueError(f"{leg}: expected three joints.")
        for joint, entry in enumerate(joints):
            if not isinstance(entry, dict) or entry.get("joint") != joint:
                raise ValueError(f"{leg}: joints must be hip roll, hip pitch, knee pitch.")
            servo = entry.get("servo", "")
            if not isinstance(servo, str) or not re.fullmatch(r"S[0-9]+", servo) or servo in used_servos:
                raise ValueError("Every joint needs its own servo ID.")
            used_servos.add(servo)
            for name in ("home", "other"):
                if name not in entry:
                    raise ValueError(f"{leg}: missing {name} field.")
                endpoint = entry[name]
                if endpoint is not None and (not isinstance(endpoint, dict) or
                        not finite(endpoint.get("V")) or not finite(endpoint.get("a"))):
                    raise ValueError(f"{leg} {JOINTS[joint]}: invalid {name} measurement.")


def endpoint_cpp(endpoint):
    return "{0, NAN}" if endpoint is None else "{1, " + repr(float(endpoint["V"])) + "}"


def export_cpp(records):
    validate_records(records)
    lines = ["/* Installed endpoints captured from the physical robot; voltages [V].",
             " * HOME / OTHER are mechanical labels, not minimum / maximum.",
             " * Unrecorded endpoints stay unknown. Clearances are applied later.",
             " */", '#include "installed_endpoints.h"', "#include <math.h>", "",
             "const InstalledJointEndpoints ROBOT_INSTALLED_ENDPOINTS[LEG_COUNT][JOINT_COUNT] = {"]
    for leg in records:
        lines.append("    { //" + leg["leg"])
        for index, entry in enumerate(leg["joints"]):
            lines.append('        {"' + entry["servo"] + '", ' + endpoint_cpp(entry["home"]) + ", " +
                         endpoint_cpp(entry["other"]) + "}, //" + JOINTS[index])
        lines.append("    },")
    lines.extend(["};", ""])
    return "\n".join(lines)


def session_record(records, settings, session):
    validate_records(records)
    return dict(format="quadralearn_installed_endpoints", version=1,
                saved_at_utc=datetime.now(timezone.utc).isoformat(), session=session,
                units=dict(voltage="V", physical_servo_angle="deg"),
                settings=copy.deepcopy(settings), records=copy.deepcopy(records))


class FeedbackWindow:
    def __init__(self, root, link=None, start_polling=True):
        self.root = root
        self.link = link or SerialLink()
        self.records = None
        self.settings = {}
        self.session = None
        self.capture = {"state": "IDLE", "preview_id": 0}
        self.selected_leg = "FL"
        self.ready = False
        self.dirty = False
        self.connect_at = 0.0
        self.last_message_at = 0.0
        self.needs_status = False
        self.frozen_key = None
        self.reported_capture_error = None
        self.port_var = tk.StringVar()
        self.leg_var = tk.StringVar(value="FL")
        self.connection_var = tk.StringVar(value="Disconnected")
        self.settings_var = tk.StringVar(value="Connect to read the settings from firmware.")
        self.timing_var = tk.StringVar(value="Timing: waiting for live readings.")
        self.capture_var = tk.StringVar(value="Move the selected leg by hand, wait for readings to settle, then preview.")
        self.saved_var = tk.StringVar(value="No records received yet. Accept saves in ESP32 RAM; export before reset.")
        self.error_var = tk.StringVar(value="No errors.")
        self._build()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh_ports()
        self.update_buttons()
        if start_polling:
            self.root.after(10, self.poll)

    def _build(self):
        self.root.title("QuadraLearn | Feedback and endpoint capture — NO PWM")
        self.root.geometry("1220x780")
        self.root.minsize(1000, 680)
        style = ttk.Style(self.root)
        style.configure("Treeview", rowheight=29)
        frame = ttk.Frame(self.root, padding=12)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="Feedback and whole-leg endpoint capture", font=("Segoe UI", 18, "bold")).pack(anchor="w")
        ttk.Label(frame, text="NO PWM • Move the joints by hand. Mathematical q mapping is not needed for this capture.").pack(anchor="w", pady=(2, 10))
        connection = ttk.Frame(frame)
        connection.pack(fill="x")
        self.port_box = ttk.Combobox(connection, textvariable=self.port_var, width=17, state="readonly")
        self.port_box.pack(side="left")
        ttk.Button(connection, text="Refresh ports", command=self.refresh_ports).pack(side="left", padx=5)
        self.connect_button = ttk.Button(connection, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left")
        self.status_button = ttk.Button(connection, text="Read status", command=lambda: self.send("get_status"))
        self.status_button.pack(side="left", padx=5)
        ttk.Label(connection, textvariable=self.connection_var).pack(side="left", padx=10)
        ttk.Label(frame, textvariable=self.settings_var, wraplength=1150).pack(anchor="w", pady=10)
        notebook = ttk.Notebook(frame)
        notebook.pack(fill="both", expand=True)
        live = ttk.Frame(notebook, padding=10)
        saved = ttk.Frame(notebook, padding=10)
        notebook.add(live, text="Live readings and capture")
        notebook.add(saved, text="Saved endpoints and export")
        selection = ttk.Frame(live)
        selection.pack(fill="x", pady=(0, 8))
        ttk.Label(selection, text="Leg:").pack(side="left")
        self.leg_box = ttk.Combobox(selection, textvariable=self.leg_var, values=LEGS, state="readonly", width=7)
        self.leg_box.pack(side="left", padx=6)
        self.leg_box.bind("<<ComboboxSelected>>", self.select_leg)
        ttk.Label(selection, text="All 12 channels sample continuously; this table shows the selected leg.").pack(side="left")
        columns = ("Joint", "Servo / GPIO", "Mean V", "Min V", "Max V", "Spread mV", "a (deg)", "N", "Age ms", "Interval ms", "Reading")
        self.live_table = self.table(live, columns, (100, 105, 78, 70, 70, 88, 85, 40, 65, 75, 170), 3)
        ttk.Label(live, textvariable=self.timing_var, wraplength=1140).pack(anchor="w", pady=8)
        actions = ttk.Frame(live)
        actions.pack(fill="x", pady=(3, 10))
        self.home_button = ttk.Button(actions, text="Preview HOME — all 3 joints", command=lambda: self.preview("HOME"))
        self.home_button.pack(side="left")
        self.other_button = ttk.Button(actions, text="Preview OTHER — all 3 joints", command=lambda: self.preview("OTHER"))
        self.other_button.pack(side="left", padx=7)
        ttk.Separator(live).pack(fill="x", pady=3)
        ttk.Label(live, text="Frozen preview — Accept saves these readings", font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(8, 4))
        self.preview_table = self.table(live, ("Joint", "Servo / GPIO", "Mean V", "Min V", "Max V", "Spread mV", "a (deg)"), (110, 125, 120, 115, 115, 130, 120), 3)
        ttk.Label(live, textvariable=self.capture_var, wraplength=1100).pack(anchor="w", pady=8)
        accept = ttk.Frame(live)
        accept.pack(fill="x")
        self.accept_button = ttk.Button(accept, text="Accept preview", command=lambda: self.send("accept", {"preview_id": self.capture["preview_id"]}))
        self.accept_button.pack(side="left")
        self.discard_button = ttk.Button(accept, text="Discard / cancel preview", command=lambda: self.send("discard", {"preview_id": self.capture["preview_id"]}))
        self.discard_button.pack(side="left", padx=7)
        ttk.Label(accept, text="Accepted values are not saved to flash automatically.").pack(side="left", padx=10)
        ttk.Label(saved, textvariable=self.saved_var, wraplength=1100).pack(anchor="w", pady=(0, 8))
        self.saved_table = self.table(saved, ("Leg / joint", "Servo", "HOME V", "HOME a (deg)", "OTHER V", "OTHER a (deg)", "Away from HOME"), (165, 70, 120, 135, 120, 135, 175), 12, rows=12)
        exports = ttk.Frame(saved)
        exports.pack(fill="x", pady=10)
        self.json_button = ttk.Button(exports, text="Save JSON backup", command=self.save_json)
        self.json_button.pack(side="left")
        self.cpp_button = ttk.Button(exports, text="Export installed_endpoints.cpp", command=self.save_cpp)
        self.cpp_button.pack(side="left", padx=7)
        self.copy_button = ttk.Button(exports, text="Copy C++ table", command=self.copy_cpp)
        self.copy_button.pack(side="left")
        ttk.Button(exports, text="Open JSON backup (offline)", command=self.open_json).pack(side="left", padx=7)
        ttk.Label(saved, text="Use the exported file in QuadraLearn_ESP32/lib/Configuration/src/installed_endpoints.cpp, then rebuild/upload.\nHOME and OTHER are physical endpoint labels. The exported table does not apply clearances.", wraplength=1100).pack(anchor="w")
        error_frame = ttk.LabelFrame(frame, text="Last error — stays here until cleared", padding=7)
        error_frame.pack(fill="x", pady=(10, 0))
        ttk.Label(error_frame, textvariable=self.error_var, foreground="#a61c24", wraplength=1000).pack(side="left", fill="x", expand=True)
        ttk.Button(error_frame, text="Clear error", command=lambda: self.error_var.set("No errors.")).pack(side="right")

    @staticmethod
    def table(parent, columns, widths, height, rows=3):
        tree = ttk.Treeview(parent, columns=columns, show="headings", height=height, selectmode="none")
        for column, width in zip(columns, widths):
            tree.heading(column, text=column)
            tree.column(column, width=width, minwidth=35, anchor="w")
        for row in range(rows):
            tree.insert("", "end", iid=str(row), values=["--"] * len(columns))
        tree.pack(fill="x")
        return tree

    @staticmethod
    def set_row(table, row, values):
        values = tuple(str(v) for v in values)
        if tuple(table.item(str(row), "values")) != values:
            table.item(str(row), values=values)  # Do not recreate widgets when live readings change.

    def error(self, text):
        self.error_var.set(text)

    def refresh_ports(self):
        try:
            ports = list_ports()
            self.port_box["values"] = ports
            if ports and self.port_var.get() not in ports:
                self.port_var.set(ports[0])
        except ImportError:
            self.error("Install pyserial with: python -m pip install -r pc_tools/bench_ui/requirements.txt")
        except Exception as exc:
            self.error(str(exc))

    def toggle_connection(self):
        if self.link.connected:
            self.disconnect()
            return
        if not self.port_var.get():
            self.error("Select a COM port first.")
            return
        if self.dirty and not messagebox.askyesno("Unsaved endpoints", "Connecting will replace the displayed records with the ESP32 records. Continue?", parent=self.root):
            return
        try:
            self.link.connect(self.port_var.get())
            self.session = None
            self.ready = False
            self.capture = {"state": "IDLE", "preview_id": 0}
            self.clear_preview()
            self.connect_at = time.monotonic()
            self.last_message_at = self.connect_at
            self.needs_status = True
            self.connection_var.set("Connected; waiting for firmware startup…")
        except Exception as exc:
            self.error(str(exc))
        self.update_buttons()

    def disconnect(self):
        self.link.close()
        self.ready = False
        self.needs_status = False
        self.connection_var.set("Disconnected — saved records remain available for export")
        self.update_buttons()

    def send(self, command, params=None):
        try:
            self.link.request(command, params)
        except Exception as exc:
            self.error(str(exc))
        self.update_buttons()

    def select_leg(self, _event=None):
        self.send("select_leg", {"leg": self.leg_var.get()})

    def preview(self, endpoint):
        self.send("preview", {"leg": self.selected_leg, "endpoint": endpoint})

    def clear_preview(self):
        self.frozen_key = None
        for joint in range(3):
            self.set_row(self.preview_table, joint, (JOINTS[joint], "--", "--", "--", "--", "--", "--"))

    def sample_row(self, item, now_us=None):
        joint = item["joint"]
        lo, hi = item.get("min"), item.get("max")
        spread = (hi - lo) * 1000 if finite(lo) and finite(hi) else None
        a = item.get("a") if item.get("angle_valid") else None
        row = [JOINTS[joint], f'{item.get("servo", "?")} / {item.get("gpio", "?")}', value_text(item.get("V")),
               value_text(lo), value_text(hi), value_text(spread, 1), value_text(a, 2)]
        if now_us is not None:
            newest = item.get("newest_us", 0)
            age = max(0, now_us - newest) / 1000 if newest else None
            interval = item.get("interval_us", 0) / 1000 or None
            problem = item.get("problem", "?")
            if item.get("angle_valid") and problem == "MAPPING_MISSING":
                problem = "V/a OK; q pending"
            row += [item.get("n", 0), value_text(age, 1), value_text(interval, 2), problem]
        return row

    def handle(self, message):
        self.last_message_at = time.monotonic()
        session = message.get("session")
        if session is not None and self.session is not None and session != self.session:
            # Never carry a pending Accept into a new ESP32 boot session.
            self.error("ESP32 restarted. Save any old PC records before reconnecting; RAM captures may have been lost.")
            self.disconnect()
            return
        if session is not None:
            self.session = session
        status = message["status"]
        if status.get("error"):
            self.error(status["error"])
        if message["type"] == "reply" and not message.get("accepted"):
            self.error(f'{message.get("request_command", "Request")}: {message.get("code", "rejected")}')
        if "settings" in status:
            self.settings = status["settings"]
            s = self.settings
            self.ready = True
            self.settings_var.set(f'ADC {s["adc_bits"]}-bit / {s["attenuation_db"]} dB | each joint {s["sample_period_us"]/1000:g} ms | '
                                  f'average {s["average_count"]} samples | preview waits at most {s["preview_timeout_us"]/1e6:g} s | '
                                  f'newest sample age ≤ {s["capture_max_age_us"]/1000:g} ms')
            if s.get("ignored_stored_endpoints"):
                self.error(f'{s["ignored_stored_endpoints"]} stored endpoints were ignored: check servo IDs / calibration range.')
        if "records" in status:
            validate_records(status["records"])
            self.records = copy.deepcopy(status["records"])
            self.dirty = self.dirty or message.get("request_command") == "accept"
            self.show_records()
        leg = status.get("leg", self.selected_leg)
        if leg in LEGS:
            if leg != self.selected_leg:
                for joint in range(3):
                    self.set_row(self.live_table, joint, [JOINTS[joint]] + ["--"] * 10)
            self.selected_leg = leg
            self.leg_var.set(leg)
        if "joints" in status:
            for item in status["joints"]:
                if item.get("joint") in range(3):
                    self.set_row(self.live_table, item["joint"], self.sample_row(item, status.get("now_us", 0)))
        if "timing" in status:
            t = status["timing"]
            worst = max((j.get("max_interval_us", 0) for j in status.get("joints", [])), default=0) / 1000
            self.timing_var.set(f'Feedback call: sampled mean {value_text(t.get("sample_mean_us"),1)} µs; max {value_text(t.get("update_max_us"),0)} µs. '
                                f'Successful samples/s (all joints): {value_text(t.get("samples_per_s"),1)}. Selected-leg max interval: {worst:.2f} ms.')
        capture = status.get("capture")
        if capture:
            self.capture = capture
            state = capture["state"]
            if state == "READY":
                key = (self.session, capture["preview_id"])
                if "joints" in capture:
                    for item in capture["joints"]:
                        self.set_row(self.preview_table, item["joint"], self.sample_row(item))
                    self.frozen_key = key
                self.capture_var.set(f'{capture.get("leg")} {capture.get("endpoint")} — preview #{capture["preview_id"]} frozen. Review all three values, then Accept or Discard.')
            elif state == "WAITING":
                self.clear_preview()
                self.capture_var.set("Waiting for a full, fresh window from all three selected joints…")
            else:
                self.clear_preview()
                code = capture.get("code", state)
                self.capture_var.set({"SAVED_IN_RAM": "Accepted all three endpoints in RAM. Save a backup / C++ export before reset.",
                                      "DISCARDED": "Preview discarded. Previously accepted endpoints are unchanged.",
                                      "IDLE": "Move the leg by hand, let readings settle, then preview HOME or OTHER."}.get(code, code))
                error_key = (self.session, capture.get("preview_id"), code)
                if state == "FAILED" and error_key != self.reported_capture_error:
                    self.reported_capture_error = error_key
                    joint = capture.get("affected_joint", -1)
                    where = f' {JOINTS[joint]}' if joint in range(3) else ""
                    self.error(f'{capture.get("leg", "")} capture{where}: {code}. Previous accepted endpoints are unchanged.')
        self.connection_var.set("Connected — feedback only, no PWM" if self.ready else "Connected; reading firmware settings…")
        self.update_buttons()

    def show_records(self):
        count = 0
        for leg_index, leg in enumerate(self.records):
            for joint, entry in enumerate(leg["joints"]):
                h, o = entry["home"], entry["other"]
                count += int(h is not None) + int(o is not None)
                away = "--"
                if h is not None and o is not None:
                    da = o["a"] - h["a"]
                    away = f'{"a increases" if da > 0 else "a decreases" if da < 0 else "same angle"} ({abs(da):.2f}°)'
                self.set_row(self.saved_table, leg_index * 3 + joint,
                             (f'{leg["leg"]} {JOINTS[joint]}', entry["servo"],
                              value_text(h["V"] if h else None), value_text(h["a"] if h else None, 2),
                              value_text(o["V"] if o else None), value_text(o["a"] if o else None, 2), away))
        self.saved_var.set(f'{count} / 24 endpoint values recorded. HOME and OTHER each contain 3 joints per leg. Save/export before an ESP32 reset.')

    def update_buttons(self):
        online = self.link.connected
        idle = online and self.ready and self.link.pending is None
        state = self.capture.get("state", "IDLE")
        active = state in ("WAITING", "READY")
        def enable(widget, allowed):
            widget.configure(state="normal" if allowed else "disabled")
        self.connect_button.configure(text="Disconnect" if online else "Connect")
        self.port_box.configure(state="disabled" if online else "readonly")
        self.leg_box.configure(state="readonly" if idle and not active else "disabled")
        enable(self.status_button, online and self.link.pending is None)
        enable(self.home_button, idle and not active)
        enable(self.other_button, idle and not active)
        visible = self.frozen_key == (self.session, self.capture.get("preview_id"))
        enable(self.accept_button, idle and state == "READY" and visible)
        enable(self.discard_button, idle and state in ("WAITING", "READY", "FAILED"))
        for button in (self.json_button, self.cpp_button, self.copy_button):
            enable(button, self.records is not None)

    def save_json(self):
        path = filedialog.asksaveasfilename(parent=self.root, defaultextension=".json", initialfile="leg_endpoints.json", filetypes=[("JSON backup", "*.json")])
        if not path:
            return
        try:
            data = session_record(self.records, self.settings, self.session)
            Path(path).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            self.dirty = False
            self.saved_var.set("JSON backup saved: " + path)
        except Exception as exc:
            self.error(str(exc))

    def save_cpp(self):
        path = filedialog.asksaveasfilename(parent=self.root, defaultextension=".cpp", initialfile="installed_endpoints.cpp", filetypes=[("C++ endpoint table", "*.cpp")])
        if not path:
            return
        try:
            Path(path).write_text(export_cpp(self.records), encoding="utf-8")
            self.dirty = False
            self.saved_var.set("C++ table exported. Replace Configuration/src/installed_endpoints.cpp and rebuild/upload to use it.")
        except Exception as exc:
            self.error(str(exc))

    def copy_cpp(self):
        try:
            self.root.clipboard_clear()
            self.root.clipboard_append(export_cpp(self.records))
            self.saved_var.set("C++ table copied. Paste into Configuration/src/installed_endpoints.cpp, then rebuild/upload.")
        except Exception as exc:
            self.error(str(exc))

    def open_json(self):
        if self.link.connected:
            self.error("Disconnect before opening a backup. This displays/exports a file; it does not change ESP32 RAM.")
            return
        if self.dirty and not messagebox.askyesno("Unsaved endpoints", "Replace the displayed records with a backup?", parent=self.root):
            return
        path = filedialog.askopenfilename(parent=self.root, filetypes=[("JSON backup", "*.json")])
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
            if data.get("format") != "quadralearn_installed_endpoints" or data.get("version") != 1:
                raise ValueError("This is not a version 1 QuadraLearn endpoint backup.")
            validate_records(data["records"])
            self.records, self.settings, self.session = data["records"], data.get("settings", {}), data.get("session")
            self.dirty = False
            self.show_records()
            self.saved_var.set("Offline backup opened; no data was sent to the ESP32. You can export its C++ table.")
            self.update_buttons()
        except Exception as exc:
            self.error(str(exc))

    def poll(self):
        try:
            for message in self.link.poll():
                self.handle(message)
                if not self.link.connected:
                    break
            now = time.monotonic()
            if self.link.connected and self.needs_status and now - self.connect_at >= 1.5 and self.link.pending is None:
                self.needs_status = False
                self.send("get_status")
            if self.link.connected and not self.needs_status and now - self.last_message_at > 3:
                self.error("No new messages for 3 seconds. Displayed readings are old; reconnect to resume.")
                self.disconnect()
        except Exception as exc:
            self.error(str(exc))
            self.disconnect()
        self.update_buttons()
        self.root.after(10, self.poll)

    def close(self):
        if self.dirty and not messagebox.askyesno("Unsaved endpoints", "Some accepted endpoints have not been exported. Close anyway?", parent=self.root):
            return
        self.link.close()
        self.root.destroy()


if __name__ == "__main__":
    window = tk.Tk()
    FeedbackWindow(window)
    window.mainloop()
