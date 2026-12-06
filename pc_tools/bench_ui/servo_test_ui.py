"""Supported-robot PWM bench. Firmware owns limits, conversion and movement timing.
Single-joint hold or all twelve holds; move only the selected enabled joint.
Temporary S14 offsets only; no capture editing, walking or automatic enable/resume.
"""

# & "C:\Users\lucas\miniconda3\envs\quadruped\python.exe" "C:\Users\lucas\Desktop\QuadraLearn Project\pc_tools\bench_ui\servo_test_ui.py"

import json
import math
import time
import tkinter as tk
from tkinter import ttk, filedialog

from serial_link import SerialLink, list_ports, BAUD_RATE
from s14_offsets_panel import S14OffsetsPanel, offset_error

LEGS = ("FL", "FR", "RL", "RR")
JOINTS = ("Hip roll", "Hip pitch", "Knee pitch")
MODES = {"Single joint hold": "single_joint", "Whole robot hold": "whole_robot"}


class ServoTestLink(SerialLink):
    """Bench-only additions: avoid reset-line assertion and prioritize Hold/Disable."""
    def __init__(self):
        super().__init__("servo_test")

    def connect(self, name):
        import serial
        self.close()
        port = serial.Serial(port=None, baudrate=BAUD_RATE, timeout=0, write_timeout=0)
        port.dtr = False
        port.rts = False
        port.port = name
        try:
            port.open()
            port.reset_input_buffer()
        except Exception:
            port.close()
            raise
        self.port = port

    def urgent(self, command):
        #Finish any partially transmitted JSON line, then append the urgent request.
        #Its reply supersedes the older one; the shared calibration link is unchanged.
        if command not in ("hold", "disable_pwm"):
            raise ValueError("Only Hold and Disable are urgent commands.")
        self.pending = None
        return self.request(command)


def display_number(value, digits=2):
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return "--"
    return f"{value:.{digits}f}"


class ServoTestApp:
    def __init__(self, root):
        self.root = root
        self.link = ServoTestLink()
        self.status = None
        self.session = None
        self.last_rx = time.monotonic()
        self.last_heartbeat = 0.0
        self.connected_at = 0.0
        self.history = []
        self.queued_action = None
        self.port_var = tk.StringVar()
        self.mode_var = tk.StringVar(value="Single joint hold")
        self.leg_var = tk.StringVar(value="FR")
        self.joint_var = tk.StringVar(value="Hip pitch")
        self.step_var = tk.StringVar(value="")
        self.info = tk.StringVar(value="Connect to the servo_test firmware. Outputs start disabled.")
        self.settings_text = tk.StringVar(value="Bench settings will be read from C++.")
        self.warning = tk.StringVar()
        self.error = tk.StringVar(value="No errors.")
        self.selection = tk.StringVar()
        root.title("QuadraLearn - supported-robot PWM bench")
        root.geometry("1180x850")
        outer = ttk.Frame(root, padding=12)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="Servo PWM bench", font=("Segoe UI", 18, "bold")).pack(anchor="w")
        ttk.Label(outer, text="Support the body; keep all feet clear. Hold preserves the measured pose. It does not level the robot.").pack(anchor="w", pady=(4, 10))
        connection = ttk.Frame(outer)
        connection.pack(fill="x")
        self.ports = ttk.Combobox(connection, textvariable=self.port_var, state="readonly", width=12)
        self.ports.pack(side="left")
        ttk.Button(connection, text="Refresh ports", command=self.refresh_ports).pack(side="left", padx=5)
        self.connect_button = ttk.Button(connection, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left")
        self.read_button = ttk.Button(connection, text="Read status", command=lambda: self.request("get_status"))
        self.read_button.pack(side="left", padx=5)
        self.info_label = ttk.Label(outer, textvariable=self.info, wraplength=1120)
        self.info_label.pack(anchor="w", pady=12)
        choices = ttk.Frame(outer)
        choices.pack(fill="x")
        self.mode_box = ttk.Combobox(choices, textvariable=self.mode_var, values=list(MODES), state="readonly", width=22)
        self.mode_box.pack(side="left")
        self.leg_box = ttk.Combobox(choices, textvariable=self.leg_var, values=LEGS, state="readonly", width=5)
        self.leg_box.pack(side="left", padx=5)
        self.joint_box = ttk.Combobox(choices, textvariable=self.joint_var, values=JOINTS, state="readonly", width=14)
        self.joint_box.pack(side="left")
        for box in (self.mode_box, self.leg_box, self.joint_box):
            box.bind("<<ComboboxSelected>>", lambda event: self.refresh_controls())
        ttk.Label(choices, text="Step [math degrees]:").pack(side="left", padx=(16, 5))
        self.step_entry = ttk.Entry(choices, textvariable=self.step_var, width=8)
        self.step_entry.pack(side="left")
        self.step_var.trace_add("write", lambda *args: self.refresh_controls())
        actions = ttk.Frame(outer)
        actions.pack(fill="x", pady=10)
        self.enable_button = ttk.Button(actions, text="Enable measured hold", command=self.enable)
        self.enable_button.pack(side="left")
        self.minus_button = ttk.Button(actions, text="Move -q", command=lambda: self.move(-1))
        self.minus_button.pack(side="left", padx=(12, 4))
        self.plus_button = ttk.Button(actions, text="Move +q", command=lambda: self.move(1))
        self.plus_button.pack(side="left")
        self.hold_button = ttk.Button(actions, text="Hold / cancel move", command=lambda: self.request("hold", urgent=True))
        self.hold_button.pack(side="left", padx=12)
        self.disable_button = ttk.Button(actions, text="DISABLE PWM", command=lambda: self.request("disable_pwm", urgent=True))
        self.disable_button.pack(side="left")
        ttk.Label(outer, textvariable=self.selection, wraplength=1120).pack(anchor="w")
        ttk.Label(outer, textvariable=self.settings_text).pack(anchor="w", pady=(5, 10))
        self.offset_panel = S14OffsetsPanel(outer, self.apply_offsets, self.error.set)
        self.offset_panel.pack(fill="x", pady=(0, 8))
        columns = ("joint", "pins", "state", "voltage", "a", "q", "command", "pulse", "limits", "feedback")
        self.table = ttk.Treeview(outer, columns=columns, show="headings", height=12, selectmode="browse")
        labels = ("Joint / servo", "PWM / FB", "Output", "Voltage [V]", "Measured a [deg]", "Measured q [deg]",
                  "Command q [deg]", "Pulse [us]", "Allowed q [deg]", "Feedback")
        widths = (145, 75, 80, 85, 110, 110, 110, 75, 125, 80)
        for key, label, width in zip(columns, labels, widths):
            self.table.heading(key, text=label)
            self.table.column(key, width=width, minwidth=55, anchor="center")
        for leg in range(4):
            for joint in range(3):
                self.table.insert("", "end", iid=f"{leg}:{joint}", values=(f"{LEGS[leg]} {JOINTS[joint]}",))
        self.table.pack(fill="x", pady=(0, 8))
        self.table.bind("<<TreeviewSelect>>", self.select_row)
        ttk.Label(outer, textvariable=self.warning, foreground="#9b5700", wraplength=1120).pack(anchor="w")
        ttk.Label(outer, text="After enable, feedback is display-only. Command completion does not prove physical arrival. PWM off does not remove servo power.", wraplength=1120).pack(anchor="w", pady=7)
        errors = ttk.LabelFrame(outer, text="Last error - kept until cleared", padding=7)
        errors.pack(fill="x")
        ttk.Label(errors, textvariable=self.error, foreground="#b00020", wraplength=950).pack(side="left", fill="x", expand=True)
        self.clear_button = ttk.Button(errors, text="Clear error", command=self.clear_error)
        self.clear_button.pack(side="right")
        ttk.Button(outer, text="Export test record...", command=self.export).pack(anchor="w", pady=10)
        self.refresh_ports()
        self.refresh_controls()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(20, self.tick)

    def refresh_ports(self):
        try:
            names = list_ports()
            self.ports["values"] = names
            if names and self.port_var.get() not in names:
                self.port_var.set(names[0])
        except Exception as exc:
            self.error.set(str(exc))

    def toggle_connection(self):
        if self.link.connected:
            self.link.close()
            self.queued_action = None
            self.info.set("Disconnected. Firmware will pause movement after its PC timeout and keep PWM holding.")
            self.connect_button["text"] = "Connect"
            self.status = None
        else:
            try:
                self.link.connect(self.port_var.get())
                self.queued_action = None
                self.status = None
                self.connected_at = self.last_rx = time.monotonic()
                self.last_heartbeat = self.connected_at
                self.connect_button["text"] = "Disconnect"
                self.info.set("Connected; reading actual output state. No automatic movement.")
                self.request("get_status")
            except Exception as exc:
                self.error.set(str(exc))
        self.refresh_controls()

    def selected_joint(self):
        return LEGS.index(self.leg_var.get()), JOINTS.index(self.joint_var.get())

    def parameters(self):
        l, j = self.selected_joint()
        return dict(leg=l, joint=j, session=self.status["session"], control_epoch=self.status["control_epoch"])

    def request(self, command, params=None, urgent=False):
        try:
            if urgent:
                self.queued_action = None
                self.link.urgent(command)
            else:
                if self.link.pending and self.link.pending[1] in ("heartbeat", "get_status") and command not in ("heartbeat", "get_status"):
                    if self.queued_action:
                        raise RuntimeError("One operator request is already waiting for the current read reply.")
                    self.queued_action = (command, params)
                    self.refresh_controls()
                    return
                self.link.request(command, params)
            self.history.append(dict(pc_time=time.time(), request=command, params=params or {}))
        except Exception as exc:
            self.error.set(str(exc))
        self.refresh_controls()

    def apply_offsets(self, feedback_V, pwm_us):
        if self.status is None:
            return
        params = dict(session=self.status["session"], control_epoch=self.status["control_epoch"],
                      feedback_V=feedback_V, pwm_us=pwm_us)
        self.request("set_s14_offsets", params)

    def enable(self):
        if self.status is None:
            return
        params = self.parameters()
        params["mode"] = MODES[self.mode_var.get()]
        self.request("enable_hold", params)

    def move(self, sign):
        if self.status is None:
            return
        try:
            step = float(self.step_var.get())
            if not math.isfinite(step) or step <= 0 or step > self.status["settings"]["max_step_deg"]:
                raise ValueError("Enter a positive step within the firmware's displayed maximum.")
            params = self.parameters()
            params["delta_deg"] = sign * step
            self.request("move_by", params)
        except (ValueError, KeyError) as exc:
            self.error.set(str(exc))

    def select_row(self, event=None):
        selected = self.table.selection()
        if selected:
            l, j = map(int, selected[0].split(":"))
            self.leg_var.set(LEGS[l]); self.joint_var.set(JOINTS[j])
            self.refresh_controls()

    def apply_message(self, message):
        self.history.append(dict(pc_time=time.time(), message=message))
        if message.get("type") == "reply" and not message.get("accepted", False):
            self.error.set(offset_error(message.get("code", "Request rejected")))
        status = message["status"]
        if status.get("light"):
            return
        if "settings" not in status or "joints" not in status:
            raise ValueError("Use matching servo_test firmware and Python files.")
        if self.session != status["session"]:
            if self.session is not None:
                self.queued_action = None
                self.error.set("ESP32 session changed (reset/reboot). Inspect the robot; no automatic enable or resume.")
            self.session = status["session"]
            self.step_var.set(str(status["settings"]["step_deg"]))
        self.status = status
        self.offset_panel.update_status(status.get("s14_offsets"), status["session"])
        if status["state"] != "DISABLED":
            self.mode_var.set(next(name for name, value in MODES.items() if value == status["mode"]))
        s = status["settings"]
        paused = " | PC timeout: unfinished move discarded; new explicit move required" if status["pc_paused"] else ""
        self.info.set(f'{status["state"]} | {status["mode"]} | ESP32 session {status["session"]}{paused}')
        self.settings_text.set(f'Max step {s["max_step_deg"]:g} deg | ramp {s["speed_deg_s"]:g} deg/s | '
                               f'PC timeout {s["pc_timeout_us"]/1e6:g} s | settings: servo_test_settings.h')
        bad = []
        for row in status["joints"]:
            l, j = row["leg"], row["joint"]
            values = (f'{LEGS[l]} {JOINTS[j]} / {row["servo_id"]}', f'{row["pwm_gpio"]} / {row["feedback_gpio"]}',
                      row["channel"], display_number(row["voltage_V"], 3), display_number(row["measured_a_deg"]),
                      display_number(row["measured_q_deg"]), display_number(row["command_q_deg"]),
                      display_number(row["pulse_us"], 0), f'{display_number(row["min_q_deg"])} .. {display_number(row["max_q_deg"])}',
                      "VALID" if row["fresh"] else "NOT FRESH")
            #Keep row objects and selections; rebuilding widgets caused blinking in the old bench.
            self.table.item(f"{l}:{j}", values=values)
            if row["channel"] == "ENABLED" and not row["fresh"]:
                bad.append(f"{LEGS[l]} {JOINTS[j]}")
        self.warning.set("Feedback warning only; PWM unchanged: " + ", ".join(bad) if bad else "")
        if status["last_error"]:
            self.error.set(offset_error(status["last_error"]))
        self.refresh_controls()

    def refresh_controls(self):
        if not hasattr(self, "enable_button"):
            return
        connected = self.link.connected
        pending = self.queued_action is not None or (self.link.pending is not None and self.link.pending[1] not in ("heartbeat", "get_status"))
        ready = connected and self.status is not None
        state = self.status["state"] if ready else "UNKNOWN"
        l, j = self.selected_joint()
        row = next((r for r in self.status["joints"] if r["leg"] == l and r["joint"] == j), None) if ready else None
        def enabled(widget, yes):
            widget.state(["!disabled"] if yes else ["disabled"])
        if ready:
            self.offset_panel.set_enabled(self.status.get("s14_offsets", {}).get("editable", False) and not pending)
        else:
            self.offset_panel.disconnected()
        enabled(self.read_button, connected and self.link.pending is None and not pending)
        enabled(self.enable_button, ready and state == "DISABLED" and not pending)
        for button in (self.minus_button, self.plus_button):
            enabled(button, ready and state == "HOLDING" and row and row["channel"] == "ENABLED" and not pending)
        #Urgent actions are independent of pending replies or local knowledge of firmware state.
        enabled(self.hold_button, connected)
        enabled(self.disable_button, connected)
        enabled(self.mode_box, state == "DISABLED" or not connected)
        if state == "DISABLED":
            text = "Enable uses fresh measured q and the shared cleared limits. Starting outside those limits is rejected, not clamped."
        elif row and row["channel"] != "ENABLED":
            text = "Selected joint is not enabled. Disable PWM before enabling a different single joint or changing the hold mode."
        else:
            text = "+q / -q changes the mathematical angle. Other enabled joints hold their targets. One movement at a time."
        self.selection.set(text)

    def clear_error(self):
        if self.link.connected and not self.link.pending:
            self.request("clear_error")
            self.error.set("No errors.")
        elif not self.link.connected:
            self.error.set("No errors.")

    def export(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", initialfile="servo_test_observation.json",
                                         filetypes=[("JSON record", "*.json")])
        if path:
            try:
                with open(path, "w", encoding="utf-8") as stream:
                    json.dump(dict(application="servo_test", latest=self.status, events=self.history), stream, indent=2, allow_nan=False)
            except Exception as exc:
                self.error.set(str(exc))

    def tick(self):
        now = time.monotonic()
        try:
            if self.link.connected:
                for message in self.link.poll():
                    self.last_rx = now
                    self.apply_message(message)
                if self.queued_action and self.link.pending is None:
                    command, params = self.queued_action
                    self.queued_action = None
                    self.request(command, params)
                if self.status and self.link.pending is None:
                    interval = self.status["settings"]["heartbeat_us"] / 1e6
                    if now - self.last_heartbeat >= interval:
                        self.last_heartbeat = now
                        self.request("heartbeat")
                if now-self.last_rx > 2.0 and self.status is None and not self.link.pending:
                    self.request("get_status")  #Read only; startup/reconnect never retries motion.
        except Exception as exc:
            self.error.set(str(exc))
            self.link.close()
            self.queued_action = None
            self.status = None
            self.connect_button["text"] = "Connect"
            self.info.set("Communication interrupted. Firmware pauses on its timeout; no automatic resume.")
        self.refresh_controls()
        self.root.after(20, self.tick)

    def close(self):
        self.link.close()  #Closing the UI must not silently disable the robot's holds.
        self.root.destroy()


def main():
    root = tk.Tk()
    ServoTestApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
