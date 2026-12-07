"""Normal robot controls: preparation, grounded posture and explicit disable.
Uses the production JSON contract that the Raspberry Pi will use later.
Grounded IMU correction stays active through crawl and nominal restoration.
"""

# & "C:\Users\lucas\miniconda3\envs\quadruped\python.exe" "C:\Users\lucas\Desktop\QuadraLearn Project\pc_tools\robot_ui\robot_ui.py"

import copy
import json
import math
import time
import tkinter as tk
from tkinter import ttk, filedialog

from robot_link import RobotLink, list_ports
from attitude_panel import AttitudePanel, fault_message
from walking_panel import WalkingPanel


def posture_from_entries(height_mm, roll_deg, pitch_deg):
    values = tuple(float(v) for v in (height_mm, roll_deg, pitch_deg))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Enter finite height, roll and pitch values.")
    return dict(height_m=values[0]/1000, roll_rad=math.radians(values[1]),
                pitch_rad=math.radians(values[2]))


def describe_result(message):
    text = message.get("code", "Unknown result")
    details = message.get("details", {})
    legs, joints = ("FL", "FR", "RL", "RR"), ("hip roll", "hip pitch", "knee pitch")
    leg, joint = details.get("leg", -1), details.get("joint", -1)
    if isinstance(leg, int) and 0 <= leg < 4:
        text += " | " + legs[leg]
    if isinstance(joint, int) and 0 <= joint < 3:
        text += " " + joints[joint]
    if details.get("has_angle_details"):
        try:
            q, low, high = (math.degrees(details[key]) for key in ("angle_rad", "minimum_rad", "maximum_rad"))
            text += f" | q={q:.2f}°, allowed {low:.2f}° to {high:.2f}°"
        except (TypeError, KeyError):
            pass
    return text


class RobotApp:
    application_id = "robot_preparation"
    environment = "robot"
    window_title = "QuadraLearn - normal robot posture"
    heading = "Robot posture and crawl"
    history_limit = 2000
    export_name = "robot_attitude_observation.json"

    def __init__(self, root):
        self.root, self.link = root, RobotLink()
        self.info = None
        self.status = None
        self.boot_id = None
        self.posture_loaded = False
        self.heartbeat_confirmed = False
        self.last_heartbeat_sent = 0.0
        self.last_status_received = 0.0
        self.fault_seen = None
        self.queued_action = None
        self.history = []
        self.history_dropped = 0
        self.port = tk.StringVar()
        self.baud = tk.StringVar(value="115200")  # Opening the port precedes get_info.
        self.height = tk.StringVar()
        self.roll = tk.StringVar()
        self.pitch = tk.StringVar()
        self.supported = tk.BooleanVar(value=False)
        self.connection_text = tk.StringVar(value="Disconnected")
        self.state_text = tk.StringVar(value=f"Upload env:{self.environment}; outputs start disabled.")
        self.progress_text = tk.StringVar(value="No preparation requested.")
        self.posture_text = tk.StringVar(value="Defaults will be read from the ESP32.")
        self.planned_text = tk.StringVar(value="Planned posture unavailable before preparation.")
        self.link_text = tk.StringVar(value="Heartbeat timing will be read from the ESP32.")
        self.warning = tk.StringVar()
        self.error = tk.StringVar(value="No errors.")
        self.result = tk.StringVar()
        root.title(self.window_title)
        root.geometry("1000x920")
        root.minsize(940, 720)
        outer = ttk.Frame(root, padding=14)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text=self.heading, font=("Segoe UI", 18, "bold")).pack(anchor="w")
        ttk.Label(outer, text="Support the body with all feet clear → Prepare → place on the floor → On the floor.",
                  wraplength=950).pack(anchor="w", pady=6)
        connection = ttk.Frame(outer)
        connection.pack(fill="x", pady=8)
        self.ports = ttk.Combobox(connection, textvariable=self.port, state="readonly", width=12)
        self.ports.pack(side="left")
        ttk.Button(connection, text="Refresh ports", command=self.refresh_ports).pack(side="left", padx=5)
        ttk.Label(connection, text="Baud").pack(side="left", padx=(8, 3))
        ttk.Entry(connection, textvariable=self.baud, width=9).pack(side="left")
        self.connect_button = ttk.Button(connection, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=8)
        ttk.Label(connection, textvariable=self.connection_text).pack(side="left")
        ttk.Label(outer, textvariable=self.link_text).pack(anchor="w")
        posture = ttk.LabelFrame(outer, text="Standing posture — before Prepare or on the floor with Start off", padding=10)
        posture.pack(fill="x", pady=12)
        for label, variable in (("Body-origin height [mm]", self.height), ("Roll [°]", self.roll), ("Pitch [°]", self.pitch)):
            ttk.Label(posture, text=label).pack(side="left", padx=(0, 5))
            ttk.Entry(posture, textvariable=variable, width=9).pack(side="left", padx=(0, 12))
        self.apply_button = ttk.Button(posture, text="Apply posture", command=self.apply_posture)
        self.apply_button.pack(side="left")
        ttk.Label(outer, textvariable=self.posture_text, wraplength=950).pack(anchor="w")
        ttk.Label(outer, textvariable=self.planned_text, wraplength=950).pack(anchor="w", pady=4)
        ttk.Checkbutton(outer, text="I support the body and all feet are clear.",
                        variable=self.supported, command=self.refresh_controls).pack(anchor="w", pady=10)
        actions = ttk.Frame(outer)
        actions.pack(fill="x", pady=6)
        self.prepare_button = ttk.Button(actions, text="Prepare", command=self.prepare)
        self.prepare_button.pack(side="left")
        self.floor_button = ttk.Button(actions, text="On the floor", command=lambda: self.queue("confirm_on_floor"))
        self.floor_button.pack(side="left", padx=8)
        self.read_button = ttk.Button(actions, text="Read status", command=lambda: self.queue("get_status"))
        self.read_button.pack(side="left")
        self.disable_button = ttk.Button(actions, text="DISABLE PWM", command=self.disable)
        self.disable_button.pack(side="left", padx=20)
        ttk.Label(outer, textvariable=self.state_text, font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(12, 4))
        ttk.Label(outer, textvariable=self.progress_text, wraplength=950).pack(anchor="w")
        ttk.Label(outer, textvariable=self.result, wraplength=950).pack(anchor="w", pady=6)
        ttk.Button(outer, text="Export observation...", command=self.export).pack(side="bottom", anchor="w", pady=6)
        errors = ttk.LabelFrame(outer, text="Last error — retained until cleared", padding=8)
        errors.pack(side="bottom", fill="x", pady=4)
        ttk.Label(errors, textvariable=self.error, foreground="#b00020", wraplength=820).pack(side="left", fill="x", expand=True)
        ttk.Button(errors, text="Clear display", command=lambda: self.error.set("No errors.")).pack(side="right")
        tabs = ttk.Notebook(outer)
        self.tabs = tabs
        tabs.pack(fill="both", expand=True, pady=5)
        overview = ttk.Frame(tabs, padding=5)
        self.attitude_panel = AttitudePanel(tabs)
        tabs.add(overview, text="Operations")
        tabs.add(self.attitude_panel, text="Attitude correction")
        self.walking_panel = WalkingPanel(tabs, self)
        tabs.add(self.walking_panel, text="Walking")
        self.operations = ttk.Treeview(overview, columns=("operation", "id", "result", "stage"), show="headings", height=4)
        for key, label, width in (("operation", "Operation", 200), ("id", "Request ID", 95),
                                  ("result", "Result", 190), ("stage", "Stage", 320)):
            self.operations.heading(key, text=label)
            self.operations.column(key, width=width, anchor="w")
        for command in ("set_posture", "prepare", "confirm_on_floor", "start", "stop", "disable_pwm"):
            self.operations.insert("", "end", iid=command, values=(command, "--", "OP_NONE", "--"))
        self.operations.pack(fill="x", pady=8)
        ttk.Label(overview, textvariable=self.warning, foreground="#9b5700", wraplength=950).pack(anchor="w")
        ttk.Label(overview, text="After On the floor, IMU correction stays active. Use Walking for crawl and nominal return.",
                  wraplength=950).pack(anchor="w", pady=8)
        self.refresh_ports()
        self.refresh_controls()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(20, self.tick)

    def refresh_ports(self):
        try:
            ports = list_ports()
            self.ports["values"] = ports
            if ports and self.port.get() not in ports:
                self.port.set(ports[0])
        except Exception as exc:
            self.error.set(str(exc))

    def record(self, direction, message):
        self.history.append(dict(pc_time_s=time.time(), direction=direction, message=copy.deepcopy(message)))
        if len(self.history) > self.history_limit:
            self.history_dropped += len(self.history) - self.history_limit
            self.history = self.history[-self.history_limit:]

    def send(self, module, command, params=None, urgent=False):
        message = self.link.request(module, command, params, urgent)
        self.record("sent", message)
        if module == "system" and command == "heartbeat":
            self.last_heartbeat_sent = time.monotonic()

    def toggle_connection(self):
        if self.link.connected:
            self.disconnect()
            return
        try:
            self.link.connect(self.port.get(), int(self.baud.get()))
            self.info = self.status = self.boot_id = None
            self.posture_loaded = self.heartbeat_confirmed = False
            self.walking_panel.loaded = False
            if hasattr(self, "test_loaded"):
                self.test_loaded = False
            self.queued_action = None
            self.supported.set(False)
            self.send("system", "get_info")
        except Exception as exc:
            self.disconnect()
            self.error.set(str(exc))
        self.refresh_controls()

    def disconnect(self):
        self.link.close()
        self.queued_action = None
        self.heartbeat_confirmed = False
        self.supported.set(False)
        self.connection_text.set("Disconnected — movement will not resume automatically.")
        self.refresh_controls()

    def queue(self, command, params=None, module="locomotion"):
        if not self.link.connected or not self.info:
            self.error.set("Connect and wait for the firmware information.")
            return
        if self.queued_action:
            self.error.set("An operator request is already queued.")
            return
        self.queued_action = (command, params) if module == "locomotion" else (command, params, module)
        self.refresh_controls()

    def apply_posture(self):
        try:
            self.queue("set_posture", posture_from_entries(self.height.get(), self.roll.get(), self.pitch.get()))
        except (ValueError, OverflowError) as exc:
            self.error.set(str(exc))

    def prepare(self):
        if not self.supported.get():
            self.error.set("Support the body with all feet clear before Prepare.")
            return
        try:
            requested = posture_from_entries(self.height.get(), self.roll.get(), self.pitch.get())
            stored = self.status["requested_posture"]
            if any(abs(requested[k]-stored[k]) > 1e-8 for k in requested):
                raise ValueError("Apply the edited posture and wait for its status before Prepare.")
            self.queue("prepare")
        except (ValueError, KeyError, TypeError) as exc:
            self.error.set(str(exc))

    def disable(self):
        try:
            self.queued_action = None
            self.supported.set(False)
            self.send("locomotion", "disable_pwm", urgent=True)
        except Exception as exc:
            self.error.set(str(exc))

    def receive(self, message):
        self.record("received", message)
        if message.get("type") == "reply":
            command = message.get("request_command", "")
            if not message.get("accepted"):
                self.error.set(describe_result(message))
            elif command == "get_info":
                info = message.get("info", {})
                if info.get("application") != self.application_id:
                    raise ValueError(f"Upload env:{self.environment}; this window requires its matching firmware.")
                for key in ("heartbeat_interval_us", "heartbeat_timeout_us", "status_period_us"):
                    if not isinstance(info.get(key), (int, float)) or info[key] <= 0:
                        raise ValueError("Firmware did not provide valid communication timing.")
                self.info = info
                self.link_text.set(f"Heartbeat {info['heartbeat_interval_us']/1000:g} ms | "
                                   f"loss timeout {info['heartbeat_timeout_us']/1000:g} ms | "
                                   f"status {info['status_period_us']/1000:g} ms")
            elif command == "heartbeat":
                self.heartbeat_confirmed = True
            else:
                self.result.set(f"{command}: {describe_result(message)} — admission reply; see operation progress below.")
        if message.get("module") == "locomotion" and isinstance(message.get("status"), dict):
            s = message["status"]
            if self.boot_id is not None and s.get("boot_id") != self.boot_id:
                raise RuntimeError("ESP32 restarted. Reconnect and inspect its state; no request was replayed.")
            self.boot_id = s.get("boot_id")
            self.status = s
            self.last_status_received = time.monotonic()
            posture = s["requested_posture"]
            if not self.posture_loaded:
                self.height.set(f"{posture['height_m']*1000:.12g}")
                self.roll.set(f"{math.degrees(posture['roll_rad']):.12g}")
                self.pitch.set(f"{math.degrees(posture['pitch_rad']):.12g}")
                self.posture_loaded = True
            self.posture_text.set(f"Requested: body height {posture['height_m']*1000:.2f} mm, "
                                  f"roll {math.degrees(posture['roll_rad']):.2f}°, pitch {math.degrees(posture['pitch_rad']):.2f}°.")
            if s.get("planned_posture_valid"):
                planned = s["planned_posture"]
                self.planned_text.set(f"Planned (not measured): {planned['height_m']*1000:.2f} mm, "
                                      f"roll {math.degrees(planned['roll_rad']):.2f}°, pitch {math.degrees(planned['pitch_rad']):.2f}°.")
            else:
                self.planned_text.set("Planned posture unavailable — not a measured IMU value.")
            self.state_text.set(f"{s['state']} | {s['pwm_state']} | floor confirmed: {s['floor_confirmed']}")
            for command in ("set_posture", "prepare", "confirm_on_floor", "start", "stop", "disable_pwm"):
                op = s.get("command", {}).get(command, {}).get("latest", {})
                self.operations.item(command, values=(command, op.get("request_id", "--"), op.get("result", "OP_NONE"), op.get("stage", "--")))
            if s["state"] == "STATE_WAITING_FOR_FLOOR":
                self.progress_text.set("Preparation completed and holding. Check the physical pose, place on the floor, then click On the floor.")
            elif s["state"] == "STATE_FAULT_HOLD":
                self.progress_text.set("Paused: holding all targets. Restore IMU/link health, then Apply posture explicitly to continue."
                                       if self.recoverable_hold(s) else
                                       "Interrupted: holding last valid targets. Inspect the error; support → Disable PWM → fresh Prepare.")
            elif s["state"] in ("STATE_WALKING", "STATE_PAUSING", "STATE_STOPPING", "STATE_FAULT_STOPPING") or s.get("start_active"):
                op = s.get("command", {}).get("stop", {}).get("latest", {})
                self.progress_text.set(f"{s['state']} | Stop: {op.get('result', '--')} / {op.get('stage', '--')}. "
                                       "IMU correction is active. See Walking for phase/support and explicit stopping.")
            elif s["floor_confirmed"]:
                self.supported.set(False)
                op = s.get("command", {}).get("set_posture", {}).get("latest", {})
                self.progress_text.set(f"Grounded posture: {op.get('result', 'OP_NONE')} / {op.get('stage', '--')}. "
                                       "Apply height / roll / pitch; Start remains off. IMU correction continues after the planned move finishes.")
            else:
                op = s.get("command", {}).get("prepare", {}).get("latest", {})
                self.progress_text.set(f"Preparation: {op.get('result', 'OP_NONE')} / {op.get('stage', '--')}")
            self.warning.set(" | ".join(p["code"] for p in s.get("problem", [])))
            fault = s.get("last_fault", {})
            if fault.get("valid"):
                identity = (self.boot_id, fault.get("occurred_at_us"), fault.get("code"))
                if identity != self.fault_seen:
                    self.fault_seen = identity
                    self.error.set(fault_message(fault))

        if (self.status or {}).get("state") == "STATE_FAULT_HOLD" and (self.status or {}).get("crawl", {}).get("valid"):
            self.progress_text.set("Targets held; no automatic resume. Restore IMU/link health, then Stop / return to nominal. "
                                   "If the checked landing cannot run, support the robot before Disable PWM.")
        self.attitude_panel.update_status(self.status or {}, self.info)

    @staticmethod
    def recoverable_hold(status):
        faults = [p["code"] for p in status.get("problem", []) if p.get("severity") == "FAULT"]
        return (status.get("state") == "STATE_FAULT_HOLD" and status.get("floor_confirmed")
                and status.get("prepared") and status.get("planned_posture_valid")
                and status.get("pwm_state") == "PWM_ENABLED" and status.get("crawl", {}).get("all_feet_down", True) and bool(faults)
                and all(code in ("LOCO_CONTROL_LINK_LOST", "LOCO_IMU_INVALID", "LOCO_IMU_STALE") for code in faults))

    def refresh_controls(self):
        connected = self.link.connected
        self.connect_button["text"] = "Disconnect" if connected else "Connect"
        if connected:
            self.connection_text.set("Connected; heartbeat active" if self.heartbeat_confirmed else "Connecting / reading firmware settings")
        ready = connected and self.info is not None and self.status is not None and self.heartbeat_confirmed
        available = ready and self.queued_action is None
        state = self.status.get("state") if self.status else None
        off = self.status.get("pwm_state") == "PWM_DISABLED" if self.status else False
        grounded = bool(self.status and self.info and self.info.get("grounded_posture_available")
                        and self.status.get("floor_confirmed") and not self.status.get("start_active")
                        and (state == "STATE_STANDING" or self.recoverable_hold(self.status)))
        for button, allowed in ((self.apply_button, available and (state == "STATE_DISABLED" or grounded)),
                                (self.prepare_button, available and state == "STATE_DISABLED" and off and self.supported.get()),
                                (self.floor_button, available and state == "STATE_WAITING_FOR_FLOOR"),
                                (self.read_button, connected and self.info is not None and self.queued_action is None),
                                (self.disable_button, connected)):
            button["state"] = "normal" if allowed else "disabled"
        if hasattr(self, "walking_panel"):
            self.walking_panel.update_status(available)

    def tick(self):
        try:
            for message in self.link.poll():
                self.receive(message)
            if self.link.connected and self.info and self.link.pending is None:
                due = time.monotonic()-self.last_heartbeat_sent >= self.info["heartbeat_interval_us"]/1e6
                if not self.heartbeat_confirmed:
                    self.send("system", "heartbeat")
                elif self.queued_action:
                    command, params = self.queued_action[:2]
                    module = self.queued_action[2] if len(self.queued_action) > 2 else "locomotion"
                    self.queued_action = None
                    self.send(module, command, params)
                elif due:
                    self.send("system", "heartbeat")
        except Exception as exc:
            self.disconnect()
            self.error.set(str(exc))
        self.refresh_controls()
        self.root.after(20, self.tick)

    def export(self):
        filename = filedialog.asksaveasfilename(defaultextension=".json", initialfile=self.export_name,
                                              filetypes=[("JSON", "*.json")])
        if filename:
            with open(filename, "w", encoding="utf-8") as file:
                json.dump(dict(application=self.application_id, info=self.info, status=self.status,
                               last_error=self.error.get(), history=self.history,
                               history_truncated=self.history_dropped > 0, history_dropped=self.history_dropped), file, indent=2, allow_nan=False)

    def close(self):
        self.link.close()  # Stops heartbeat; never silently sends Disable PWM.
        self.root.destroy()


def main():
    root = tk.Tk()
    RobotApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
