"""Finite support-shift trial. Reuses normal robot controls, heartbeat and attitude display."""
import copy
import math
from pathlib import Path
import sys
import tkinter as tk
from tkinter import ttk

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ui"))
from robot_ui import RobotApp, describe_result, fault_message

LEGS = ("FL", "FR", "RL", "RR")
MODES = {"Shift only": "shift_only", "Lift / hold / lower": "lift_only", "Lift / step / lower": "small_step"}
# Labels and unit conversion only; defaults and allowed ranges come from C++.
FIELDS = (
    ("margin_m", "Support margin [mm]", 1000),
    ("trim_forward_m", "Selected leg: forward trim [mm]", 1000),
    ("trim_left_m", "Selected leg: left trim [mm]", 1000),
    ("swing_lift_m", "Foot lift [mm]", 1000),
    ("step_forward_m", "Forward foot travel [mm]", 1000),
    ("shift_speed_m_s", "Body shift speed [mm/s]", 1000),
    ("foot_speed_m_s", "Foot speed [mm/s]", 1000),
    ("minimum_motion_s", "Minimum movement time [s]", 1),
    ("shift_hold_s", "Hold after shift [s]", 1),
    ("raised_hold_s", "Hold with foot up [s]", 1),
    ("maximum_shift_m", "Maximum body shift [mm]", 1000),
    ("com_allowance_m", "Extra model margin [mm]", 1000),
    ("correction_reserve_rad", "Preview tilt reserve [°]", 180 / math.pi),
)
EXPLANATIONS = {
    "LOCO_SUPPORT_MARGIN": "The predicted CoM is too close to/outside a support edge. Review the margin and trim direction.",
    "LOCO_SUPPORT_GEOMETRY": "The planned supporting feet do not form a usable flat support polygon.",
    "LOCO_SHIFT_LIMIT": "The required shift exceeds Maximum body shift. Increasing it still requires a valid full-path check.",
    "LOCO_JOINT_LIMIT": "The corrected path reaches an installed joint limit. Try less shift/lift/travel or another standing height.",
    "LOCO_UNREACHABLE_TARGET": "The corrected foot target is outside the leg's mathematical reach.",
    "LOCO_RATE_LIMIT": "No complete joint batch met the commanded speed cap; the last valid targets are held.",
    "LOCO_TRIAL_BUSY": "Finish this attempt, or explicitly recover its landing, before changing posture/settings.",
}


def tuning_params(entries, leg, bounds):
    params = {"leg": leg}
    for key, label, scale in FIELDS:
        value = float(entries[key]) / scale
        if not math.isfinite(value):
            raise ValueError(f"{label}: enter a finite number.")
        low, high = bounds[key]
        if not low - 1e-9 <= value <= high + 1e-9:
            raise ValueError(f"{label}: firmware permits {low * scale:g} to {high * scale:g}.")
        params[key] = value
    return params


class SupportStepApp(RobotApp):
    application_id = "support_step"
    environment = "support_step"
    window_title = "QuadraLearn - support shift and single-leg trial"
    heading = "Support shift and single-leg trial"
    export_name = "support_step_observation.json"

    def __init__(self, root):
        self.accepted_settings = None
        self.trial_identity = None
        super().__init__(root)
        self.leg = tk.StringVar(value="FR")
        self.mode = tk.StringVar(value="Shift only")
        self.trial_text = tk.StringVar(value="Connect to env:support_step to read its settings.")
        self.shift_text = tk.StringVar()
        self.settings_text = tk.StringVar(value="Tuning applies between attempts and stays in ESP32 RAM only.")
        self.fields = {key: tk.StringVar() for key, _, _ in FIELDS}
        page = ttk.Frame(self.tabs)
        self.tabs.insert(0, page, text="Support shift / single step")
        self.tabs.select(page)
        view = tk.Canvas(page, highlightthickness=0)
        scroll = ttk.Scrollbar(page, orient="vertical", command=view.yview)
        scroll.pack(side="right", fill="y")
        view.pack(side="left", fill="both", expand=True)
        view.configure(yscrollcommand=scroll.set)
        content = ttk.Frame(view, padding=8)
        slot = view.create_window(0, 0, anchor="nw", window=content)
        content.bind("<Configure>", lambda event: view.configure(scrollregion=view.bbox("all")))
        view.bind("<Configure>", lambda event: view.itemconfigure(slot, width=event.width))
        ttk.Label(content, text="One attempt: shift → hold → lift → hold → optional step → lower → hold.",
                  font=("Segoe UI", 10, "bold")).pack(anchor="w")
        ttk.Label(content, text="Height and requested roll/pitch stay fixed for the attempt. IMU correction remains active. "
                  "Change height with Apply posture between attempts. Start with Shift only.", wraplength=925).pack(anchor="w", pady=4)
        choice = ttk.Frame(content)
        choice.pack(fill="x", pady=5)
        ttk.Label(choice, text="Leg").pack(side="left")
        self.leg_choice = ttk.Combobox(choice, textvariable=self.leg, values=LEGS, state="readonly", width=5)
        self.leg_choice.pack(side="left", padx=8)
        self.leg_choice.bind("<<ComboboxSelected>>", lambda event: self.load_trims())
        self.mode_choice = ttk.Combobox(choice, textvariable=self.mode, values=tuple(MODES), state="readonly", width=23)
        self.mode_choice.pack(side="left")
        self.read_settings_button = ttk.Button(choice, text="Reload accepted tuning", command=lambda: self.trial_queue("get_settings"))
        self.read_settings_button.pack(side="left", padx=10)
        columns = ttk.Frame(content)
        columns.pack(fill="x", pady=5)
        tuning = ttk.LabelFrame(columns, text="Shared motion tuning (RAM) — positive forward / positive left", padding=7)
        tuning.pack(side="left", fill="both", expand=True)
        for row, (key, label, _) in enumerate(FIELDS):
            ttk.Label(tuning, text=label).grid(row=row, column=0, sticky="w", pady=1)
            ttk.Entry(tuning, textvariable=self.fields[key], width=10).grid(row=row, column=1, padx=8)
        self.apply_tuning_button = ttk.Button(tuning, text="Apply tuning (RAM)", command=self.apply_tuning)
        self.apply_tuning_button.grid(row=len(FIELDS), column=0, columnspan=2, sticky="w", pady=7)
        drawing = ttk.Frame(columns)
        drawing.pack(side="left", fill="both", expand=True, padx=8)
        ttk.Label(drawing, text="Planned support — top view; forward ↑").pack(anchor="w")
        self.support_canvas = tk.Canvas(drawing, width=330, height=285, background="#f4f7fb", highlightthickness=0)
        self.support_canvas.pack(fill="both", expand=True)
        self.support_canvas.bind("<Configure>", lambda event: self.draw_support())
        ttk.Label(drawing, text="Blue: planned contacts | orange: selected foot in air\nRed dot: estimated CoM | +: chassis origin\nNo contact sensing or measured balance guarantee.",
                  wraplength=350).pack(anchor="w", pady=5)
        actions = ttk.Frame(page, padding=6)
        actions.pack(fill="x", before=view)
        self.preview_button = ttk.Button(actions, text="Check only", command=lambda: self.attempt(False))
        self.run_button = ttk.Button(actions, text="Check + run once", command=lambda: self.attempt(True))
        self.stop_trial_button = ttk.Button(actions, text="Stop / land / hold", command=lambda: self.trial_queue("stop"))
        self.recover_button = ttk.Button(actions, text="Recover / land / hold", command=lambda: self.trial_queue("recover_land"))
        for button in (self.preview_button, self.run_button, self.stop_trial_button, self.recover_button):
            button.pack(side="left", padx=(0, 7))
        ttk.Label(content, textvariable=self.settings_text, wraplength=925).pack(anchor="w", pady=4)
        ttk.Label(page, textvariable=self.trial_text, font=("Segoe UI", 10, "bold"), wraplength=925).pack(anchor="w", pady=4, before=view)
        ttk.Label(content, textvariable=self.shift_text, wraplength=925).pack(anchor="w")
        ttk.Label(content, text="After lowering, the robot holds the reached shift; it does not automatically centre again. "
                  "Repeated lift-only tests do not add the same trim repeatedly. A small step changes that foot's next starting position.",
                  wraplength=925).pack(anchor="w", pady=6)
        ttk.Label(content, text="For the first test with feet clear: keep supporting the body after Prepare; On the floor confirms only "
                  "the virtual floor for this supported rehearsal. Then repeat on a flat floor. Keep support available.",
                  wraplength=925).pack(anchor="w", pady=5)
        self.refresh_controls()

    def trial_queue(self, command, params=None):
        self.queue(command, params, module="support_step")

    def record(self, direction, message):
        super().record(direction, copy.deepcopy(message))

    def load_trims(self):
        if self.accepted_settings:
            index = LEGS.index(self.leg.get())
            for key in ("trim_forward_m", "trim_left_m"):
                self.fields[key].set(f"{self.accepted_settings[key][index] * 1000:.10g}")

    def load_settings(self, settings):
        self.accepted_settings = copy.deepcopy(settings)
        for key, _, scale in FIELDS:
            if not isinstance(settings[key], list):
                self.fields[key].set(f"{settings[key] * scale:.10g}")
        self.load_trims()
        self.settings_text.set("Accepted RAM tuning is shared with Walking in this session. Foot-up hold and single-foot travel are trial-only. Reboot restores C++ defaults.")

    def params(self):
        if not self.info or not self.accepted_settings:
            raise ValueError("Wait for firmware settings.")
        return tuning_params({k: v.get() for k, v in self.fields.items()}, self.leg.get(), self.info["support_tuning_bounds"])

    def apply_tuning(self):
        try:
            self.trial_queue("apply_settings", self.params())
        except (ValueError, KeyError) as exc:
            self.error.set(str(exc))

    def attempt(self, execute):
        try:
            params = self.params()
            index = LEGS.index(self.leg.get())
            for key, _, _ in FIELDS:
                saved = self.accepted_settings[key]
                if isinstance(saved, list):
                    saved = saved[index]
                if abs(params[key] - saved) > 1e-9:
                    raise ValueError("Apply the edited tuning and wait for its reply before starting the attempt.")
            self.trial_queue("run" if execute else "preview", dict(leg=self.leg.get(), mode=MODES[self.mode.get()]))
        except (ValueError, KeyError) as exc:
            self.error.set(str(exc))

    def receive(self, message):
        super().receive(message)
        if message.get("type") == "reply" and message.get("accepted"):
            if message.get("request_command") == "get_info":
                self.load_settings(self.info["settings"])
            elif message.get("module") == "support_step" and "settings" in message:
                self.load_settings(message["settings"])
                self.info["settings"] = copy.deepcopy(message["settings"])
                # Refresh exported walking settings from their firmware owner.
                if message.get("request_command") == "apply_settings":
                    self.queue("get_info", {}, module="system")
        s = (self.status or {}).get("support_step", {})
        if not s:
            return
        self.trial_text.set(f"{s['leg']} | {s['mode']} | {s['phase']} | {s['result']} | "
                            f"check {s['checked_samples']}/{s['total_samples']} | {s['code']}")
        b, target = s["body_origin_W_m"], s["target_body_xy_W_m"]
        headroom = f"{math.degrees(s['headroom_rad']):.1f}°" if s["checked_samples"] else "--"
        self.shift_text.set(f"Held body x/y: {b[0]*1000:+.1f} / {b[1]*1000:+.1f} mm | target: "
                            f"{target[0]*1000:+.1f} / {target[1]*1000:+.1f} mm | height {b[2]*1000:.1f} mm\n"
                            f"Predicted current margin: {s['predicted_margin_m']*1000:.1f} mm | sampled joint headroom: "
                            f"{headroom} | planned motion {s['duration_s']:.1f} s (can slow for joint cap)")
        if s["paused"]:
            self.progress_text.set("Trial PAUSED: all targets held. Restore IMU/link health, then Recover / land / hold. "
                                   "No automatic resume. Support → Disable PWM remains available if recovery cannot pass.")
        elif s["busy"]:
            self.progress_text.set("Support trial active. Height/reference attitude are locked; live IMU correction continues.")
        elif s["result"] == "COMPLETED":
            self.progress_text.set("Check completed; no trial motion was sent." if s["preview_only"] else
                                   "Trial completed: hold the reached shift/feet with IMU correction. Choose another attempt or adjust posture.")
        identity = (self.boot_id, s["request_id"], s["result"], s["code"])
        if s["result"] == "FAILED" and identity != self.trial_identity:
            self.trial_identity = identity
            detail = dict(leg=s["failed_leg"], joint=s["failed_joint"], has_angle_details=s.get("has_angle_details", False),
                          angle_rad=s["angle_rad"], minimum_rad=s["minimum_rad"], maximum_rad=s["maximum_rad"])
            self.error.set(describe_result(dict(code=s["code"], details=detail)) + " — " +
                           EXPLANATIONS.get(s["code"], "See the state and explicit recovery instruction.") +
                           (" Restore health, then Recover / land / hold." if s["paused"] else " Change tuning and check again."))
            fault = self.status.get("last_fault", {})
            if s["paused"] and fault.get("code") == s["code"] and fault.get("imu"):
                self.error.set(fault_message(fault, "Recover / land / hold explicitly"))
        self.draw_support()

    def refresh_controls(self):
        super().refresh_controls()
        if not hasattr(self, "run_button"):
            return
        s = (self.status or {}).get("support_step", {})
        available = self.link.connected and self.info and self.status and self.heartbeat_confirmed and self.queued_action is None
        busy, paused = s.get("busy"), s.get("paused")
        idle = available and not busy and not paused
        op = (self.status or {}).get("command", {}).get("set_posture", {}).get("latest", {})
        ready = idle and self.status.get("state") == "STATE_STANDING" and op.get("result") != "OP_IN_PROGRESS"
        for button, allowed in ((self.run_button, ready), (self.preview_button, ready),
                                (self.apply_tuning_button, idle and not self.status.get("start_active")
                                 and self.status.get("state") in ("STATE_DISABLED", "STATE_WAITING_FOR_FLOOR", "STATE_STANDING")
                                 and op.get("result") != "OP_IN_PROGRESS"), (self.read_settings_button, available),
                                (self.stop_trial_button, available and busy and not paused),
                                (self.recover_button, available and paused and not busy)):
            button["state"] = "normal" if allowed else "disabled"
        self.leg_choice["state"] = self.mode_choice["state"] = "readonly" if not busy and not paused else "disabled"
        if busy or paused:
            self.apply_button["state"] = "disabled"

    def draw_support(self):
        if not hasattr(self, "support_canvas"):
            return
        c = self.support_canvas
        c.delete("all")
        s = (self.status or {}).get("support_step", {})
        if not s:
            return
        if not self.status.get("floor_confirmed") or not self.status.get("planned_posture_valid"):
            c.create_text(max(150, c.winfo_width()/2), 80, text="Planned support appears after On the floor.")
            return
        feet, com, body = s["feet_W_m"], s["estimated_com_W_m"], s["body_origin_W_m"]
        points = list(feet.values()) + [com, body]
        span = max(.30, max(abs(p[k]) for p in points for k in (0, 1)) * 2.4)
        w, h = max(300, c.winfo_width()), max(250, c.winfo_height())
        scale = min(w, h) / span
        def xy(p):
            return w/2 - p[1]*scale, h/2 - p[0]*scale
        support = [leg for leg in ("FL", "FR", "RR", "RL") if s["all_feet_down"] or leg != s["leg"]]
        c.create_polygon(*[v for leg in support for v in xy(feet[leg])], fill="#d5e7f8", outline="#3278ab", width=2)
        for leg in LEGS:
            x, y = xy(feet[leg])
            c.create_oval(x-5, y-5, x+5, y+5, fill="#3278ab" if leg in support else "#de8b22", outline="")
            c.create_text(x, y-13, text=leg)
        x, y = xy(com)
        c.create_oval(x-5, y-5, x+5, y+5, fill="#b03038", outline="")
        x, y = xy(body)
        c.create_line(x-5, y, x+5, y, fill="#263547")
        c.create_line(x, y-5, x, y+5, fill="#263547")


if __name__ == "__main__":
    root = tk.Tk()
    SupportStepApp(root)
    root.mainloop()
