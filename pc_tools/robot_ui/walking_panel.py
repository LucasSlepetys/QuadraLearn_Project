"""Production crawl controls and planned support display; no gait calculations."""
import math
import tkinter as tk
from tkinter import ttk

LEGS = ("FL", "FR", "RL", "RR")


def motion_params(forward_mm_s, yaw_deg_s, settings):
    v, w = float(forward_mm_s) / 1000, math.radians(float(yaw_deg_s))
    if not math.isfinite(v) or not math.isfinite(w):
        raise ValueError("Enter finite forward speed and yaw rate.")
    period = settings["cycle_s"]
    if abs(v) * period > settings["max_stride_m"] + 1e-12:
        raise ValueError(f"Forward speed: firmware allows ±{settings['max_stride_m']/period*1000:g} mm/s at this cycle time.")
    if abs(w) * period > settings["max_cycle_yaw_rad"] + 1e-12:
        raise ValueError(f"Yaw rate: firmware allows ±{math.degrees(settings['max_cycle_yaw_rad']/period):g} °/s at this cycle time.")
    return dict(forward_m_s=v, yaw_rate_rad_s=w)


class WalkingPanel(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, padding=8)
        view = tk.Canvas(self, highlightthickness=0)
        scroll = ttk.Scrollbar(self, orient="vertical", command=view.yview)
        scroll.pack(side="right", fill="y")
        view.pack(side="left", fill="both", expand=True)
        view.configure(yscrollcommand=scroll.set)
        self.content = ttk.Frame(view)
        slot = view.create_window(0, 0, anchor="nw", window=self.content)
        self.content.bind("<Configure>", lambda event: view.configure(scrollregion=view.bbox("all")))
        view.bind("<Configure>", lambda event: view.itemconfigure(slot, width=event.width))
        self.app, self.loaded = app, False
        self.forward, self.yaw = tk.StringVar(), tk.StringVar()
        self.text = tk.StringVar(value="Connect to read the walking settings.")
        self.action_text = tk.StringVar()
        self.settings_text = tk.StringVar()
        controls = ttk.Frame(self.content)
        controls.pack(fill="x")
        for label, variable in (("Forward [mm/s]", self.forward), ("Yaw rate [°/s]", self.yaw)):
            ttk.Label(controls, text=label).pack(side="left", padx=(0, 5))
            ttk.Entry(controls, textvariable=variable, width=9).pack(side="left", padx=(0, 12))
        self.apply_button = ttk.Button(controls, text="Apply motion", command=self.apply)
        self.apply_button.pack(side="left")
        actions = ttk.Frame(self.content)
        actions.pack(fill="x", pady=7)
        self.start_button = ttk.Button(actions, text="Start continuous crawl", command=self.start)
        self.zero_button = ttk.Button(actions, text="Zero speed / land / hold", command=self.zero)
        self.stop_button = ttk.Button(actions, text="Stop / return to nominal", command=lambda: app.queue("stop"))
        for button in (self.start_button, self.zero_button, self.stop_button):
            button.pack(side="left", padx=(0, 8))
        ttk.Label(self.content, textvariable=self.action_text, font=("Segoe UI", 11, "bold"),
                  wraplength=925).pack(anchor="w", pady=5)
        ttk.Label(self.content, textvariable=self.text, wraplength=925).pack(anchor="w")
        ttk.Label(self.content, textvariable=self.settings_text, wraplength=925).pack(anchor="w", pady=3)
        ttk.Label(self.content, text="Zero speed keeps Start on; a new nonzero motion resumes. Stop requires a fresh Start. "
                  "After a crawl fault: restore health, then explicitly Stop / return to nominal.", wraplength=925).pack(anchor="w")
        self.canvas = tk.Canvas(self.content, height=235, background="#f4f7fb", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, pady=5)
        self.canvas.bind("<Configure>", lambda event: self.draw())
        ttk.Label(self.content, text="Planned only: blue supports, orange raised foot; red CoM, black body, green travel reference. "
                  "No foot-contact sensing or measured odometry.", wraplength=925).pack(anchor="w")

    def apply(self):
        try:
            params = motion_params(self.forward.get(), self.yaw.get(), self.app.info["crawl_settings"])
            self.app.queue("set_motion", params)
        except (ValueError, KeyError, TypeError) as exc:
            self.app.error.set(str(exc))

    def motion_matches(self):
        params = motion_params(self.forward.get(), self.yaw.get(), self.app.info["crawl_settings"])
        stored = self.app.status["requested_motion"]
        if any(abs(params[k] - stored[k]) > 1e-10 for k in params):
            raise ValueError("Apply motion and wait for its accepted status before Start / Run.")

    def start(self):
        try:
            self.motion_matches()
            self.app.queue("start")
        except (ValueError, TypeError, KeyError) as exc:
            self.app.error.set(str(exc))

    def zero(self):
        self.app.queue("set_motion", dict(forward_m_s=0.0, yaw_rate_rad_s=0.0))
        self.forward.set("0")
        self.yaw.set("0")

    def update_status(self, available=False):
        s, info = self.app.status or {}, self.app.info or {}
        settings = info.get("crawl_settings")
        if settings:
            if not self.loaded:
                self.forward.set(f"{settings['default_forward_m_s']*1000:g}")
                self.yaw.set(f"{math.degrees(settings['default_yaw_rate_rad_s']):g}")
                self.loaded = True
            summary = (f"Active firmware settings: nominal cycle {settings['cycle_s']:g} s (can slow), "
                       f"lift {settings['swing_lift_m']*1000:g} mm, support margin "
                       f"{settings['support_margin_m']*1000:g} mm + model allowance "
                       f"{settings['com_allowance_m']*1000:g} mm. "
                       f"Default travel {settings['default_forward_m_s']*settings['cycle_s']*1000:g} mm/cycle. "
                       + (f"Shared joint command cap {math.degrees(settings['max_joint_speed_rad_s']):g} °/s. "
                          if 'max_joint_speed_rad_s' in settings else '')
                       + "Speed entries change travel; cycle timing is set in locomotion_settings.cpp.")
            if self.settings_text.get() != summary:
                self.settings_text.set(summary)
        enabled = available and bool(info.get("walking_available"))
        trial = s.get("support_step", {})
        unlocked = not trial.get("busy") and not trial.get("paused")
        for button, allowed in ((self.apply_button, enabled),
                                (self.start_button, enabled and unlocked and s.get("ready_for_start") and not s.get("start_active")),
                                (self.zero_button, enabled and s.get("start_active")),
                                (self.stop_button, enabled and unlocked and s.get("floor_confirmed"))):
            button["state"] = "normal" if allowed else "disabled"
        c = s.get("crawl", {})
        state = s.get("state", "")
        if state in ("STATE_STOPPING", "STATE_FAULT_STOPPING") or c.get("returning_nominal"):
            action = "RETURNING TO NOMINAL — walking has stopped; feet are being repositioned one at a time."
        elif state == "STATE_PAUSING":
            action = "LANDING TO HOLD — finishing the current movement; no new walking step or nominal return."
        elif state == "STATE_FAULT_HOLD":
            action = "FAULT HOLD — movement is paused. See the retained error; no automatic restart."
        elif state == "STATE_STANDING" and s.get("start_active"):
            action = "HOLDING REACHED STANCE — zero motion. Only Stop returns the feet to nominal."
        elif state == "STATE_WALKING":
            action = "WALKING — one leg steps at a time. Zero lands and holds; Stop also restores nominal."
        elif state == "STATE_STANDING":
            action = "STANDING — Start is off."
        else:
            action = ""
        self.action_text.set(action)
        if c.get("valid"):
            swing = c.get("swing_leg", -1)
            leg = LEGS[swing] if isinstance(swing, int) and 0 <= swing < 4 else "none"
            requested, applied = s.get("requested_motion", {}), s.get("applied_motion", {})
            margin, headroom = c.get("predicted_margin_m"), c.get("joint_headroom_rad")
            margin_text = "--" if margin is None else f"{margin*1000:.1f} mm"
            headroom_text = "--" if headroom is None else f"{math.degrees(headroom):.1f}°"
            self.text.set(f"{c['phase']} | session totals: {c['cycle_count']} cycles, {c['step_count']} walking steps | swing {leg} | "
                          f"Start {'ON' if s.get('start_active') else 'off'} | margin {margin_text}, joint headroom {headroom_text}\n"
                          f"Requested {requested.get('forward_m_s', 0)*1000:+.2f} mm/s, "
                          f"{math.degrees(requested.get('yaw_rate_rad_s', 0)):+.2f} °/s | "
                          f"Current planned travel {applied.get('forward_m_s', 0)*1000:+.2f} mm/s "
                          "(zero during swing; excludes support sway).")
        self.draw()

    def draw(self):
        self.canvas.delete("all")
        c = (self.app.status or {}).get("crawl", {})
        feet = c.get("feet_W_m", {})
        if not c.get("valid") or len(feet) != 4:
            self.canvas.create_text(15, 15, anchor="nw", text="Planned contacts appear after On the floor.")
            return
        points = list(feet.values()) + [c["body_origin_W_m"], c["estimated_com_W_m"], c["reference_xy_W_m"]]
        x0, x1 = min(p[0] for p in points), max(p[0] for p in points)
        y0, y1 = min(p[1] for p in points), max(p[1] for p in points)
        width, height = max(100, self.canvas.winfo_width()), max(100, self.canvas.winfo_height())
        scale = min((width-90)/max(.1, y1-y0), (height-60)/max(.1, x1-x0))
        def xy(p):
            return width/2-(p[1]-(y0+y1)/2)*scale, height/2-(p[0]-(x0+x1)/2)*scale
        swing = c.get("swing_leg", -1)
        supports = [feet[name] for i, name in enumerate(LEGS) if i != swing]
        cx, cy = sum(p[0] for p in supports)/len(supports), sum(p[1] for p in supports)/len(supports)
        supports.sort(key=lambda p: math.atan2(p[1]-cy, p[0]-cx))
        self.canvas.create_polygon(*[v for p in supports for v in xy(p)], fill="#d5e8fb", outline="#3279b5", width=2)
        for i, name in enumerate(LEGS):
            x, y = xy(feet[name]); color = "#e98c18" if i == swing else "#3279b5"
            self.canvas.create_oval(x-4, y-4, x+4, y+4, fill=color, outline=color)
            self.canvas.create_text(x, y-13, text=name)
        for key, color, label in (("estimated_com_W_m", "#c32232", "CoM"),
                                  ("reference_xy_W_m", "#208450", "travel"),
                                  ("body_origin_W_m", "#111111", "body")):
            x, y = xy(c[key]); self.canvas.create_oval(x-3, y-3, x+3, y+3, fill=color, outline=color)
            self.canvas.create_text(x+7, y+8, text=label, anchor="w", fill=color)
        b, psi = c["body_origin_W_m"], c["heading_rad"]
        self.canvas.create_line(*xy(b), *xy((b[0]+.035*math.cos(psi), b[1]+.035*math.sin(psi))), arrow="last", width=2)
