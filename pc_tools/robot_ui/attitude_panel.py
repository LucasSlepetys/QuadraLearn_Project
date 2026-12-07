"""Read-only attitude diagnostics for the normal robot UI; no control or serial code."""
import math
from collections import deque
import tkinter as tk
from tkinter import ttk


def fault_message(fault, recovery_action="Apply posture explicitly"):
    code = fault.get("code", "Unknown fault")
    detail = fault.get("imu", {})
    if not detail:
        return f"{code} — see the current state and recovery instruction."
    cause, stream = detail.get("cause", "UNKNOWN"), detail.get("stream", "unknown")
    text = f"{code}: IMU {stream} / {cause}"
    if cause == "STALE":
        age = (fault.get("occurred_at_us", 0)-detail.get("sampled_at_us", 0))/1000
        text += f" — age {age:g} ms, maximum {detail.get('maximum_age_us', 0)/1000:g} ms"
    elif cause == "REFERENCE_CHANGED":
        text += f" — epoch {detail.get('expected_epoch')} → {detail.get('reference_epoch')}"
    elif cause == "FUTURE_TIME":
        text += " — sample timestamp is ahead of the control clock"
    text += f". Complete adjustment PAUSED; PWM holds. Restore valid IMU data, then {recovery_action}."
    return text


def measurement_text(measurement, now_us, max_age):
    value, quality = measurement.get("value_rad"), measurement.get("quality", "UNAVAILABLE")
    stamp = measurement.get("sampled_at_us", 0)
    age = (now_us-stamp)/1000
    good = (quality == "VALID" and isinstance(value, (int, float)) and math.isfinite(value)
            and 0 <= now_us-stamp <= max_age)
    display = f"{math.degrees(value):+.2f}" if isinstance(value, (int, float)) and math.isfinite(value) else "—"
    return display, f"{quality} / {age:.0f} ms", good


class AttitudePanel(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent, padding=8)
        viewport = tk.Canvas(self, highlightthickness=0)
        scrollbar = ttk.Scrollbar(self, orient="vertical", command=viewport.yview)
        scrollbar.pack(side="right", fill="y")
        viewport.pack(side="left", fill="both", expand=True)
        viewport.configure(yscrollcommand=scrollbar.set)
        body = ttk.Frame(viewport)
        slot = viewport.create_window(0, 0, anchor="nw", window=body)
        body.bind("<Configure>", lambda event: viewport.configure(scrollregion=viewport.bbox("all")))
        viewport.bind("<Configure>", lambda event: viewport.itemconfigure(slot, width=event.width))
        self.samples = deque(maxlen=150)
        self.identity = None
        self.mode = tk.StringVar(value="Correction information arrives with robot status.")
        self.settings = tk.StringVar()
        self.freshness = tk.StringVar()
        ttk.Label(body, textvariable=self.mode, font=("Segoe UI", 11, "bold")).pack(anchor="w")
        ttk.Label(body, text="Angles in degrees. Reference = current planned target; Extra = acknowledged correction. "
                  "P + D + I may differ from Extra because limits apply.", wraplength=930).pack(anchor="w", pady=5)
        self.rows = ttk.Treeview(body, columns=("axis", "target", "reference", "measured", "extra", "p", "d", "i", "limit"), show="headings", height=2)
        for key, title, width in (("axis", "Axis", 55), ("target", "Requested", 85), ("reference", "Reference", 85),
                                  ("measured", "Measured", 85), ("extra", "Extra", 75), ("p", "P", 65),
                                  ("d", "D", 65), ("i", "I", 65), ("limit", "Limited by", 180)):
            self.rows.heading(key, text=title)
            self.rows.column(key, width=width, anchor="w")
        for axis in ("roll", "pitch"):
            self.rows.insert("", "end", iid=axis)
        self.rows.pack(fill="x", pady=5)
        ttk.Label(body, textvariable=self.freshness, wraplength=930).pack(anchor="w")
        self.canvas = tk.Canvas(body, height=150, background="white", highlightthickness=0)
        self.canvas.pack(fill="x", expand=True, pady=5)
        self.canvas.bind("<Configure>", lambda event: self.draw())
        ttk.Label(body, text="Blue: current reference   Orange: measured   |   Last 20 seconds; gaps mean unusable measurements.").pack(anchor="w")
        ttk.Label(body, textvariable=self.settings, wraplength=930).pack(anchor="w", pady=5)
        ttk.Label(body, text="Gains are edited in locomotion_settings.cpp for now. Export observation includes these active settings.",
                  wraplength=930).pack(anchor="w")

    def update_status(self, status, info):
        a = status.get("attitude")
        if not a:
            self.mode.set("Firmware does not provide attitude diagnostics.")
            return
        cfg = (info or {}).get("attitude_settings", {})
        mode = ("PAUSED — explicit recovery required" if a.get("recovery_required") else
                "LIMITED — correction bound active" if a.get("active") and a.get("limited") else
                "ACTIVE" if a.get("active") else "OFF — awaiting floor confirmation" if a.get("enabled") else "OFF in C++ settings")
        self.mode.set(mode)
        now = status.get("timestamp_us", 0)
        age_limit = cfg.get("max_imu_age_us", 0)
        samples, freshness = [], []
        for k, axis in enumerate(("roll", "pitch")):
            m = a.get("measured_"+axis, {})
            measured, fresh, good = measurement_text(m, now, age_limit)
            ref = a.get("reference_posture", {}).get(axis+"_rad", 0)
            target = status.get("requested_posture", {}).get(axis+"_rad", 0)
            parts = [a.get(key, [0, 0])[k] for key in ("correction_rad", "p_rad", "d_rad", "i_rad")]
            flags = a.get("limit_flags", [0, 0])[k]
            limits = ", ".join(name for bit, name in ((1, "angle"), (2, "slew"), (4, "I"), (8, "joint rate")) if flags & bit) or "—"
            def degrees(value):
                return f"{math.degrees(value):+.2f}" if isinstance(value, (int, float)) and math.isfinite(value) else "—"
            self.rows.item(axis, values=(axis.title(), degrees(target), degrees(ref), measured,
                                        *(degrees(v) for v in parts), limits))
            freshness.append(f"{axis}: {fresh}")
            samples.append((math.degrees(ref), math.degrees(m["value_rad"]) if good else None))
        gyro_age = (now-a.get("gyro_sampled_at_us", 0))/1000
        self.freshness.set(" | ".join(freshness)+f" | gyro: {a.get('gyro_quality')} / {gyro_age:.0f} ms | max {age_limit/1000:g} ms")
        identity = (status.get("boot_id"), status.get("update_seq"))
        if identity != self.identity:
            if self.identity and identity[0] != self.identity[0]:
                self.samples.clear()
            self.samples.append((now/1e6, samples))
            self.identity = identity
        if cfg:
            self.settings.set(f"Roll / pitch gains: P={cfg.get('kp')}, D [s]={cfg.get('kd_s')}, I [1/s]={cfg.get('ki_per_s')}. "
                              f"Correction bounds [°]: {[round(math.degrees(x), 2) for x in cfg.get('max_correction_rad', [])]}; "
                              f"slew [°/s]: {[round(math.degrees(x), 2) for x in cfg.get('max_rate_rad_s', [])]}.")
        self.draw()

    def draw(self):
        c = self.canvas
        c.delete("all")
        width, height = max(c.winfo_width(), 200), max(c.winfo_height(), 100)
        end = self.samples[-1][0] if self.samples else 0
        points = [(t, values) for t, values in self.samples if end-20 <= t <= end]
        for axis in range(2):
            left, right = axis*width/2+40, (axis+1)*width/2-18
            top, bottom = 25, height-22
            vals = [v for _, values in points for v in values[axis] if v is not None]
            span = max(5, max((abs(v) for v in vals), default=0)*1.15)
            c.create_text((left+right)/2, 10, text=("Roll" if axis == 0 else "Pitch")+f"   ±{span:.1f}°")
            c.create_rectangle(left, top, right, bottom, outline="#ccd3db")
            middle = (top+bottom)/2
            c.create_line(left, middle, right, middle, fill="#dde2e8")
            c.create_text(left-16, middle, text="0°")
            c.create_text(left+18, bottom+10, text="−20 s")
            c.create_text(right-15, bottom+10, text="now")
            for series, color in ((0, "#2867b2"), (1, "#d66b19")):
                segment = []
                for t, values in points+[(end, [(None, None), (None, None)])]:
                    v = values[axis][series]
                    if v is None:
                        if len(segment) >= 4:
                            c.create_line(*segment, fill=color, width=2)
                        segment = []
                    else:
                        segment.extend((left+(t-end+20)/20*(right-left), middle-v/span*(bottom-top)/2))
