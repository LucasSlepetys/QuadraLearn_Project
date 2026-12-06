"""Temporary S14 controls shared by the two benches; firmware owns the corrections.
No local angle correction, serial connection, calibration file edit or PWM enable.
"""

import math
import tkinter as tk
from tkinter import ttk


def offset_error(code):
    return {
        "DISABLE_S14_AND_WAIT_BEFORE_OFFSET_CHANGE": "Disable S14 PWM and wait for the output transition to finish before applying offsets.",
        "OFFSET_MAKES_TABLE_VOLTAGE_NEGATIVE": "Feedback offset rejected: it would make a table voltage negative. Previous offsets remain active.",
        "OFFSET_INVALIDATES_HOME_OTHER_OR_LIMITS": "Feedback offset rejected: HOME/OTHER cannot be converted into a valid cleared range. Previous offsets remain active.",
        "OFFSET_EXCEEDS_CALIBRATED_PWM_RANGE": "PWM offset rejected: part of the cleared joint range would exceed the original measured pulse range. Previous offsets remain active.",
        "OFFSETS_MUST_BE_FINITE": "Enter finite numbers for both offsets.",
    }.get(code, code)


class S14OffsetsPanel(ttk.LabelFrame):
    def __init__(self, parent, apply, report_error, allow_pwm=True):
        super().__init__(parent, text="Temporary S14 offsets - FL hip pitch only", padding=7)
        self.apply = apply
        self.report_error = report_error
        self.allow_pwm = allow_pwm
        self.active = None
        self.session = None
        self.feedback = tk.StringVar()
        self.pwm = tk.StringVar()
        self.applied = tk.StringVar(value="Read the active offsets from the ESP32 first.")
        row = ttk.Frame(self)
        row.pack(fill="x")
        ttk.Label(row, text="Feedback offset [V]:").pack(side="left")
        ttk.Entry(row, textvariable=self.feedback, width=10).pack(side="left", padx=(5, 15))
        ttk.Label(row, text="PWM offset [us]:").pack(side="left")
        self.pwm_entry = ttk.Entry(row, textvariable=self.pwm, width=10,
                                   state="normal" if allow_pwm else "readonly")
        self.pwm_entry.pack(side="left", padx=(5, 15))
        self.apply_button = ttk.Button(row, text="Apply to ESP32", command=self.submit)
        self.apply_button.pack(side="left")
        self.reset_button = ttk.Button(row, text="Reset both to zero" if allow_pwm else "Reset feedback to zero",
                                       command=self.reset)
        self.reset_button.pack(side="left", padx=5)
        ttk.Label(self, textvariable=self.applied, wraplength=1040).pack(anchor="w", pady=(4, 0))
        ttk.Label(self, text="+V subtracts from table voltages; +us lengthens pulses. RAM only: restart restores C++ defaults.").pack(anchor="w")
        self.set_enabled(False)

    def update_status(self, values, session):
        if not isinstance(values, dict):
            self.active = None
            self.applied.set("Offsets unavailable: upload the matching updated bench firmware.")
            return
        pair = (values["feedback_V"], values["pwm_us"])
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in pair):
            raise ValueError("Invalid S14 offsets reported by firmware.")
        if self.session != session or self.active is None or pair != self.active:
            self.feedback.set(f"{pair[0]:g}")
            self.pwm.set(f"{pair[1]:g}")
        self.session, self.active = session, pair
        text = f"Applied: feedback {pair[0]:+g} V | PWM {pair[1]:+g} us"
        voltage = values.get("raw_voltage_V")
        if isinstance(voltage, (int, float)) and math.isfinite(voltage):
            text += f" | S14 measured voltage: {voltage:.4f} V (unchanged)"
        if not values.get("editable", False):
            text += " | Disable S14 PWM and wait before changing offsets."
        if not self.allow_pwm:
            text += " | PWM is adjustable in the PWM bench."
        self.applied.set(text)

    def set_enabled(self, allowed):
        for button in (self.apply_button, self.reset_button):
            button.state(["!disabled"] if allowed and self.active is not None else ["disabled"])

    def submit(self):
        try:
            feedback = float(self.feedback.get())
            pwm = float(self.pwm.get()) if self.allow_pwm else self.active[1]
            if not math.isfinite(feedback) or not math.isfinite(pwm):
                raise ValueError("Offsets must be finite numbers.")
            self.apply(feedback, pwm)
        except (ValueError, TypeError) as exc:
            self.report_error(str(exc))

    def reset(self):
        self.feedback.set("0")
        if self.allow_pwm:
            self.pwm.set("0")
        self.submit()

    def disconnected(self):
        self.active = self.session = None
        self.applied.set("Read the active offsets from the ESP32 first.")
        self.set_enabled(False)
