"""Finite repeating-crawl experiment. Movement always uses production locomotion."""
from pathlib import Path
import math
import sys
import tkinter as tk
from tkinter import ttk

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ui"))
from robot_ui import RobotApp
from walking_panel import motion_params


class CrawlTestApp(RobotApp):
    application_id = "crawl_test"
    environment = "crawl_test"
    window_title = "QuadraLearn - repeating crawl test"
    heading = "Repeating crawl — finite test"
    export_name = "crawl_observation.json"
    history_limit = 20000

    def __init__(self, root):
        super().__init__(root)
        self.cycles, self.seconds = tk.StringVar(), tk.StringVar(value="0")
        self.test_text = tk.StringVar(value="One cycle = four walking steps, then zero motion and hold. Only Stop returns to nominal.")
        self.test_loaded = False
        frame = ttk.LabelFrame(self.walking_panel.content, text="Test-only limiter — runs on the ESP32", padding=7)
        frame.pack(fill="x", before=self.walking_panel.canvas, pady=5)
        for label, var in (("Cycles (0 = timer only)", self.cycles), ("Seconds (0 = cycles only)", self.seconds)):
            ttk.Label(frame, text=label).pack(side="left", padx=(0, 5))
            ttk.Entry(frame, textvariable=var, width=7).pack(side="left", padx=(0, 10))
        self.run_button = ttk.Button(frame, text="Run limited attempt", command=self.run)
        self.run_button.pack(side="left")
        ttk.Label(self.walking_panel.content, textvariable=self.test_text, wraplength=925,
                  font=("Segoe UI", 11, "bold")).pack(anchor="w", before=self.walking_panel.canvas, pady=5)
        ttk.Label(self.walking_panel.content, text="Edit motion and press Run; no separate Apply is needed. "
                  "Update running motion is available during an attempt.", wraplength=925).pack(
                      anchor="w", before=self.walking_panel.canvas)
        self.walking_panel.start_button.pack_forget()
        self.walking_panel.apply_button.configure(text="Update running motion")
        self.tabs.select(self.walking_panel)
        self.refresh_controls()

    def run(self):
        try:
            limits = self.info["crawl_test_settings"]
            if limits.get("finish_action") != "ZERO_AND_HOLD":
                raise ValueError("Upload the updated crawl_test firmware: this UI requires zero-and-hold at the limit.")
            motion = motion_params(self.walking_panel.forward.get(), self.walking_panel.yaw.get(), self.info["crawl_settings"])
            if motion["forward_m_s"] == 0 and motion["yaw_rate_rad_s"] == 0:
                raise ValueError("Enter nonzero forward speed or yaw rate before Run.")
            n, t = int(self.cycles.get()), float(self.seconds.get())
            if not math.isfinite(t) or not 0 <= n <= limits["max_cycles"] or not 0 <= t <= limits["max_duration_s"] or (n == 0 and t == 0):
                raise ValueError("Use a permitted cycle/time limit; at least one must be nonzero.")
            self.queue("run", dict(cycles=n, duration_s=t, **motion), module="crawl_test")
        except (ValueError, KeyError, TypeError) as exc:
            self.error.set(str(exc))

    def refresh_controls(self):
        super().refresh_controls()
        if not hasattr(self, "run_button"):
            return
        s, info = self.status or {}, self.info or {}
        limits = info.get("crawl_test_settings")
        if limits and not self.test_loaded:
            self.cycles.set(str(limits["default_cycles"]))
            self.test_loaded = True
        test = s.get("crawl_test", {})
        available = self.link.connected and self.heartbeat_confirmed and self.queued_action is None
        motion = s.get("requested_motion", {})
        idle = not s.get("start_active") or (motion.get("forward_m_s") == 0 and motion.get("yaw_rate_rad_s") == 0)
        compatible = limits and limits.get("finish_action") == "ZERO_AND_HOLD"
        self.run_button["state"] = "normal" if (available and compatible and s.get("ready_for_start")
            and s.get("state") == "STATE_STANDING" and s.get("crawl", {}).get("all_feet_down") and idle
            and not any(test.get(key) for key in ("armed", "returning", "landing"))) else "disabled"
        self.walking_panel.apply_button["state"] = "normal" if available and test.get("armed") else "disabled"
        if test:
            steps, cycles = test.get("completed_steps", 0), test.get("cycles", 0)
            progress = f"{steps} / {4*cycles} walking steps" if cycles else f"{steps} walking steps (timer)"
            self.test_text.set(f"This attempt: {test['result']} | {progress} | {test['elapsed_s']:.1f} s. "
                               "COMPLETED_HOLD means finished, with no nominal-return steps.")
        if limits and not compatible:
            self.test_text.set("Upload the updated crawl_test firmware before running: the old version automatically returns to nominal.")


if __name__ == "__main__":
    root = tk.Tk()
    CrawlTestApp(root)
    root.mainloop()
