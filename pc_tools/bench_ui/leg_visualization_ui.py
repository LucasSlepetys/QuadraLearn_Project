"""Display one measured leg from ESP32 FK points; no FK equations or PWM commands.
Run with the leg_visualization firmware environment. Capture has its own window.
The ESP32 supplies geometry, display timing, quality and mathematical angles.
"""
# $env:PATH = "C:\Users\lucas\miniconda3\envs\quadruped\Library\bin;" + $env:PATH
# & "C:\Users\lucas\miniconda3\envs\quadruped\python.exe" "C:\Users\lucas\Desktop\QuadraLearn Project\pc_tools\bench_ui\leg_visualization_ui.py" 

import math
import time
import tkinter as tk
from tkinter import ttk

import numpy as np
from matplotlib.figure import Figure
from matplotlib.ticker import NullLocator
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from serial_link import SerialLink, list_ports
from s14_offsets_panel import S14OffsetsPanel, offset_error

LEGS = ("FL", "FR", "RL", "RR")
JOINTS = ("Hip roll (alpha)", "Hip pitch (theta_1)", "Knee pitch (theta_2)")
POLL_MS = 25  # Window polling only; ADC and display settings come from firmware.


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def vector(value):
    if not isinstance(value, list) or len(value) != 3 or not all(finite_number(v) for v in value):
        raise ValueError("The ESP32 sent an invalid point or drawing range.")
    return np.array(value, dtype=float)


class LegPlot:
    def __init__(self, parent):
        self.figure = Figure(figsize=(8, 6), dpi=100)
        self.axes = self.figure.add_subplot(111, projection="3d")
        self.axes.set(xlabel="x_B [mm] - forward", ylabel="y_B [mm] - left", zlabel="z_B [mm] - up")
        self.axes.set_box_aspect((1, 1, 1))
        self.axes.view_init(elev=20, azim=-55)
        self.y_ticks = self.axes.yaxis.get_major_locator()
        self.forward_label = self.axes.text2D(0.67, 0.96, "Forward (+x) →", transform=self.axes.transAxes, visible=False)
        self.bone, = self.axes.plot([], [], [], "o-", linewidth=3, markersize=6)
        self.ball = [self.axes.plot([], [], [], linewidth=1.3)[0] for _ in range(3)]
        self.labels = []
        self.has_pose = False
        self.live = False
        self.radius_mm = None
        self.canvas = FigureCanvasTkAgg(self.figure, master=parent)
        NavigationToolbar2Tk(self.canvas, parent)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.clear("FL")

    def set_view(self, side):
        self.axes.set_proj_type("ortho" if side else "persp")
        self.axes.view_init(elev=0 if side else 20, azim=-90 if side else -55)
        self.axes.yaxis.set_major_locator(NullLocator() if side else self.y_ticks)
        self.axes.set_ylabel("" if side else "y_B [mm] - left")
        self.axes.yaxis.line.set_visible(not side)
        self.forward_label.set_visible(side)
        self.canvas.draw_idle()

    def clear(self, leg):
        self.leg = leg
        self.bone.set_data_3d([], [], [])
        for line in self.ball:
            line.set_data_3d([], [], [])
        for label in self.labels:
            label.remove()
        self.labels = []
        self.has_pose = self.live = False
        self.radius_mm = None
        self.axes.set_title(f"{leg}: waiting for a measured pose (body frame B)")
        self.canvas.draw_idle()

    def configure(self, geometry):
        low = vector(geometry.get("plot_min_B_m")) * 1000
        high = vector(geometry.get("plot_max_B_m")) * 1000
        radius = geometry.get("ball_radius_m")
        if not finite_number(radius) or radius <= 0 or np.any(low >= high):
            raise ValueError("Robot drawing geometry is unavailable. Check robot_geometry.cpp.")
        self.radius_mm = radius * 1000
        self.axes.set_xlim(low[0], high[0])
        self.axes.set_ylim(low[1], high[1])
        self.axes.set_zlim(low[2], high[2])

    def show(self, points):
        if self.radius_mm is None:
            raise ValueError("Drawing geometry has not arrived yet.")
        p = np.stack([vector(points.get(name)) for name in ("H", "P", "K", "F")]) * 1000
        self.bone.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
        self.bone.set_color("#1768ac")
        # Three circles show the ball radius around F; this is drawing, not FK.
        t = np.linspace(0, 2 * math.pi, 49)
        for line, (a, b) in zip(self.ball, ((0, 1), (0, 2), (1, 2))):
            ring = np.repeat(p[3, :, None], len(t), axis=1)
            ring[a] += self.radius_mm * np.cos(t)
            ring[b] += self.radius_mm * np.sin(t)
            line.set_data_3d(*ring)
            line.set_color("#16846a")
        for label in self.labels:
            label.remove()
        self.labels = [self.axes.text(*point, "  " + name, color="#25364a")
                       for name, point in zip(("H", "P", "K", "F"), p)]
        self.has_pose = self.live = True
        self.axes.set_title(f"{self.leg}: LIVE measured leg - F is the ball centre")
        self.canvas.draw_idle()

    def mark_not_live(self):
        if not self.live:
            return
        self.live = False
        self.bone.set_color("#888888")
        for line in self.ball:
            line.set_color("#999999")
        self.axes.set_title(f"{self.leg}: NOT LIVE - last valid pose")
        self.canvas.draw_idle()


class LegVisualizationApp:
    def __init__(self, root):
        self.root = root
        self.link = SerialLink(module="leg_visualization")
        self.session = None
        self.confirmed_leg = None
        self.request_at = None
        self.last_message_at = None
        self.stream_timeout_s = None
        self.leg = tk.StringVar(value="FL")
        self.view = tk.StringVar(value="3D")
        self.port = tk.StringVar()
        self.status = tk.StringVar(value="Disconnected. Upload env:leg_visualization before connecting.")
        self.error = tk.StringVar(value="")
        self.timing = tk.StringVar(value="")
        self.angles = [tk.StringVar(value="--") for _ in JOINTS]
        root.title("QuadraLearn - measured single-leg visualization (NO PWM)")
        root.geometry("1080x920")
        root.minsize(940, 720)
        frame = ttk.Frame(root, padding=12)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="Measured leg - forward kinematics", font=("Segoe UI", 17, "bold")).pack(anchor="w")
        ttk.Label(frame, text="No PWM. Move the supported leg slowly by hand. Coordinates are relative to the chassis.").pack(anchor="w", pady=(2, 10))
        controls = ttk.Frame(frame)
        controls.pack(fill="x")
        self.ports = ttk.Combobox(controls, textvariable=self.port, state="readonly", width=12)
        self.ports.pack(side="left")
        ttk.Button(controls, text="Refresh ports", command=self.refresh_ports).pack(side="left", padx=5)
        self.connect_button = ttk.Button(controls, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left")
        ttk.Label(controls, text="    Leg:").pack(side="left")
        selector = ttk.Combobox(controls, textvariable=self.leg, values=LEGS, width=6, state="readonly")
        selector.pack(side="left", padx=5)
        selector.bind("<<ComboboxSelected>>", self.select_leg)
        ttk.Label(controls, text="    View:").pack(side="left")
        view = ttk.Combobox(controls, textvariable=self.view, values=("3D", "Side (x-z)"), width=12, state="readonly")
        view.pack(side="left", padx=5)
        view.bind("<<ComboboxSelected>>", lambda event: self.plot.set_view(self.view.get() != "3D"))
        self.status_label = ttk.Label(frame, textvariable=self.status, wraplength=1000)
        self.status_label.pack(anchor="w", pady=(10, 4))
        angles = ttk.Frame(frame)
        angles.pack(fill="x")
        for name, value in zip(JOINTS, self.angles):
            cell = ttk.Frame(angles, padding=(0, 0, 35, 0))
            cell.pack(side="left")
            ttk.Label(cell, text=name).pack(anchor="w")
            ttk.Label(cell, textvariable=value, font=("Segoe UI", 12, "bold")).pack(anchor="w")
        ttk.Label(frame, textvariable=self.timing).pack(anchor="w", pady=(4, 0))
        error_row = ttk.Frame(frame)
        error_row.pack(fill="x", pady=5)
        ttk.Label(error_row, textvariable=self.error, foreground="#b02020", wraplength=850).pack(side="left", fill="x", expand=True)
        ttk.Button(error_row, text="Clear error", command=lambda: self.error.set("")).pack(side="right")
        self.offset_panel = S14OffsetsPanel(frame, self.apply_offsets, self.error.set, allow_pwm=False)
        self.offset_panel.pack(fill="x", pady=(0, 5))
        plot_frame = ttk.Frame(frame)
        plot_frame.pack(fill="both", expand=True)
        self.plot = LegPlot(plot_frame)
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.timer = root.after(POLL_MS, self.poll)

    def refresh_ports(self):
        names = list_ports()  # Shared helper already returns port names such as COM8.
        self.ports["values"] = names
        if self.port.get() not in names:
            self.port.set(names[0] if names else "")

    def not_live(self, reason):
        self.status.set(reason)
        self.status_label.configure(foreground="#a05000")
        self.plot.mark_not_live()

    def disconnect(self, reason="Disconnected - NOT LIVE."):
        self.link.close()
        self.offset_panel.disconnected()
        self.connect_button.configure(text="Connect")
        self.confirmed_leg = self.request_at = self.session = self.last_message_at = None
        self.not_live(reason)

    def toggle_connection(self):
        if self.link.connected:
            self.disconnect()
            return
        if not self.port.get():
            self.error.set("Choose the USB-to-UART COM port first.")
            return
        try:
            self.link.connect(self.port.get())
            self.connect_button.configure(text="Disconnect")
            self.plot.clear(self.leg.get())
            self.confirmed_leg = self.session = self.last_message_at = None
            self.stream_timeout_s = None
            self.request_at = time.monotonic() + 1.5  # Allow reset/boot; never block the window.
            self.not_live("Connected; waiting for the ESP32 and drawing settings...")
        except Exception as exc:
            self.error.set(str(exc))
            self.disconnect()

    def select_leg(self, _event=None):
        self.plot.clear(self.leg.get())  # Never relabel the old leg's drawing as the new leg.
        for angle in self.angles:
            angle.set("--")
        self.confirmed_leg = self.last_message_at = None
        if self.link.connected:
            self.request_at = time.monotonic()
        self.not_live(f"{self.leg.get()}: waiting for the selected leg...")

    def apply_offsets(self, feedback_V, pwm_us):
        try:
            self.link.request("set_s14_offsets", dict(session=self.session, feedback_V=feedback_V, pwm_us=pwm_us))
            self.offset_panel.set_enabled(False)
        except Exception as exc:
            self.error.set(str(exc))

    def handle_message(self, message):
        if self.session is not None and message.get("session") != self.session:
            self.error.set("ESP32 restarted. Reconnect to load the current geometry and readings.")
            self.disconnect()
            return
        if message["type"] == "reply":
            if not message.get("accepted"):
                self.error.set("Request rejected: " + offset_error(str(message.get("code"))))
                if message.get("command") != "set_s14_offsets":
                    self.disconnect("NOT LIVE - request rejected; reconnect after checking the firmware.")
                    return
            self.session = message.get("session")
        s = message["status"]
        self.offset_panel.update_status(s.get("s14_offsets"), message.get("session"))
        if s.get("leg") != self.leg.get():
            return  # A previous selection may still have one reply in flight.
        if message["type"] == "reply":
            settings = s["settings"]
            timeout = settings["stream_timeout_us"]
            if not finite_number(timeout) or timeout <= 0:
                raise ValueError("Invalid display timeout in firmware settings.")
            self.stream_timeout_s = timeout / 1e6
            self.plot.configure(s["geometry"])
            self.confirmed_leg = s["leg"]
            self.timing.set(f"Firmware display interval: {settings['display_period_us']/1000:g} ms | "
                            f"Maximum measurement age: {settings['max_feedback_age_us']/1000:g} ms")
        if self.confirmed_leg != self.leg.get():
            return
        self.last_message_at = time.monotonic()
        q, quality = s["q_rad"], s["quality"]
        if len(q) != 3 or len(quality) != 3:
            raise ValueError("Expected three joint measurements.")
        for label, angle, valid in zip(self.angles, q, quality):
            label.set(f"{math.degrees(angle):.2f} deg" if valid == "VALID" and finite_number(angle) else f"-- ({valid})")
        if s.get("live"):
            if not all(v == "VALID" for v in quality) or not all(finite_number(v) for v in q):
                raise ValueError("Live pose contains unusable joint readings.")
            self.plot.show(s["points_B_m"])
            self.status.set(f"{self.leg.get()}: LIVE measured pose. H = hip roll, P = hip pitch, K = knee, F = ball centre.")
            self.status_label.configure(foreground="#176b46")
        else:
            joint = s.get("affected_joint", -1)
            reason = f"{JOINTS[joint]}: " if isinstance(joint, int) and 0 <= joint < 3 else ""
            self.not_live(f"{self.leg.get()}: NOT LIVE - {reason}{s.get('code', 'UNAVAILABLE')}")

    def poll(self):
        try:
            if self.link.connected:
                for message in self.link.poll():
                    self.handle_message(message)
                    if not self.link.connected:
                        break
                now = time.monotonic()
                if self.link.connected and self.request_at is not None and now >= self.request_at and self.link.pending is None:
                    self.link.request("select_leg", {"leg": self.leg.get()})
                    self.request_at = None
                # If selection changed during a pending reply, send only the latest choice.
                if (self.link.connected and self.session is not None and self.confirmed_leg != self.leg.get()
                        and self.link.pending is None and self.request_at is None):
                    self.request_at = now
                if self.last_message_at is not None and self.stream_timeout_s is not None:
                    if now - self.last_message_at > self.stream_timeout_s:
                        self.not_live("NOT LIVE - no recent telemetry from the ESP32.")
        except Exception as exc:
            self.error.set(str(exc) + " Use env:leg_visualization and reconnect.")
            self.disconnect()
        self.offset_panel.set_enabled(self.link.connected and self.session is not None
                                      and self.link.pending is None and self.request_at is None)
        self.timer = self.root.after(POLL_MS, self.poll)

    def close(self):
        self.root.after_cancel(self.timer)
        self.link.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    LegVisualizationApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
