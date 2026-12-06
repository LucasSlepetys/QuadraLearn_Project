"""Draw robot-frame attitude supplied by the shared ESP32 IMU module.
The PC rotates chassis points for display; it never remaps sensor measurements.
Heading alignment changes only the view. No serial commands or calibration writes.
"""
import math
import time
import tkinter as tk
from tkinter import ttk


def finite_vector(value):
    return (isinstance(value, (list, tuple)) and len(value) == 3 and
            all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in value))


def chassis_bounds(geometry):
    """Use firmware geometry only; never invent dimensions for missing metadata."""
    if not isinstance(geometry, dict) or geometry.get("verified") is not True:
        raise ValueError("Chassis geometry unavailable; upload the updated imu_test firmware.")
    low, high = geometry.get("min_B_m"), geometry.get("max_B_m")
    if not finite_vector(low) or not finite_vector(high) or any(a >= b for a, b in zip(low, high)):
        raise ValueError("Chassis bounds are invalid.")
    return tuple(low), tuple(high)


def rotate_points(points, rpy, heading=0.0):
    """R_view = Rz(yaw - heading) Ry(pitch) Rx(roll); roll/pitch stay unchanged."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw - heading), math.sin(yaw - heading)
    R = ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
         (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
         (-sp, cp*sr, cp*cr))
    return [tuple(sum(R[i][j]*p[j] for j in range(3)) for i in range(3)) for p in points]


class OrientationPanel:
    def __init__(self, parent, app):
        self.parent, self.app = parent, app
        self.reference = None
        self.heading = None
        self.rpy = None
        self.bounds = None
        self.live = False
        self.signature = None
        self.figure = self.canvas = None
        self.plot_error = None
        self.grid = []
        controls = ttk.Frame(parent)
        controls.pack(fill="x")
        self.state = tk.StringVar(value="NOT LIVE — waiting for robot-frame readings.")
        self.state_label = ttk.Label(controls, textvariable=self.state, font=("Segoe UI", 10, "bold"))
        self.state_label.pack(side="left", fill="x", expand=True)
        self.align_button = ttk.Button(controls, text="Align displayed heading", command=self.align_heading, state="disabled")
        self.align_button.pack(side="right")
        self.values = tk.StringVar(value="Robot roll —    pitch —    yaw —")
        ttk.Label(parent, textvariable=self.values).pack(anchor="w", pady=(6, 2))
        self.heading_note = tk.StringVar(value="Heading is not aligned. The arrow shows the robot's front.")
        ttk.Label(parent, textvariable=self.heading_note).pack(anchor="w")
        ttk.Label(parent, text="Raise LEFT side → positive roll. Raise FRONT → negative pitch. Turn left → increasing yaw near level.",
                  wraplength=950).pack(anchor="w", pady=(5, 0))
        plot = ttk.Frame(parent)
        plot.pack(fill="both", expand=True)
        try:
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        except ImportError:
            self.plot_error = "Install requirements_visualization.txt to use the drawing. Other tabs remain available."
            ttk.Label(plot, text=self.plot_error, wraplength=900).pack(pady=25)
            return
        self.figure = Figure(figsize=(8, 4), dpi=100, facecolor="#f7f9fc")
        self.ax = self.figure.add_subplot(111, projection="3d", computed_zorder=False)
        self.figure.subplots_adjust(left=0, right=1, bottom=0, top=1)
        self.ax.set_facecolor("#f7f9fc")
        self.ax.set_proj_type("ortho")
        self.ax.view_init(elev=25, azim=-55)
        self.ax.set_box_aspect((1, 1, 0.75), zoom=1.5)
        self.ax.set_axis_off()
        self.body = Poly3DCollection([], facecolors="#6ba1dc", edgecolors="#244f83", linewidths=2, alpha=0.8, zorder=2)
        self.ax.add_collection3d(self.body)
        self.forward, = self.ax.plot([], [], [], color="#dd741c", linewidth=3, zorder=3)
        self.arrowhead, = self.ax.plot([], [], [], color="#dd741c", linewidth=3, zorder=3)
        self.labels = [self.ax.text(0, 0, 0, text, ha="center", va="center", fontsize=10,
                                    color="#243b57", visible=False, zorder=4)
                       for text in ("FRONT / +x", "REAR", "LEFT / +y", "RIGHT")]
        self.ax.text2D(0.02, 0.03, "Horizontal reference • body orientation only", transform=self.ax.transAxes,
                       color="#64748b", fontsize=9)
        self.canvas = FigureCanvasTkAgg(self.figure, master=plot)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    def set_geometry(self, bounds):
        self.bounds = bounds
        low, high = bounds
        cx, cy, cz = [(a+b)/2 for a, b in zip(low, high)]
        length, width = high[0]-low[0], high[1]-low[1]
        self.body_points = [(low[0], low[1], cz), (high[0], low[1], cz),
                            (high[0], high[1], cz), (low[0], high[1], cz)]
        tip = high[0] + 0.12*length
        self.forward_points = [(cx, cy, cz), (tip, cy, cz)]
        self.head_points = [(tip-0.12*length, cy-0.1*width, cz), (tip, cy, cz),
                            (tip-0.12*length, cy+0.1*width, cz)]
        self.label_points = [(tip+0.2*length, cy, cz), (low[0]-0.12*length, cy, cz),
                             (cx, high[1]+0.18*width, cz), (cx, low[1]-0.18*width, cz)]
        radius = max(math.sqrt(sum(v*v for v in p)) for p in self.body_points+self.label_points)*1.15
        self.ax.set_xlim(-radius, radius)
        self.ax.set_ylim(-radius, radius)
        self.ax.set_zlim(-0.75*radius, 0.75*radius)
        for line in self.grid:
            line.remove()
        self.grid = []
        for i in range(-4, 5):
            extent = 0.75*radius
            at = extent*i/4
            for xs, ys in (([-extent, extent], [at, at]), ([at, at], [-extent, extent])):
                line, = self.ax.plot(xs, ys, [-0.55*radius]*2, color="#cbd5e1", linewidth=0.6, zorder=1)
                self.grid.append(line)

    def mark_not_live(self, message):
        self.state.set(message)
        self.state_label.configure(foreground="#7b4d12")
        self.align_button.configure(state="disabled")
        if self.live and self.canvas:
            self.body.set_facecolor("#b7c1cc")
            self.canvas.draw_idle()
        self.live = False

    def refresh(self):
        s = self.app.status
        if self.plot_error:
            self.mark_not_live(self.plot_error)
            return
        if not s or not self.app.link.connected or self.app.last_rx is None:
            self.mark_not_live("NOT LIVE — connect to the IMU bench; last pose retained.")
            return
        reference = (self.app.session, s["reference_epoch"])
        if reference != self.reference:
            changed = self.reference is not None
            self.reference, self.heading = reference, None
            self.heading_note.set("Sensor reference changed: align displayed heading again." if changed else
                                  "Heading is not aligned. The arrow shows the robot's front.")
        if time.monotonic()-self.app.last_rx > s["settings"]["stream_timeout_us"]/1e6:
            self.mark_not_live("NOT LIVE — no recent PC status; last pose retained.")
            return
        if not s.get("mounting_verified"):
            self.mark_not_live("NOT LIVE — robot-axis mounting is not configured.")
            return
        if (s["state"] != "STREAMING" or not s["orientation"].get("fresh") or
                s.get("body_orientation_quality") != "VALID" or not finite_vector(s.get("body_rpy_rad"))):
            self.mark_not_live("NOT LIVE — robot orientation unavailable or stale; last pose retained.")
            return
        try:
            bounds = chassis_bounds(s.get("chassis"))
        except ValueError as exc:
            self.mark_not_live("NOT LIVE — " + str(exc))
            return
        self.rpy = tuple(s["body_rpy_rad"])
        signature = (reference, bounds, self.rpy, self.heading)
        redraw = signature != self.signature or not self.live
        if bounds != self.bounds:
            self.set_geometry(bounds)
        self.live = True
        self.state.set("LIVE — robot-frame orientation from the shared IMU module")
        self.state_label.configure(foreground="#206044")
        self.align_button.configure(state="normal")
        self.values.set("Robot roll {:+.2f}°    pitch {:+.2f}°    yaw {:+.2f}°".format(*(math.degrees(v) for v in self.rpy)))
        if redraw:
            heading = self.heading if self.heading is not None else 0.0
            self.body.set_verts([rotate_points(self.body_points, self.rpy, heading)])
            self.body.set_facecolor("#6ba1dc")
            for artist, points in ((self.forward, self.forward_points), (self.arrowhead, self.head_points)):
                artist.set_data_3d(*zip(*rotate_points(points, self.rpy, heading)))
            for label, point in zip(self.labels, rotate_points(self.label_points, self.rpy, heading)):
                label.set_position_3d(point)
                label.set_visible(True)
            self.signature = signature
            self.canvas.draw_idle()

    def align_heading(self):
        #Recheck freshness before aligning; never change the underlying measurements.
        self.refresh()
        if not self.live:
            return
        self.heading = self.rpy[2]
        self.heading_note.set("Display heading aligned. Roll, pitch and the reported yaw are unchanged.")
        self.refresh()
