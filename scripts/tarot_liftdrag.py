#!/usr/bin/env python3
"""Static, single-rotor LiftDrag calibration for the Tarot two-blade propeller."""
from pathlib import Path
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

MODELS = Path(__file__).resolve().parents[1] / "models"
VECTORS = ("cp", "forward", "upward")
GROUPS = {
    "Blade": ("area", "air_density", *VECTORS),
    "Aerodynamics": ("a0", "alpha_stall", "cla", "cda", "cma", "cla_stall", "cda_stall", "cma_stall"),
    "Comparison": ("kf", "kq", "max_rpm"),
}
UNITS = {"area": "m² / blade", "air_density": "kg/m³", "cp": "x y z, m",
         "forward": "x y z", "upward": "x y z", "a0": "rad", "alpha_stall": "rad",
         "max_rpm": "RPM", "kf": "N/(rad/s)²", "kq": "N·m/(rad/s)²"}


def defaults():
    def plugin(model, name):
        tree = ET.parse(MODELS / model / "model.sdf")
        return tree.find(f".//plugin[@name='{name}']")
    blade = plugin("tarot_x8_with_ardupilot", "gz::sim::systems::LiftDrag")
    fitted = plugin("tarot_x8_fitted", "tarot::FittedRotor")
    values = {k: blade.findtext(k) for k in GROUPS["Blade"] + GROUPS["Aerodynamics"]}
    values.update(kf=fitted.findtext("kf"), kq=fitted.findtext("kq"), max_rpm="8000")
    return values


def coefficients(p, angle):
    stall = p["alpha_stall"]
    inside = np.clip(angle, -stall, stall)
    result = []
    for key in ("cla", "cda", "cma"):
        value = p[key]*inside + p[key+"_stall"]*(angle-inside)
        if key == "cda":
            value = np.abs(value)
        else:
            value = np.where(angle > stall, np.maximum(value, 0), value)
            value = np.where(angle < -stall, np.minimum(value, 0), value)
        result.append(value)
    return result


def unit(v):
    length = np.linalg.norm(v)
    if length < 1e-10:
        raise ValueError("Direction vectors must have nonzero length and independent axes.")
    return v/length


def predict(p, rpm):
    # Rotor 0 spins about -Z. Its opposite blade is a half-turn copy:
    # both have the same axial force and shaft moment.
    cp = p["cp"]
    forward, upward = unit(p["forward"]), unit(p["upward"])
    span = unit(np.cross(forward, upward))
    velocity = np.cross([0, 0, -1], cp)  # velocity per rad/s
    speed = np.linalg.norm(velocity)
    projected = velocity - span*np.dot(span, velocity)
    if speed == 0 or np.linalg.norm(projected) < 1e-10 or forward @ velocity <= 0:
        return np.zeros_like(rpm), np.zeros_like(rpm), 0., 0.
    drag = -unit(projected)
    lift = unit(np.cross(span, projected))
    offset = np.arccos(np.clip(lift @ upward, -1, 1))
    alpha = p["a0"] + (offset if lift @ forward >= 0 else -offset)
    while abs(alpha) > np.pi/2:
        alpha -= np.copysign(np.pi, alpha)
    cl, cd, cm = coefficients(p, alpha)
    sweep = 1 - (span @ (velocity/speed))**2
    factor = p["air_density"] * p["area"] * (projected @ projected) * sweep  # two blades
    force = factor*(cl*lift + cd*drag)
    shaft = (np.cross(cp, force) + factor*cm*span)[2]
    omega = rpm*(2*np.pi/60)
    active = omega*speed > .01
    return active*force[2]*omega**2, active*shaft*omega**2, force[2], shaft


class Tuner:
    def __init__(self, root):
        root.title("Tarot propeller · LiftDrag calibration")
        self.initial = defaults()
        self.fields = {}
        self.timer = None
        left = ttk.Frame(root, padding=12)
        left.pack(side="left", fill="y")
        ttk.Label(left, text="Static rotor · two blades").pack(anchor="w")
        tabs = ttk.Notebook(left)
        tabs.pack(fill="x", pady=10)
        for title, keys in GROUPS.items():
            frame = ttk.Frame(tabs, padding=8)
            tabs.add(frame, text=title)
            for row, key in enumerate(keys):
                ttk.Label(frame, text=key).grid(row=row, column=0, sticky="w")
                var = tk.StringVar(value=self.initial[key])
                self.fields[key] = var
                ttk.Entry(frame, textvariable=var, width=22).grid(row=row, column=1, pady=3)
                ttk.Label(frame, text=UNITS.get(key, "/rad")).grid(row=row, column=2, sticky="w")
                var.trace_add("write", self.schedule)
        ttk.Button(left, text="Use STL estimate · 20 mm root cut", command=self.use_geometry).pack(fill="x")
        ttk.Button(left, text="Reset to model SDF", command=self.reset).pack(fill="x", pady=5)
        ttk.Button(left, text="Copy blade plugin XML", command=self.copy).pack(fill="x")
        self.status = tk.StringVar()
        ttk.Label(left, textvariable=self.status, wraplength=320).pack(anchor="w", pady=14)
        self.root = root
        fig = Figure(figsize=(8, 6), constrained_layout=True)
        self.axes = fig.subplots(2, 2).ravel()
        self.canvas = FigureCanvasTkAgg(fig, master=root)
        self.canvas.get_tk_widget().pack(side="right", fill="both", expand=True)
        self.refresh()

    def schedule(self, *_):
        if self.timer:
            self.root.after_cancel(self.timer)
        self.timer = self.root.after(100, self.refresh)

    def use_geometry(self):
        self.fields["area"].set("0.00458")
        self.fields["cp"].set("0.1136 0 0")

    def reset(self):
        for key, var in self.fields.items():
            var.set(self.initial[key])

    def values(self):
        p = {}
        for k, var in self.fields.items():
            try:
                v = np.array([float(n) for n in var.get().split()]) if k in VECTORS else float(var.get())
            except ValueError:
                raise ValueError(f"Enter numeric values for {k}.") from None
            if k in VECTORS and v.shape != (3,) or not np.isfinite(v).all():
                raise ValueError(f"Check {k}. Vectors require three finite numbers.")
            p[k] = v
        for k in ("area", "air_density", "kf", "kq", "max_rpm"):
            if p[k] <= 0:
                raise ValueError(f"{k} must be positive.")
        if not 0 < p["alpha_stall"] <= np.pi/2 or abs(p["a0"]) > np.pi:
            raise ValueError("Use 0 < alpha_stall ≤ π/2 and |a0| ≤ π, in radians.")
        return p

    def refresh(self):
        self.timer = None
        try:
            p = self.values()
            rpm = np.linspace(0, p["max_rpm"], 240)
            thrust, torque, kf, kq = predict(p, rpm)
        except ValueError as exc:
            self.status.set(str(exc))
            return
        omega2 = (rpm*2*np.pi/60)**2
        for ax in self.axes:
            ax.clear()
        for ax, ref, data, label in zip(self.axes[:2], (p["kf"], p["kq"]), (thrust, torque),
                                         ("Thrust (N)", "Reaction torque about +Z (N·m)")):
            ax.plot(rpm, ref*omega2, "--", color="black", label="Tarot fit")
            ax.plot(rpm, data, label="LiftDrag")
            ax.set(xlabel="Rotor speed (RPM)", ylabel=label)
            ax.legend()
        alpha = np.linspace(-np.pi/2, np.pi/2, 361)
        cl, cd, cm = coefficients(p, alpha)
        for curve, name in ((cl, "CL"), (cd, "CD"), (cm, "CM")):
            self.axes[2].plot(np.degrees(alpha), curve, label=name)
        self.axes[2].set(xlabel="Effective angle (degrees)", ylabel="Unswept coefficient")
        self.axes[2].legend()
        self.axes[3].axhline(100, color="black", linestyle="--")
        ratios = np.array([kf/p["kf"], kq/p["kq"]])*100
        self.axes[3].bar(["Thrust kf", "Torque kq"], ratios, color=["steelblue", "peru"])
        self.axes[3].set_ylabel("Percent of fitted coefficient")
        for ax in self.axes:
            ax.grid(alpha=.2)
        self.canvas.draw_idle()
        self.status.set(f"kf   {kf:.7g}   ({ratios[0]-100:+.2f}% error)\nkq   {kq:.7g}   ({ratios[1]-100:+.2f}% error)\n\nStill air, shaft fixed. Geometry fields describe the +X blade of rotor 0 in its link frame.")

    def copy(self):
        try:
            p = self.values()
            predict(p, np.array([1000.]))
        except ValueError as exc:
            self.status.set(str(exc))
            return
        node = ET.Element("plugin", filename="gz-sim-lift-drag-system", name="gz::sim::systems::LiftDrag")
        for key in GROUPS["Blade"] + GROUPS["Aerodynamics"]:
            ET.SubElement(node, key).text = self.fields[key].get()
        ET.SubElement(node, "link_name").text = "tarot_x8::rotor_0"
        ET.indent(node)
        self.root.clipboard_clear()
        self.root.clipboard_append(ET.tostring(node, encoding="unicode"))
        self.status.set("Copied the +X blade plugin for rotor 0.")

if __name__ == "__main__":
    window = tk.Tk()
    Tuner(window)
    window.mainloop()
