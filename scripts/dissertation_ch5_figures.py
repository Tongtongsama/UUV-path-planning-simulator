"""Rebuild dissertation method/result figures from frozen campaign inputs.

Run from the repository root with .venv/Scripts/python.exe.
The plotted curves are geometry or prescribed inputs; no trajectory is fabricated.
"""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/dissertation/figures"
OUT.mkdir(parents=True, exist_ok=True)
BLUE, ORANGE, GREEN, GREY = "#1761a0", "#c05d25", "#268365", "#555d66"
plt.rcParams.update({"font.size": 9, "pdf.fonttype": 42, "axes.spines.top": False,
                     "axes.spines.right": False, "figure.dpi": 160})


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(OUT / f"{name}.png", dpi=180, bbox_inches="tight")
    plt.close(fig)


def scene(ax, obstacles, title):
    ax.add_patch(Rectangle((0, -20), 20, 20, facecolor="none", edgecolor=GREY, lw=1))
    for i, (xmin, xmax, zmin, zmax) in enumerate(obstacles, 1):
        ax.add_patch(Rectangle((xmin, zmin), xmax-xmin, zmax-zmin,
                               facecolor="#aeb9c4", edgecolor="#354657", lw=0.8))
        ax.text((xmin+xmax)/2, (zmin+zmax)/2, f"O{i}", ha="center", va="center", fontsize=8)
    ax.scatter([2], [-10], color=GREEN, s=38, marker="o", zorder=3)
    ax.scatter([18], [-10], color=ORANGE, s=48, marker="*", zorder=3)
    ax.annotate("Start", (2,-10), (2.5,-12.3), fontsize=8)
    ax.annotate("Goal", (18,-10), (15.9,-12.3), fontsize=8)
    ax.set(xlim=(0,20), ylim=(-20,0), xticks=[0,5,10,15,20],
           yticks=[-20,-15,-10,-5,0], xlabel="x / east (m)", ylabel="z / up (m)", title=title)
    ax.set_aspect("equal", adjustable="box")


def scenes():
    # Exact frozen extents in the G12 scene registry.
    spec = ROOT / "artifacts/twin_axial_g12_matrix/python_20261110_01/source/ros2/twin_axial_feasible_matrix/scenes.py"
    import ast
    tree = ast.parse(spec.read_text(encoding="utf-8"))
    extents = next(ast.literal_eval(node.value) for node in tree.body
                   if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "SCENES" for t in node.targets))
    fig, axs = plt.subplots(1, 3, figsize=(6.5, 3.0), constrained_layout=True)
    for ax, name in zip(axs, ("S1", "S2", "S3")):
        scene(ax, extents[name], f"{name}: {'single baffle' if name == 'S1' else 'alternating baffles'}")
    save(fig, "ch5_nominal_scenes")


def nominal_currents():
    fig, axs = plt.subplots(1, 3, figsize=(6.5, 2.7), constrained_layout=True)
    for ax, (name, dx, dz, label) in zip(axs, [
        ("F0", 0, 0, "zero current"), ("F1", -0.05, 0, "westward"),
        ("F2", 0, 0.05, "upward")]):
        ax.axhline(0, color="#b7bdc4", lw=0.7)
        ax.axvline(0, color="#b7bdc4", lw=0.7)
        if dx or dz: ax.arrow(0, 0, dx, dz, width=.0017, head_width=.007,
                              head_length=.009, color=BLUE, length_includes_head=True)
        else: ax.scatter(0,0,s=55,facecolors="white",edgecolors=BLUE,lw=1.5)
        ax.set(xlim=(-.065,.065), ylim=(-.065,.065), xticks=[-.05,0,.05],
               yticks=[-.05,0,.05], title=f"{name}: {label}", xlabel="east component (m/s)")
        if ax is axs[0]: ax.set_ylabel("up component (m/s)")
        ax.set_aspect("equal")
    save(fig, "ch5_nominal_currents")


def measured_current():
    source = ROOT / "ros2/twin_axial_g12_current_v10/schedule.py"
    schedule_record = ROOT / "artifacts/s4_joint18_20261120_01/F2/P0/current_schedule.json"
    module_spec = importlib.util.spec_from_file_location("frozen_v10_schedule", source)
    mod = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(mod)
    saved = json.loads(schedule_record.read_text(encoding="utf-8"))["true_current"]
    assert mod.manifest()["east_mps"] == saved["east_mps"]
    assert mod.manifest()["resampled_to_s"] == saved["resampled_to_s"]
    nav = ROOT / "artifacts/s4_joint18_20261120_01/F2/P0/navigation.jsonl"
    records = [json.loads(line) for line in nav.read_text(encoding="utf-8").splitlines() if line.strip()]
    t_obs = np.array([row["elapsed"] for row in records]); c_obs = np.array([abs(row["current_xz"][0]) for row in records])
    t = np.linspace(0,150,601); c = np.array([abs(mod.current(x)[0]) for x in t])
    fig, ax = plt.subplots(figsize=(6.5, 2.9), constrained_layout=True)
    ax.plot(t, c, color=BLUE, label="prescribed v10 profile (extended)")
    ax.plot(t_obs, c_obs, color=ORANGE, lw=2, label="recorded during S4/F2/P0")
    ax.axvline(t_obs[-1], color=GREY, ls="--", lw=.9)
    ax.annotate(f"mission end {t_obs[-1]:.1f} s", (t_obs[-1], .01),
                xytext=(t_obs[-1]+4,.045), arrowprops={"arrowstyle":"-", "color":GREY}, fontsize=8)
    ax.set(xlim=(0,150), ylim=(0,None), xlabel="mission elapsed time (s)",
           ylabel="|east current| (m/s)")
    ax.legend(frameon=False, loc="upper left", fontsize=8)
    save(fig, "ch5_measured_current_window")


def s4_paths():
    base = ROOT / "artifacts/twin_axial_s4_planning_20261116_04"
    registration = json.loads((base / "preregistration.json").read_text(encoding="utf-8"))["specification"]
    fig, axs = plt.subplots(1, 3, figsize=(6.5,3.0), constrained_layout=True)
    for ax, (directory, name, color) in zip(axs, [
        ("A_raw_astar", "A: raw A*", GREY),
        ("B_safe_shortcut", "B: safe shortcut", BLUE),
        ("C_safe_smoothing", "C: shortcut + Bezier rounding", ORANGE)]):
        scene(ax, registration["obstacles_xmin_xmax_zmin_zmax"], name)
        path = np.array(json.loads((base/directory/"plan.json").read_text(encoding="utf-8"))["path"])
        ax.plot(path[:,0],path[:,1],color=color,lw=1.5,zorder=2)
    save(fig, "ch6_s4_path_variants")


if __name__ == "__main__":
    scenes(); nominal_currents(); measured_current(); s4_paths()
