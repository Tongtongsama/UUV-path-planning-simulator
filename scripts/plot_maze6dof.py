"""Plot one M1 run: planned path, actual x-z trajectory and clearance."""
import argparse
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()
    run = args.run
    plan = json.loads((run / "plan.json").read_text(encoding="utf-8"))
    nav = [json.loads(line) for line in (run / "navigation.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    out = args.output or run / "maze6dof_trajectory.png"

    figure, axes = plt.subplots(2, 1, figsize=(10, 8), layout="constrained",
                                gridspec_kw={"height_ratios": [3, 1]})
    ax = axes[0]
    for index, (xmin, xmax, zmin, zmax) in enumerate(plan["obstacles"]):
        ax.add_patch(Rectangle((xmin, zmin), xmax - xmin, zmax - zmin,
                               facecolor="#d8dce0", edgecolor="#454b54", lw=.8))
    ax.plot([p[0] for p in plan["path"]], [p[1] for p in plan["path"]],
            "--", color="#007f86", lw=1.3, label="planned A* path")
    ax.plot([r["position_xz"][0] for r in nav], [r["position_xz"][1] for r in nav],
            "-", color="#e07a2d", lw=1.8, label="xdyn 6-DOF actual")
    ax.scatter([2], [-10], c="#13874a", s=35, zorder=5, label="start")
    ax.scatter([26], [-10], c="#b43f42", s=35, zorder=5, label="goal")
    ax.set(xlim=(0, 28), ylim=(-20, 0), xlabel="x (m)", ylabel="z (m)",
           title="M1 6-DOF maze: existing G12/PID/xdyn chain")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=.18)
    ax.legend(loc="lower left", fontsize=8)

    ax2 = axes[1]
    ax2.plot([r["elapsed"] for r in nav], [r["swept_clearance_m"] for r in nav],
             color="#525d6a", lw=1)
    ax2.axhline(.9, color="#b43f42", ls="--", lw=.8, label="0.9 m safety")
    ax2.set(xlabel="simulation time (s)", ylabel="clearance (m)")
    ax2.grid(alpha=.2)
    ax2.legend(fontsize=8)

    figure.savefig(out, dpi=170, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    main()
