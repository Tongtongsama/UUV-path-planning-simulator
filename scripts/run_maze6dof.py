"""Run the exploratory M1 6-DOF maze with the existing G12/xdyn chain."""
from datetime import datetime
from pathlib import Path
import argparse
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from ros2.twin_axial_maze6dof.runner import run_maze


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path,
                        default=ROOT / "artifacts/maze6dof" / f"run_{datetime.now():%Y%m%d_%H%M%S}")
    parser.add_argument("--case", default="P0")
    parser.add_argument("--flow", default="F0", choices=("F0", "F1", "F2"))
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()
    output = args.output.resolve()
    print(f"M1 output: {output}", flush=True)
    run_maze(output, args.case, args.flow, args.gui)
    print(f"M1 finished: {output}", flush=True)


if __name__ == "__main__":
    main()
