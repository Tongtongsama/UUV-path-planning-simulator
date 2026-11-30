import json
import os

BASE = r"artifacts/twin_axial_motion/suite_recheck_20261031"
for case in ("straight", "depth_up", "depth_down", "state_loss", "stale_state", "command_loss"):
    p = os.path.join(BASE, case, "acceptance.json")
    if not os.path.exists(p):
        print(case, "MISSING")
        continue
    a = json.load(open(p, encoding="utf-8"))
    print("=" * 70)
    print(case, "passed =", a.get("passed"))
    for k in ("speed", "depth", "final_pitch_error_deg", "saturation_fraction",
              "pose_coverage", "valid_steps", "controller_steps",
              "zero_by_watchdog_plus_one_step", "error"):
        if k in a:
            print(f"  {k}: {a[k]}")
    failed = [k for k, v in a.get("checks", {}).items() if not v]
    print("  failed checks:", failed if failed else "none")
