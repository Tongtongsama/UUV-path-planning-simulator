"""Build Appendix B tables from archived records. Prints markdown to stdout."""
import json
import os
import sys

sys.path.insert(0, ".")
from ros2.twin_axial_g12_current_v10 import schedule  # noqa: E402

ROOT = "artifacts"


def load(path):
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)


def table_b1():
    d = load(os.path.join(ROOT, "twin_axial_g12_real_matrix_20261113_01", "final_audit_20261114.json"))
    print("### B.1 Nominal matrix, record by record\n")
    print("| # | Scene | Flow | Case | Verdict | Arrival (s) | Clearance (m) | RMS (m) | Max error (m) |")
    print("|---|---|---|---|---|---:|---:|---:|---:|")
    for r in sorted(d["runs"], key=lambda x: x["index"]):
        arr = "—" if r["arrival_time_s"] is None else f"{r['arrival_time_s']:.2f}"
        print(f"| {r['index']} | {r['scene']} | {r['flow']} | {r['run_case']} | "
              f"{'pass' if r['passed'] else '**fail**'} | {arr} | {r['minimum_clearance_m']:.3f} | "
              f"{r['path_rms_m']:.3f} | {r['path_max_m']:.3f} |")
    print()


def table_b2():
    real = load(os.path.join(ROOT, "twin_axial_g12_real_matrix_20261113_01", "final_audit_20261114.json"))
    py = load(os.path.join(ROOT, "twin_axial_g12_matrix", "python_20261110_01", "matrix.json"))
    print("### B.2 Repetition detail, per group\n")
    print("| Group | Python Δp (m) | Real Δp (m) | Real matched steps | Δ arrival (s) | Δ terminal (s) |")
    print("|---|---:|---:|---:|---:|---:|")
    for name, g in real["groups"].items():
        r = g["repeatability"]
        pr = py["groups"][name]["repeatability"]
        print(f"| {name} | {pr['max_position_difference_m']:.1e} | {r['max_position_difference_m']:.1e} | "
              f"{r['matched_steps']} | {r['arrival_time_difference_s']:.1e} | "
              f"{r['terminal_time_difference_s']:.1e} |")
    print()


def table_b5_b8():
    d = load(os.path.join(ROOT, "s4_joint18_20261120_01", "joint18_summary.json"))
    cases = d.get("cases") or d.get("records") or d
    if isinstance(cases, dict):
        rows = list(cases.values())
    else:
        rows = cases
    print("### B.5 Joint tier, record by record\n")
    print("| Case | Arrival (s) | Clearance (m) | RMS (m) | Max error (m) | Passed |")
    print("|---|---:|---:|---:|---:|---|")
    dose_rows = []
    for r in rows:
        flow = r.get("flow")
        case = r.get("case") or r.get("run_case")
        arr = r.get("arrival_time_s") or r.get("arrival")
        clr = r.get("minimum_clearance_m") or r.get("clearance")
        rms = r.get("path_rms_m") or r.get("rms")
        mx = r.get("path_max_m") or r.get("max_error")
        ok = r.get("passed")
        print(f"| {flow}/{case} | {arr:.2f} | {clr:.3f} | {rms:.3f} | {mx:.3f} | {ok} |")
        if flow == "F0":
            level, dose, label = 0.0, 0.0, "control"
        elif flow == "F1":
            level, dose, label = 0.05, 0.05, "active"
        else:
            level = 0.05
            dose = max(abs(schedule.current(t)[0]) for t in (arr,))
            label = "active" if dose >= 0.1 * level else "**inactive**"
        ratio = "—" if level == 0 else f"{dose / level:.3f}"
        dose_rows.append((f"{flow}/{case}", level, dose, ratio, label))
    print()
    print("### B.8 Factor dose, one row per joint record\n")
    print("| Record | Level (m/s) | Dose (m/s) | Ratio | Label |")
    print("|---|---:|---:|---:|---|")
    for name, level, dose, ratio, label in dose_rows:
        print(f"| joint/{name} | {level:.3f} | {dose:.2e} | {ratio} | {label} |")
    print()


def probe_d():
    base = os.path.join(ROOT, "twin_axial_s4_terminal_validation_20261117_01")
    for name in ("group_summary.json", "plans.json", "repeatability.json", "f2_margins.json"):
        p = os.path.join(base, name)
        print(name, "exists" if os.path.exists(p) else "missing")
        if os.path.exists(p) and name in ("group_summary.json", "repeatability.json"):
            d = load(p)
            print("  keys:", list(d)[:8] if isinstance(d, dict) else type(d).__name__)


if __name__ == "__main__":
    table_b1()
    table_b2()
    table_b5_b8()
    probe_d()
