import json
import os

a = json.load(open("artifacts/twin_axial_g12_real_matrix_20261113_01/final_audit_20261114.json", encoding="utf-8"))
cov = [r.get("pose_coverage") for r in a["runs"] if isinstance(r.get("pose_coverage"), (int, float))]
print("nominal real records:", len(cov), "min coverage:", min(cov), "max:", max(cov))

base = "artifacts/twin_axial_s4_terminal_validation_20261117_01"
print("\nS4 D python dir exists:", os.path.isdir(base))
if os.path.isdir(base):
    for name in sorted(os.listdir(base))[:20]:
        p = os.path.join(base, name)
        print(" ", name, os.path.getsize(p) if os.path.isfile(p) else "<dir>")

base2 = "artifacts/twin_axial_s4_terminal_real_pilot_20261118_01"
print("\npilot dir exists:", os.path.isdir(base2))
if os.path.isdir(base2):
    for name in sorted(os.listdir(base2))[:20]:
        p = os.path.join(base2, name)
        print(" ", name, os.path.getsize(p) if os.path.isfile(p) else "<dir>")
