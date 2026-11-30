import json

p = "artifacts/twin_axial_g12_matrix/python_20261110_01/matrix.json"
d = json.load(open(p, encoding="utf-8"))
print("group      succ  repeat  matched  dpos      darr   dterm")
for name, g in d["groups"].items():
    r = g["repeatability"]
    print(f"{name:10} {g['successful_initials']}/5   "
          f"{str(r['passed']):5}  {r['matched_steps']:6d}  "
          f"{r['max_position_difference_m']:.3e}  "
          f"{r['arrival_time_difference_s']:.3e}  "
          f"{r['terminal_time_difference_s']:.3e}")

a = json.load(open("artifacts/twin_axial_g12_real_matrix_20261113_01/final_audit_20261114.json", encoding="utf-8"))
print()
print("real groups:")
for name, g in a["groups"].items():
    r = g["repeatability"]
    print(f"{name:10} {g['successful_initials']}/5  all_runs={g['all_runs_passed']}  "
          f"repeat={r['passed']}  matched={r['matched_steps']:5d}  "
          f"dpos={r['max_position_difference_m']:.3e}  darr={r['arrival_time_difference_s']:.3e}")
