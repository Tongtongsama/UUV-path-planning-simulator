import json
import os
import time

D = r"artifacts/twin_axial_g12_real_matrix_20261113_01/S1/F1/P4"

names = [
    "state.jsonl", "transactions.jsonl", "commands.jsonl", "commands.ipc.jsonl",
    "gazebo_poses.jsonl", "navigation.jsonl", "gateway.log", "xdyn.log",
    "gateway_error.txt", "gazebo.log", "run_status.json", "acceptance.json",
]
print("file                     size    mtime")
for n in names:
    p = os.path.join(D, n)
    if not os.path.exists(p):
        print(f"{n:24} MISSING")
        continue
    st = os.stat(p)
    print(f"{n:24} {st.st_size:9d}  {time.strftime('%H:%M:%S', time.localtime(st.st_mtime))}")

print()
for n, key in (("state.jsonl", "elapsed_end"),
               ("commands.jsonl", "simulation_stamp"),
               ("gazebo_poses.jsonl", "time")):
    p = os.path.join(D, n)
    rows = [json.loads(l) for l in open(p, encoding="utf-8") if l.strip()]
    print(f"{n:20} rows={len(rows):4d}  first={rows[0][key]}  last={rows[-1][key]}")

print()
nav = [json.loads(l) for l in open(os.path.join(D, "navigation.jsonl"), encoding="utf-8") if l.strip()]
print("navigation rows", len(nav), "last elapsed", nav[-1].get("elapsed"))
print("last nav record keys:", sorted(nav[-1]))
