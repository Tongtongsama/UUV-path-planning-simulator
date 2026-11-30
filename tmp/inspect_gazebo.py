import os

D = r"artifacts/twin_axial_g12_real_matrix_20261113_01/S1/F1/P4"
lines = open(os.path.join(D, "gazebo.log"), encoding="utf-8", errors="replace").read().splitlines()

print("total lines:", len(lines))
print("=== head (1-18) ===")
for i, l in enumerate(lines[:18], 1):
    print(f"{i:4}: {l[:160]}")

first_trace = next((i for i, l in enumerate(lines) if l.startswith("#0") or "Stack trace" in l), None)
print()
print("first trace line index:", first_trace)
start = max(0, (first_trace or len(lines)) - 12)
print(f"=== just before trace ({start+1}-{(first_trace or len(lines))}) ===")
for i in range(start, (first_trace or len(lines))):
    print(f"{i+1:4}: {lines[i][:160]}")
