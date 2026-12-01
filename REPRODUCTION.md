# Final Reproduction Guide (English)

> **Language / 语言:** **English (current)** · [中文版（Chinese version）](https://github.com/Tongtongsama/UUV-path-planning-simulator/blob/final-delivery/REPRODUCTION.md) · [Language editions](LANGUAGES.md)

This guide explains how to reproduce the core software behaviour, tests and
figure-level conclusions of this delivery **without the original 9 GB
experiment data**. It also identifies which full closed-loop experiments
require the original evidence and the LOTUSim/xdyn environment.

---

## 1. Environment

### 1.1 Pure Python (required)

- Python **3.10+** (verified on Python 3.12)
- NumPy, PyYAML, Shapely
- pytest (tests)
- SciPy (some validation scripts)
- Matplotlib (visualization and figures)

Windows PowerShell:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

Linux/macOS:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

> Run all commands from the **repository root**. `pytest.ini` sets
> `pythonpath = .`, so `core`, `planner`, `ros2` and other packages can be
> imported directly from the source tree.

### 1.2 LOTUSim / Gazebo / xdyn (optional)

The full G12 + xdyn + Gazebo loop requires:

- x86_64 Linux + Nix, or Windows + WSL2 + NixOS;
- the LOTUSim / Gazebo / xdyn Nix environment and network access (the first
  launch may download several GB);
- the original experiment records (not included in this delivery).

Pure Python tests and smoke demos do not require any of the above.

---

## 2. Reproducing the Tests

From the repository root:

```powershell
python -m pytest -q
```

Expected output:

```text
1004 passed
```

Coverage:

| Area | Tests |
|---|---|
| Core data models | `tests/core/` |
| Environment / world | `tests/environment/` |
| 3-DoF physics | `tests/physics/` |
| Controller / PID | `tests/controller/`, `tests/test_twin_axial_pid.py` |
| Planner / trajectory | `tests/planner/`, `tests/trajectory/` |
| Navigation / guidance | `tests/guidance/`, `tests/test_twin_axial_navigation*.py` |
| Cross-module integration | `tests/integration/` |
| Final G12 / S3 / S4 chain | `tests/test_twin_axial_g12_*.py`, `tests/test_s4_*.py` |
| LOTUSim / xdyn interfaces | `tests/test_lotusim_replay.py`, `tests/test_minimal_xdyn.py`, `tests/test_recorded_replay*.py` |

### Test-scope note

This delivery omits four regression test files that require **hundreds of MB
of raw evidence**:

- `test_twin_axial_g12_real.py`
- `test_twin_axial_g12_real_v3.py`
- `test_lotusim_gazebo_replay.py`
- `test_lotusim_recording.py`

It also omits two assertions that require the complete 54-run G12 evidence
set (`test_gate_binds_xml_and_runner` and
`test_repository_frozen_payload_passes_existing_evidence_verifier`).
Those tests remain runnable in the original development repository. They were
omitted so that the final delivery stays **under 5 MB** and `pytest` is
green, not to hide failures. Original failures, gate refusals and boundary
results are still reported under the scope in Section 6.

---

## 3. Core Smoke Demos

Run from the repository root:

```powershell
python -m simulation.core_integration_demo
python -m simulation.environment_smoke_demo
python -m simulation.physics_smoke_demo
python -m simulation.control_tracking_demo
python -m simulation.planner_smoke_demo
python -m simulation.trajectory_demo --output artifacts/trajectory_demo
```

Expected key output:

- `core_integration_demo`: `Core integration demo completed`;
- `environment_smoke_demo`: `Safe path collision free: True` and
  `Invalid path collision detected: True`;
- `physics_smoke_demo`: `All trajectories inside boundary: True`;
- `control_tracking_demo`: `Control v0.5 tracking demo completed`;
- `planner_smoke_demo`: `detour: SUCCESS` and `blocked: NO_PATH`;
- `trajectory_demo`: writes trajectory files under
  `artifacts/trajectory_demo/`.

---

## 4. Module-Level Reproduction

### 4.1 Planning and S4 geometry

```powershell
python -m pytest tests/test_s4_planning_v1.py -q
python -m pytest tests/test_s4_terminal_candidate_v1.py -q
python -m pytest tests/test_s4_validation_v1.py -q
python -m pytest tests/test_s4_terminal_validation_v1.py -q
```

These tests verify:

- A/B/C/D path geometry and clearance constraints;
- B (safe shortcut) matches the frozen reference path;
- the three-part S4 terminal-segment geometry: `(14, -10) → (18, -10)`
  level terminal segment;
- initial states, planned clearance ≥ 1.5 m and P0 repeat consistency;
- failed/refused records are not overwritten by later runs.

### 4.2 G12 control and transport

```powershell
python -m pytest tests/test_twin_axial_v2_numerical.py -q
python -m pytest tests/test_twin_axial_pid.py -q
python -m pytest tests/test_twin_axial_motion.py -q
python -m pytest tests/test_twin_axial_g12_link_v6.py -q
python -m pytest tests/test_twin_axial_g12_boundary_v2.py tests/test_twin_axial_g12_boundary_v3.py -q
```

Coverage: model state, thrust allocation, PID limits/anti-windup, bounded IPC
reads, transport contract, gate refusal logic and boundary configuration.

### 4.3 LOTUSim replay and xdyn interfaces

```powershell
python -m pytest tests/test_lotusim_replay.py -q
python -m pytest tests/test_minimal_xdyn.py -q
python -m pytest tests/test_recorded_replay.py tests/test_recorded_replay_environment.py -q
```

These tests do not start Gazebo. They verify the replay data model, pose
mapping, interpolation, scene/arm selection and interface failure modes.

---

## 5. Full S4 Joint Closed Loop (External Evidence Required)

Reproducing the full **S4 D + v10 measured-current + G12 + xdyn + Gazebo**
18-run matrix requires the following external assets, which this delivery
**does not include**:

1. The original `artifacts/` evidence tree (about 9.4 GB), including:
   - `artifacts/twin_axial_s4_terminal_validation_20261117_01`
   - `artifacts/twin_axial_s4_terminal_real_pilot_20261118_01`
   - `artifacts/twin_axial_g12_matrix/python_20261110_01`
   - `artifacts/twin_axial_g12_real/...`
   - `artifacts/s4_current_python_20261120_01`
   - `artifacts/s4_joint18_20261120_01`
2. xdyn, LOTUSim and Gazebo under NixOS/WSL2 with the pinned flake lock;
3. the run wrappers from the original development repository
   (`scripts/run_s4_current_joint_gate.sh`,
   `run_s4_current_joint_trial.sh`, `run_s4_joint18_matrix.sh`, etc.).

Code entry points:

- joint gate: `ros2/twin_axial_s4_current_v1/gate.py`
- joint trial: `ros2/twin_axial_s4_current_v1/trial.py`
- S4 scenario and planning: `ros2/twin_axial_s4_terminal_real_v1/mission.py`
- measured current v10: `ros2/twin_axial_g12_current_v10/schedule.py`
- transport/gate: `ros2/twin_axial_g12_link_v6/gate.py`

Recommended order in the original development repository:

```bash
# 1) Gate check (does not start a formal trial)
wsl.exe -d NixOS -- bash /mnt/c/Users/Songyuan/uuv_simulator/scripts/run_s4_current_joint_gate.sh

# 2) Single joint trial
wsl.exe -d NixOS -- bash /mnt/c/Users/Songyuan/uuv_simulator/scripts/run_s4_current_joint_trial.sh

# 3) 18-run matrix (long)
wsl.exe -d NixOS -- bash /mnt/c/Users/Songyuan/uuv_simulator/scripts/run_s4_joint18_matrix.sh
```

> Never fabricate `gate.json` or `acceptance.json` without the original
> evidence. The gate validates releases, source hashes, evidence hashes and
> the registered scene/flow/case identity.

---

## 6. Result Scope Checklist

Use the following denominators when reproducing or citing results:

| Result | Value | Scope |
|---|---:|---|
| Formal S1–S3 Python matrix | 54/54 | Pure Python reference dynamics |
| Formal S1–S3 GUI/xdyn matrix | 53/54 | GUI real closed loop; one historical failure retained |
| Formal group acceptance/repeatability | 9 groups passed | Original acceptance definitions |
| S4 D Python | 18/18 | Three flows × six runs |
| S4 D real pilots | 5/5 | Selected pilots only; not an 18-case real matrix |
| S4 joint 18 | 18/18 | 3 flows × 6 runs |
| S4 joint total records | 45 | 18 + 15 + 12 repeat records |
| Tests in this delivery | 1,004 passed | Excludes evidence regressions |

**Do not merge or interchange these scopes:**

```text
45 joint records  ≠  5 real pilots  ≠  18 Python records  ≠  sea trial
F0/F1 = control (no current / constant current)
F2    = v10 NOAA measured-current
```

---

## 7. Regenerating Deliverables

The figures under `deliverables/s4_planning_demonstration_20261118/` were
generated from the original evidence tree. This delivery keeps the final
PNG/SVG/CSV files and `input_sha256.json`, but **does not include** the
original `artifacts/` data required to regenerate them. In the original
development repository:

```powershell
.\.venv\Scripts\python.exe -B deliverables\s4_planning_demonstration_20261118\build.py
```

Before regeneration, confirm that all 27 inputs listed in
`input_sha256.json` exist and match their hashes. Otherwise the script will
fail because evidence is missing; this is the intended fail-closed behaviour.

---

## 8. LOTUSim Demonstrations

`delivery/lotusim_demo_v2/` and `delivery/lotusim_demo/` are standalone
LOTUSim/Gazebo demonstrations, not part of the pure Python test suite.
Prerequisites:

- x86_64 Linux + Nix, or Windows + WSL2 + NixOS;
- a working graphical environment (WSLg or a Linux desktop);
- network access on the first run to download Nix dependencies.

```bash
cd delivery/lotusim_demo_v2
bash run.sh
```

See [delivery/lotusim_demo_v2/README.md](delivery/lotusim_demo_v2/README.md)
for options and acceptance output. A pure Python environment cannot run this
demonstration. To inspect the final results only, open the docx/pptx/PNG
files under `deliverables/`.

---

## 9. Troubleshooting

### `ModuleNotFoundError: No module named 'core'`

Run commands from the repository root and confirm that `pythonpath = .` in
`pytest.ini` is active. Running a Python file by double-clicking it or from
another directory will break package imports.

### `No module named pytest`

Activate the virtual environment first:

```powershell
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements-dev.txt
```

### Long paths or `OSError` on Windows

Use a short path such as `C:\uuv_delivery` and avoid running the full pytest
suite inside a OneDrive-synchronized directory.

### LOTUSim fails to start

Confirm that you are using **NixOS/WSL2**, not native Windows PowerShell;
confirm that WSLg is available; the first run requires network access. See
`delivery/lotusim_demo_v2/README.md` for detailed troubleshooting.

### pytest collects zero tests

Confirm that the current directory is the repository root and that `tests/`
has not been moved. `testpaths = tests` in `pytest.ini` depends on that
layout.

---

## 10. Reproduction Checklist

- [ ] Python 3.10+ virtual environment activated
- [ ] `python -m pytest -q` reports `1004 passed`
- [ ] All six smoke demos finish successfully
- [ ] docx/pptx/PNG files under `deliverables/` open correctly
- [ ] Results are cited with the scope in Section 6; pilot/joint/Python
      records are not merged into one matrix
- [ ] Simulator-only results are not described as sea trials or operational
      certification
