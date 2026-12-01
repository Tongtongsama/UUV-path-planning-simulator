# UUV Path Planning Simulator — Final Delivery (English)

> **Language / 语言:** **English (current)** · [中文版（Chinese version）](https://github.com/Tongtongsama/UUV-path-planning-simulator/blob/final-delivery/README.md) · [Language editions](LANGUAGES.md)

A modular simulator for **Unmanned Underwater Vehicle (UUV)** path planning,
obstacle avoidance and trajectory tracking. This repository is the final
delivery of the MSc dissertation **“Simulator Development for UUV Path
Planning with Obstacle Avoidance and Trajectory Tracking”** at Nanyang
Technological University (NTU), Project ID **ISM-DISS-05863**.

This branch is the **English edition**. It keeps the final source code,
configuration, tests, ROS 2 chain, demonstration scripts and deliverables.
Development history, daily syncs, experiment drafts, obsolete package
iterations and raw multi-gigabyte evidence are intentionally excluded.

---

## 1. Final Delivery Scope

| Item | Description |
|---|---|
| Core Python simulator | `core/`, `environment/`, `physics/`, `controller/`, `planner/`, `trajectory/`, `navigation/`, `guidance/`, `simulation/` |
| Validation and visualization | `validation/`, `visualization/` |
| Final ROS 2 chain | 27 final packages under `ros2/`: model, PID, guidance, navigation, G12 closed loop, S4 planning/terminal segment, LOTUSim replay and xdyn interface |
| Configuration | Vehicle, controller, scenario, planner and navigation files in `config/` |
| Tests | 1,004 unit/integration tests in `tests/`; evidence regressions that require hundreds of MB of raw records are not included |
| Demonstrations | `delivery/lotusim_demo/`, `delivery/lotusim_demo_v2/` (Linux/NixOS + LOTUSim required) |
| Deliverables | Final technical description, S4 planning figures, LOTUSim comparison material under `deliverables/` |
| Reproduction guide | [REPRODUCTION.md](REPRODUCTION.md) |

---

## 2. Results at a Glance

The following numbers come from the frozen project records. Their original
denominators and boundaries are preserved:

- **Formal S1–S3 nominal matrix:** Python **54/54** passed; GUI/xdyn real
  closed-loop **53/54** passed. The single historical failure remains in the
  denominator and was not replaced by a later reproduction.
- **Nine formal groups:** original acceptance and repeatability checks passed.
- **S4 planning ablation:** A (raw A*), B (safe shortcut), C (safe smoothing),
  and D (B plus a 4 m level terminal segment); D is a separate terminal
  candidate.
- **S4 terminal segment D:** Python **18/18** passed with three strict repeats;
  real GUI/xdyn pilots **5/5** passed (F0/P0, F1/P0, F2/P0, F2/P2, F2/P4).
- **S4 joint matrix:** 3 flows × 6 runs, **18/18** passed; including second-
  and third-round repeats, there are **45 joint records** in total.
- **Tests in this delivery:** `1004 passed` (excluding evidence regressions
  that require the raw large datasets).

> Scope note: the 5 real S4 pilots are **not** an 18-case real matrix; the 45
> joint records are **not** sea trials; the 18 Python records are **not** joint
> measured-current runs. See Section 6.

---

## 3. Repository Layout

```text
core/            Pose, twist, control input, path and trajectory data models
environment/     Obstacles, boundaries, currents, scenarios and world model
physics/         3-DoF underactuated UUV dynamics and integrators
controller/      Cascaded PID, limits and control backends
planner/         A*, occupancy grid, constraints, candidate paths and requests
trajectory/      Trajectory generation, rounding/smoothing and sampling
navigation/      LOS, startup, terminal approach, termination and mission logic
guidance/        LOS / progress-guidance interfaces
simulation/      Cross-module smoke demos and integration examples
validation/      Offline planning, control, navigation and envelope validation
visualization/   Trajectory and scenario visualization
config/          Vehicle, controller, scenario, planner and navigation configs
ros2/            Final ROS 2 / LOTUSim / xdyn chain
tests/           Unit, integration and runnability tests
artifacts/       Only three small provenance fixtures used by tests
delivery/        LOTUSim/Gazebo demonstration scripts and notes
deliverables/    Final technical description, S4 figures and LOTUSim comparison
```

### Final ROS 2 chain (27 packages)

- **Model and control:** `twin_axial_v2`, `twin_axial_motion`, `twin_axial_pid`
- **Guidance and navigation:** `twin_axial_navigation`, `twin_axial_feasible`, `twin_axial_feasible_v2`, `twin_axial_feasible_matrix`
- **G12 closed loop and boundaries:** `twin_axial_g12_real`, `twin_axial_g12_real_v2`, `twin_axial_g12_real_v3`, `twin_axial_g12_matrix`, `twin_axial_g12_boundary_v2`, `twin_axial_g12_boundary_v3`, `twin_axial_g12_link_v6`
- **Currents:** `twin_axial_s3_transient`, `twin_axial_s3_transient_v2`, `twin_axial_g12_current_v2`, `twin_axial_g12_current_v10`
- **S4 planning and terminal segment:** `twin_axial_s4_planning_v1`, `twin_axial_s4_validation_v1`, `twin_axial_s4_terminal_candidate_v1`, `twin_axial_s4_terminal_validation_v1`, `twin_axial_s4_terminal_real_v1`, `twin_axial_s4_current_v1`
- **External integration:** `lotusim_replay`, `minimal_xdyn`, `recorded_replay`

Obsolete iterations (for example `g12_current_v1…v9`, `g12_link_v4/v5`,
`g12_v3_diagnosis*` and `twin_axial_chart_*`) are not part of the final
delivery. Their development records remain in the original development
repository.

---

## 4. Quick Start

Requirements: **Python 3.10+** (verified on Python 3.12). The pure Python
part runs on Windows and Linux.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

Linux/macOS:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

Run the tests from the repository root:

```powershell
python -m pytest -q
```

Expected: `1004 passed`.

Run the core smoke demos:

```powershell
python -m simulation.core_integration_demo
python -m simulation.environment_smoke_demo
python -m simulation.physics_smoke_demo
python -m simulation.control_tracking_demo
python -m simulation.planner_smoke_demo
python -m simulation.trajectory_demo --output artifacts/trajectory_demo
```

---

## 5. Deliverables

### Final technical description

- [UUV Technical Description (English, docx)](deliverables/UUV_Technical_Description_20261121_EN.docx)

### S4 planning demonstration

- [S4 demonstration package notes](deliverables/s4_planning_demonstration_20261118/README.md)
- [A/B/C/D geometry comparison (PNG)](deliverables/s4_planning_demonstration_20261118/01_s4_geometry_paths.png)
- [F0/P0 Python closed-loop comparison (PNG)](deliverables/s4_planning_demonstration_20261118/02_s4_f0_python_closed_loop.png)
- [F2 terminal failure comparison (PNG)](deliverables/s4_planning_demonstration_20261118/03_s4_f2_terminal_failure_comparison.png)
- [Python vs. real xdyn overlay (PNG)](deliverables/s4_planning_demonstration_20261118/04_s4_terminal_python_real_overlay.png)

### LOTUSim comparison and demonstrations

- [LOTUSim comparison notes (English, docx)](deliverables/lotusim_comparison_20261028/LOTUSim_replay_vs_closed_loop_20261028_EN.docx)
- [LOTUSim comparison deck (English, pptx)](deliverables/lotusim_comparison_20261028/LOTUSim_replay_vs_closed_loop_20261028_EN.pptx)
- [LOTUSim demo v1](delivery/lotusim_demo/README.md)
- [LOTUSim demo v2.1](delivery/lotusim_demo_v2/README.md)

The demonstrations in `delivery/` require **x86_64 Linux + Nix**, or
**Windows + WSL2 + NixOS**. A plain PowerShell session cannot run them.
Reading the documents and figures in `deliverables/` does not require
LOTUSim.

---

## 6. Claim Boundaries

This delivery is **simulator-only** software and simulation evidence. It is
not a sea trial, operational deployment or certification.

The following boundaries must be stated together with the results:

- The formal GUI matrix is **53/54**, not 54/54; the historical S1/F1/P4
  failure is retained.
- The 5 real S4 pilots are **not** an 18-case real matrix.
- The 18 S4 Python records are **not** joint measured-current runs.
- The 45 joint records are **not** sea trials and do not constitute
  operational certification.
- The S4 work is **integration and evaluation** of existing A*, safe
  shortcutting, smoothing and terminal-segment methods. It does not claim
  invention of A*, shortcutting or Bézier rounding.
- F0/F1 are control cases (no current / constant current); only F2 uses the
  NOAA measured-current input.
- Black-frame camera MP4 files are not valid video evidence. Use the figures,
  trajectory viewer and GUI still images instead.
- A single-station, short-window, east-only measured current cannot be
  extrapolated to a spatial ocean-current field.

---

## 7. Original Development Repository

This directory is an **independent copy**. The original development
repository at `C:\Users\Songyuan\uuv_simulator` is preserved separately and
still contains daily syncs, experiment backups, the `ref/` literature and the
large `artifacts/` datasets. This delivery uses a fresh Git history so that
development process material and large files are not published.

---

## 8. License

MIT License. See [LICENSE](LICENSE).
