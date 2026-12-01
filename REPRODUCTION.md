# 最终复现指南（中文版）

> **语言 / Language:** **中文（当前）** · [English version](https://github.com/Tongtongsama/UUV-path-planning-simulator/blob/final-delivery-en/REPRODUCTION.md) · [语言版本说明](LANGUAGES.md)

本指南说明如何在**不依赖原始 9 GB 实验数据**的前提下复现本交付包的核心
软件行为、测试与图表结论；同时说明哪些完整闭环实验需要原始证据和
LOTUSim/xdyn 环境。

---

## 1. 环境要求

### 1.1 纯 Python 部分（必需）

- Python **3.10+**（本包在 Python 3.12 上验证）
- NumPy、PyYAML、Shapely
- pytest（测试）
- SciPy（部分 validation 脚本）
- Matplotlib（可视化与图表）

Windows PowerShell：

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

Linux/macOS：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

> 所有命令都在**本仓库根目录**执行。`pytest.ini` 已设置 `pythonpath = .`，
> 因此 `core`、`planner`、`ros2` 等包可以按源码目录直接导入。

### 1.2 LOTUSim / Gazebo / xdyn 部分（可选）

完整 G12 + xdyn + Gazebo 闭环需要：

- x86_64 Linux + Nix，或 Windows + WSL2 + NixOS；
- LOTUSim / Gazebo / xdyn 的 Nix 环境与网络（首次启动可能需要下载数 GB）；
- 原始实验记录（本交付包不包含）。

纯 Python 测试与 smoke demo 不需要以上环境。

---

## 2. 测试复现

在仓库根目录运行：

```powershell
python -m pytest -q
```

预期输出：

```text
1004 passed
```

测试覆盖：

| 范围 | 对应测试 |
|---|---|
| Core 数据模型 | `tests/core/` |
| Environment / World | `tests/environment/` |
| 3-DoF Physics | `tests/physics/` |
| Controller / PID | `tests/controller/`、`tests/test_twin_axial_pid.py` |
| Planner / Trajectory | `tests/planner/`、`tests/trajectory/` |
| Navigation / Guidance | `tests/guidance/`、`tests/test_twin_axial_navigation*.py` |
| 跨模块集成 | `tests/integration/` |
| G12 / S3 / S4 最终链路 | `tests/test_twin_axial_g12_*.py`、`tests/test_s4_*.py` |
| LOTUSim / xdyn 接口 | `tests/test_lotusim_replay.py`、`tests/test_minimal_xdyn.py`、`tests/test_recorded_replay*.py` |

### 测试范围说明

本交付版删除了 4 个依赖**数百 MB 原始证据目录**的回归测试文件：

- `test_twin_axial_g12_real.py`
- `test_twin_axial_g12_real_v3.py`
- `test_lotusim_gazebo_replay.py`
- `test_lotusim_recording.py`

同时移除了 2 个需要完整 54 条 G12 证据的断言（`test_gate_binds_xml_and_runner`、
`test_repository_frozen_payload_passes_existing_evidence_verifier`）。
这些测试在原始开发目录中仍可运行；删除它们是为了让最终交付包保持
**小于 5 MB** 且 `pytest` 全绿，而不是隐藏失败。原始失败、门禁拒绝与
边界结果仍按第 6 节口径保留。

---

## 3. 核心 smoke demo

在仓库根目录依次运行：

```powershell
python -m simulation.core_integration_demo
python -m simulation.environment_smoke_demo
python -m simulation.physics_smoke_demo
python -m simulation.control_tracking_demo
python -m simulation.planner_smoke_demo
python -m simulation.trajectory_demo --output artifacts/trajectory_demo
```

预期关键输出：

- `core_integration_demo`：`Core integration demo completed`；
- `environment_smoke_demo`：`Safe path collision free: True`，
  `Invalid path collision detected: True`；
- `physics_smoke_demo`：`All trajectories inside boundary: True`；
- `control_tracking_demo`：`Control v0.5 tracking demo completed`；
- `planner_smoke_demo`：`detour: SUCCESS`、`blocked: NO_PATH`；
- `trajectory_demo`：在 `artifacts/trajectory_demo/` 生成轨迹文件。

---

## 4. 分模块复现

### 4.1 规划与 S4 几何

```powershell
python -m pytest tests/test_s4_planning_v1.py -q
python -m pytest tests/test_s4_terminal_candidate_v1.py -q
python -m pytest tests/test_s4_validation_v1.py -q
python -m pytest tests/test_s4_terminal_validation_v1.py -q
```

这些测试验证：

- A/B/C/D 路径的几何与净距约束；
- B（safe shortcut）与冻结参考路径一致；
- S4 终点段 D 的三段式几何：`(14, -10) → (18, -10)` 水平终点段；
- 初始状态、规划净距 ≥ 1.5 m、P0 repeat 一致性；
- 失败/拒绝记录不会被重复运行改写。

### 4.2 G12 控制与传输

```powershell
python -m pytest tests/test_twin_axial_v2_numerical.py -q
python -m pytest tests/test_twin_axial_pid.py -q
python -m pytest tests/test_twin_axial_motion.py -q
python -m pytest tests/test_twin_axial_g12_link_v6.py -q
python -m pytest tests/test_twin_axial_g12_boundary_v2.py tests/test_twin_axial_g12_boundary_v3.py -q
```

覆盖：模型状态、推力分配、PID 限幅/抗饱和、IPC 有界读取、传输契约、
门禁拒绝逻辑与边界配置。

### 4.3 LOTUSim 回放与 xdyn 接口

```powershell
python -m pytest tests/test_lotusim_replay.py -q
python -m pytest tests/test_minimal_xdyn.py -q
python -m pytest tests/test_recorded_replay.py tests/test_recorded_replay_environment.py -q
```

这些测试不需要启动 Gazebo，只验证回放数据模型、位姿映射、插值、
场景/臂选择与接口失败模式。

---

## 5. 完整 S4 joint 闭环（需要原始证据与环境）

完整复现 **S4 D + v10 measured-current + G12 + xdyn + Gazebo** 的 18 矩阵
需要以下外部条件，本交付包**不包含**：

1. 原始 `artifacts/` 证据目录（约 9.4 GB），包括：
   - `artifacts/twin_axial_s4_terminal_validation_20261117_01`
   - `artifacts/twin_axial_s4_terminal_real_pilot_20261118_01`
   - `artifacts/twin_axial_g12_matrix/python_20261110_01`
   - `artifacts/twin_axial_g12_real/...`
   - `artifacts/s4_current_python_20261120_01`
   - `artifacts/s4_joint18_20261120_01`
2. NixOS/WSL2 中的 xdyn、LOTUSim、Gazebo 与固定 flake lock；
3. 原始开发目录中的运行包装脚本（`scripts/run_s4_current_joint_gate.sh`、
   `run_s4_current_joint_trial.sh`、`run_s4_joint18_matrix.sh` 等）。

代码入口：

- 联合门禁：`ros2/twin_axial_s4_current_v1/gate.py`
- 联合 trial：`ros2/twin_axial_s4_current_v1/trial.py`
- S4 场景与规划：`ros2/twin_axial_s4_terminal_real_v1/mission.py`
- 实测流 v10：`ros2/twin_axial_g12_current_v10/schedule.py`
- 传输/门禁：`ros2/twin_axial_g12_link_v6/gate.py`

在原始开发目录中，推荐顺序：

```bash
# 1) 门禁（不启动正式 trial）
wsl.exe -d NixOS -- bash /mnt/c/Users/Songyuan/uuv_simulator/scripts/run_s4_current_joint_gate.sh

# 2) 单条 joint trial
wsl.exe -d NixOS -- bash /mnt/c/Users/Songyuan/uuv_simulator/scripts/run_s4_current_joint_trial.sh

# 3) 18 矩阵（时间长）
wsl.exe -d NixOS -- bash /mnt/c/Users/Songyuan/uuv_simulator/scripts/run_s4_joint18_matrix.sh
```

> 不要在没有原始证据的情况下伪造 `gate.json` 或 `acceptance.json`。
> 门禁会校验 release、源码哈希、证据哈希与 scene/flow/case 注册信息。

---

## 6. 结果口径核对

复现或引用结果时，请使用以下口径：

| 结果 | 数值 | 范围 |
|---|---:|---|
| 正式 S1–S3 Python 矩阵 | 54/54 | 纯 Python 参考动力学 |
| 正式 S1–S3 GUI/xdyn 矩阵 | 53/54 | GUI 真实闭环；保留 1 个历史失败 |
| 正式组验收/重复性 | 9 组通过 | 原始验收口径 |
| S4 D Python | 18/18 | 三种流 × 六种运行 |
| S4 D 真实 pilot | 5/5 | 仅是选定 pilot，不是 18 真实矩阵 |
| S4 joint 18 | 18/18 | 3 流 × 6 运行 |
| S4 joint 总记录 | 45 条 | 18 + 15 + 12 条 repeat |
| 本交付包测试 | 1,004 passed | 不含证据回归 |

**不能合并或互换的口径：**

```text
45 joint  ≠  5 real pilot  ≠  18 Python  ≠  sea trial
F0/F1     =  control（无流/常流）
F2        =  v10 NOAA measured-current
```

---

## 7. 交付物重新生成

`deliverables/s4_planning_demonstration_20261118/` 中的图表由原始证据目录生成。
本交付包保留最终 PNG/SVG/CSV 和 `input_sha256.json`，但**不包含**重新生成所需的
原始 `artifacts/` 数据。若在原始开发目录中重新生成：

```powershell
.\.venv\Scripts\python.exe -B deliverables\s4_planning_demonstration_20261118\build.py
```

重新生成前请确认 `input_sha256.json` 中的 27 个输入文件都存在且哈希一致；
否则脚本会因缺少证据而失败，这是预期的 fail-closed 行为。

---

## 8. LOTUSim 演示

`delivery/lotusim_demo_v2/` 与 `delivery/lotusim_demo/` 是独立的 LOTUSim/Gazebo
演示脚本，不是纯 Python 测试的一部分。运行前提：

- x86_64 Linux + Nix，或 Windows + WSL2 + NixOS；
- 可用的图形环境（WSLg 或 Linux 桌面）；
- 首次运行需要网络下载 Nix 依赖。

```bash
cd delivery/lotusim_demo_v2
bash run.sh
```

详细参数与验收输出见 [delivery/lotusim_demo_v2/README.md](delivery/lotusim_demo_v2/README.md)。
纯 Python 环境无法运行该演示；如只需查看最终结果，请直接打开 `deliverables/` 中的
docx/pptx/PNG。

---

## 9. 常见问题

### `ModuleNotFoundError: No module named 'core'`

请在仓库根目录运行命令，并确认 `pytest.ini` 中的 `pythonpath = .` 生效。
直接双击 Python 文件或在其他目录运行会破坏包导入。

### `No module named pytest`

先激活虚拟环境：

```powershell
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements-dev.txt
```

### Windows 下路径过长或 `OSError`

建议把仓库放在较短路径（例如 `C:\uuv_delivery`），并避免在 OneDrive 同步目录中
运行完整 pytest。

### LOTUSim 启动失败

确认使用的是 **NixOS/WSL2** 而不是原生 Windows PowerShell；确认 WSLg 可用；
首次运行需要网络。详细排错见 `delivery/lotusim_demo_v2/README.md`。

### `pytest` 收集到 0 个测试

确认当前目录是仓库根目录，并且 `tests/` 未被移动；`pytest.ini` 的
`testpaths = tests` 依赖该目录结构。

---

## 10. 复现检查清单

- [ ] Python 3.10+ 虚拟环境已激活
- [ ] `python -m pytest -q` 输出 `1004 passed`
- [ ] 六个 smoke demo 均正常结束
- [ ] `deliverables/` 中 docx/pptx/PNG 可打开
- [ ] 引用结果时使用第 6 节口径，不把 pilot/joint/Python 混为一个矩阵
- [ ] 不把 simulator-only 结果表述为海试或 operational certification
