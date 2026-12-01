# UUV Path Planning Simulator — Final Delivery (中文版)

> **语言 / Language:** **中文（当前）** · [English version](https://github.com/Tongtongsama/UUV-path-planning-simulator/blob/final-delivery-en/README.md) · [语言版本说明](LANGUAGES.md)

面向 **Unmanned Underwater Vehicle (UUV)** 路径规划、避障与轨迹跟踪的模块化仿真器。
本项目是南洋理工大学（NTU）MSc Computer Control and Automation 学位论文
**“Simulator Development for UUV Path Planning with Obstacle Avoidance and
Trajectory Tracking”**（Project ID: ISM-DISS-05863）的最终交付版本。

本仓库只保留最终交付所需的源代码、配置、测试、最终 ROS 2 链路、演示脚本和交付物；
开发过程中的每日同步、实验草稿、历史版本包和原始大数据集不在此仓库中。

---

## 1. 最终交付范围

| 内容 | 说明 |
|---|---|
| 核心 Python 仿真 | `core/`、`environment/`、`physics/`、`controller/`、`planner/`、`trajectory/`、`navigation/`、`guidance/`、`simulation/` |
| 验证与可视化 | `validation/`、`visualization/` |
| 最终 ROS 2 链路 | `ros2/` 下 27 个最终依赖包，覆盖模型、PID、制导、导航、G12 闭环、S4 规划/终点段、LOTUSim 回放与 xdyn 接口 |
| 配置 | `config/` 中车辆、控制器、场景、规划与导航配置 |
| 测试 | `tests/` 中 1,004 个单元/集成测试；不含依赖数百 MB 原始证据的回归测试 |
| 演示 | `delivery/lotusim_demo/`、`delivery/lotusim_demo_v2/`（需要 Linux/NixOS + LOTUSim 环境） |
| 交付物 | `deliverables/` 中的最终技术说明、S4 规划演示图表、LOTUSim 对比材料 |
| 复现指南 | [REPRODUCTION.md](REPRODUCTION.md) |

---

## 2. 结果概览

以下数字来自项目冻结记录，并保留原始口径与边界：

- **正式 S1–S3 名义矩阵**：Python **54/54** 通过；GUI/xdyn 真实闭环 **53/54** 通过，
  唯一失败保留在分母中，未用后续复现替换。
- **九个正式组**：原始验收与重复性检查通过。
- **S4 规划消融**：A（raw A*）、B（safe shortcut）、C（safe smoothing）、
  D（B + 4 m 水平终点段）四类路径；D 为独立终点候选。
- **S4 终点段 D**：Python **18/18** 通过，并完成三组严格重复；
  真实 GUI/xdyn pilot **5/5** 通过（F0/P0、F1/P0、F2/P0、F2/P2、F2/P4）。
- **S4 联合矩阵**：3 种流 × 6 个运行，**18/18** 通过；含第二轮、第三轮 repeat
  共 **45 条 joint 记录**。
- **本交付包测试**：`1004 passed`（不含需要原始大数据集的证据回归）。

> 口径说明：5 条真实 S4 pilot **不是** 18 条真实矩阵；45 条 joint 记录 **不是** 海试；
> 18 条 Python 记录 **不是** joint measured-current。详见第 6 节。

---

## 3. 仓库结构

```text
core/            位姿、速度、控制输入、路径、轨迹等基础数据模型
environment/     障碍物、边界、水流、场景与世界模型
physics/         3-DoF 欠驱动 UUV 动力学与积分器
controller/      级联 PID、限幅、控制后端
planner/         A*、栅格占用、约束、候选路径与规划请求
trajectory/      轨迹生成、圆角/平滑、采样
navigation/      LOS、启动、终点接近、终止与任务调度
guidance/        LOS / progress guidance 接口
simulation/      跨模块 smoke demo 与集成示例
validation/      规划、控制、导航、包络等离线验证脚本
visualization/   轨迹与场景可视化
config/          车辆、控制器、场景、规划器与导航配置
ros2/            最终 ROS 2 / LOTUSim / xdyn 链路
tests/           单元、集成与可运行性测试
artifacts/       仅 3 个很小的测试夹具（provenance JSON）
delivery/        LOTUSim/Gazebo 演示脚本与说明
deliverables/    最终技术说明、S4 图表、LOTUSim 对比文档
```

### ROS 2 最终链路（27 个包）

- **模型与控制**：`twin_axial_v2`、`twin_axial_motion`、`twin_axial_pid`
- **制导与导航**：`twin_axial_navigation`、`twin_axial_feasible`、`twin_axial_feasible_v2`、`twin_axial_feasible_matrix`
- **G12 闭环与边界**：`twin_axial_g12_real`、`twin_axial_g12_real_v2`、`twin_axial_g12_real_v3`、`twin_axial_g12_matrix`、`twin_axial_g12_boundary_v2`、`twin_axial_g12_boundary_v3`、`twin_axial_g12_link_v6`
- **水流**：`twin_axial_s3_transient`、`twin_axial_s3_transient_v2`、`twin_axial_g12_current_v2`、`twin_axial_g12_current_v10`
- **S4 规划与终点段**：`twin_axial_s4_planning_v1`、`twin_axial_s4_validation_v1`、`twin_axial_s4_terminal_candidate_v1`、`twin_axial_s4_terminal_validation_v1`、`twin_axial_s4_terminal_real_v1`、`twin_axial_s4_current_v1`
- **外部集成**：`lotusim_replay`、`minimal_xdyn`、`recorded_replay`

旧迭代包（如 `g12_current_v1…v9`、`g12_link_v4/v5`、`g12_v3_diagnosis*`、
`twin_axial_chart_*` 等）不进入最终交付版；它们对应的开发记录保留在原始开发目录。

---

## 4. 快速开始

要求：**Python 3.10+**（本交付包在 Python 3.12 上验证），Windows/Linux 均可运行纯 Python 部分。

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

Linux/macOS：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-validation.txt -r requirements-visualization.txt
```

运行测试（在仓库根目录）：

```powershell
python -m pytest -q
```

预期：`1004 passed`。

运行核心 smoke demo：

```powershell
python -m simulation.core_integration_demo
python -m simulation.environment_smoke_demo
python -m simulation.physics_smoke_demo
python -m simulation.control_tracking_demo
python -m simulation.planner_smoke_demo
python -m simulation.trajectory_demo --output artifacts/trajectory_demo
```

---

## 5. 交付物

### 最终技术说明

- [UUV 项目完整技术说明（docx）](deliverables/UUV项目完整技术说明_20261121.docx)

### S4 规划演示

- [S4 演示包说明](deliverables/s4_planning_demonstration_20261118/README.md)
- [A/B/C/D 路径几何对比（PNG）](deliverables/s4_planning_demonstration_20261118/01_s4_geometry_paths.png)
- [F0/P0 Python 闭环对比（PNG）](deliverables/s4_planning_demonstration_20261118/02_s4_f0_python_closed_loop.png)
- [F2 终点失败对比（PNG）](deliverables/s4_planning_demonstration_20261118/03_s4_f2_terminal_failure_comparison.png)
- [Python 与真实 xdyn 叠加（PNG）](deliverables/s4_planning_demonstration_20261118/04_s4_terminal_python_real_overlay.png)

### LOTUSim 对比与演示

- [LOTUSim 对比说明（docx）](deliverables/lotusim_comparison_20261028/LOTUSim_replay_vs_closed_loop_20261028.docx)
- [LOTUSim 对比演示（pptx）](deliverables/lotusim_comparison_20261028/LOTUSim_replay_vs_closed_loop_20261028.pptx)
- [LOTUSim demo v1](delivery/lotusim_demo/README.md)
- [LOTUSim demo v2.1](delivery/lotusim_demo_v2/README.md)

`delivery/` 下的演示需要 **x86_64 Linux + Nix**，或 **Windows + WSL2 + NixOS**；
纯 PowerShell 不能直接运行。若只需查看最终文档与图表，不需要安装 LOTUSim。

---

## 6. 结论边界

本交付包是 **simulator-only** 的软件与仿真证据，不是实艇部署或海试认证。

必须同时说明：

- 正式 GUI 矩阵是 **53/54**，不是 54/54；S1/F1/P4 的历史失败保留。
- 5 条真实 S4 pilot **不等于** 18 条真实矩阵。
- 18 条 S4 Python 记录 **不等于** joint measured-current。
- 45 条 joint 记录 **不等于** 海试，也不等于 operational certification。
- S4 的工作是既有 A*、安全捷径、平滑与终点段方法的 **集成与评估**，
  不声称发明了 A*、捷径化或 Bézier 圆角。
- F0/F1 是 control（无流/常流），只有 F2 是 NOAA 实测流输入。
- 相机黑帧 MP4 不作为有效视频证据；展示以图表、轨迹查看器和 GUI 静帧为准。
- 单站、短窗口、east-only 的实测流不能外推为空间海流场。

---

## 7. 原始开发记录

本目录是**独立副本**。原始开发目录 `C:\Users\Songyuan\uuv_simulator` 保持原样，
其中仍保留每日同步、实验备份、`ref/` 文献和 `artifacts/` 大数据集。
本交付版使用全新的 Git 历史，避免把开发过程和大文件带入发布仓库。

---

## 8. 许可

MIT License，见 [LICENSE](LICENSE)。
