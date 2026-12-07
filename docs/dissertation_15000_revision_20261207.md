# 2026-12-07 修订记录

对应审阅意见：`docs/dissertation_15000_review_20261207.md`
修改目录：`docs/dissertation_15000/`（原 zip 仍在 `docs/dissertation_15000_latex_source.zip`，可作为回滚备份）

## 1. 已应用的修改

### 版面与编译

| # | 文件 | 修改 |
|---|---|---|
| 1 | `main.tex` | 删除 `\pagestyle{empty}` 与 `\let\ps@plain\ps@empty`，改用 `\pagestyle{plain}`；加 `\clubpenalty`/`\widowpenalty`/`\emergencystretch`，避免孤行与长串越界 |
| 2 | `front_matter.tex` | 三个 `\includepdf` 的 `\thispagestyle{empty}` 改为 `plain`，声明页也显示页码 |
| 3 | `chapter4_planning_guidance_control.tex` | 公式 (4.2) 拆成两行；公式 (4.1) 的逗号移入数学环境，删掉孤立逗号；`guidance/progress_projection.py` 改用 `\path` |
| 4 | `chapter5_evaluation_methodology.tex` | §5.2 场景坐标改为数学模式，消除 `z_max]` 丢失；边界/起点/终点同样改为数学 |
| 5 | `appendix_a_model_config.tex` | 末段改写并缩短，路径改用 `\path`，消除 p.85 孤行与 `.yaml` 裁切 |
| 6 | `chapter7_conclusion_future_work.tex` | 7.3.1 标题缩短为 "Diagnose the interruption and strengthen reproducibility" |
| 7 | `chapter4_planning_guidance_control.tex` | 正文中的 `\texttt` 代码式数学（投影、commit、LOS、误差、窗口、积分）改为数学模式，消除不可断行与越界 |

### 证据与数字一致性

| # | 位置 | 修改 |
|---|---|---|
| 8 | 摘要 / Ch1 / Ch6 / Ch7 / Q4 | 明确 U15/U20 的 0.898 m、0.892 m 低于 0.90 m 安全阈值，属于 safety failure，而不只是 tracking failure |
| 9 | Ch6 §6.4.1 | D 的裕度改为"全 18 条最差 0.54 m / 0.07 m / 0.069 m；F2 单独 0.73–0.76 m / 0.07–0.10 m" |
| 10 | Ch6 §6.1 | 加 Q1–Q4 与 RQ1–RQ3 的映射段；标题改为 "Four operational questions"；"external algorithm" 改为 "third-party planner or controller" |
| 11 | Ch6 §6.3 | 加一段 Python 54/54 的分组结果（来自 `artifacts/twin_axial_g12_matrix/python_20261110_01/matrix.json`：九组各 5 个 initial + P0 repeat 全通过） |
| 12 | Ch5 §5.7.4 | 定义 v10：east-only，$+0.0325\to-0.3146$ m/s，60–150 s onset，$z=0$；任务只覆盖 onset 起点 |
| 13 | Ch6 §6.8 | "唯一非平凡流是 F1" 改为 "唯一的逆流水平证据是 F1；F2 是垂直偏置" |
| 14 | Ch5 表 5.6 / 表 5.12 | 新增 N7 姿态包线（70° reference / 75° measured guard）；N1–N6 改为 N1–N7；阈值表加 70/75° 行 |
| 15 | 附录 B | 表号修正：B.4/B.5 属 D，B.6/B.7 属 joint，B.8 是 acceptance checks；来源表同步 |
| 16 | Ch4 表 4.6 | "Cascaded PID" 改为 "Allocated inner PID with rate feedback and restoring feedforward"；表 4.4 后加 pre-allocation 注 |
| 17 | Ch1 §1.4 | 加一句贡献定位："integration and evaluation, not a new planner, guidance law or controller" |
| 18 | 多处 | `Four route sources` → `Five`；`0.9 m` → `0.90 m`；`1.5 m` → `1.50 m`；`optimized` → `optimised`；"sibling arrival band" 改平实；"current handled in guidance" 改写；variable-step 因果改写；feedforward 句改为"本次未隔离其贡献" |

### 工具与文档

| # | 文件 | 修改 |
|---|---|---|
| 19 | `audit.py` | 缺 `../dissertation` 时打印 SKIP 而不是崩溃；新增 `KNOWN_ENVIRONMENT_EDITS`，逐条记录 12 处有意修改（表格/公式），其余改动仍会 FAIL |
| 20 | `README.md` | 字数改为 14,651、margin 349、Word 式约 14,939；页码说明；`pylatexenc` 依赖；audit 说明 |
| 21 | `chapter4` | 删除未使用的 §4.2.5 "A circular-fillet alternative"（约 95 词），为新增的澄清内容腾字数 |

## 2. 检查结果

- `python audit.py`：**7 项 PASS + 12 条 NOTE，exit 0**。12 条 NOTE 都是本记录列出的有意修改（另含 11 月版已有的两处表格数值修正）；其余环境仍与 unabridged 源一致。
- `python word_count.py`：**14,651 / 15,000**（Abstract 254；Ch1 1,193；Ch2 1,569；Ch3 1,940；Ch4 2,969；Ch5 2,712；Ch6 2,650；Ch7 1,364）。
- 静态检查：所有 `.tex` 的 `\begin`/`\end`、花括号、`$` 配对通过；`git diff --check` 只报 CRLF 文件的 CR 尾（仓库原有换行风格，非新增空格）。
- 未重新编译：本机没有 TeX，无法从源码生成新 PDF；旧 `main.pdf` 仍是 11 月 30 日版本，不能反映本次修改。

## 3. 还需要你处理

### 硬阻断

- **导师声明页签名/日期**（声明 PDF 第 2 页，PDF p.3）。这是提交前必须补的。
- **重新编译并核对**：`pdflatex main.tex` 跑两次（或 `latexmk -pdf main.tex`、Codex 桌面编译器），确认：
  - 页码从声明页 1 开始，目录/图目录/表目录页码与正文一致；
  - 公式 (4.1)/(4.2)、§5.2、附录 A 末页不再越界；
  - log 中没有新的 `Overfull \hbox`；
  - 表 5.6/5.12 新增行没有把表格挤出版心。

### 需要数据/重画图

- 表 6.6 的 "1496 of 1501" 与 74.85 s、`valid_states` 全通过之间的矛盾：需要核对原始记录，确认 1496 是 matched steps 还是 valid steps。
- C3 的 0.05/0.25/0.30 s 分别对应哪个 watchdog deadline：需要原始 deadline 配置。
- 图 5.1：S3 缺 y 轴标签；S2/S3 的 "Start" 与 "O1" 重叠；S2/S3 标题都叫 "alternating baffles"（S3 应叫 "steeper"）。
- 图 6.4：柱状图 y 轴从 0.75 起，柱子高度被截断；建议改 dot/lollipop 或从 0 起。
- 图 5.3：橙色实测线几乎与 x 轴重合，建议加局部放大或第二面板。
- 图 6.1 与表 6.2、附录 B.1 三重呈现同一组记录；表 5.3 与表 6.11 重复。删哪个由你定，会影响表号/篇幅。

### 需要补文献

- 文献综述缺 UWSim / UUV Simulator / Stonefish / HoloOcean / DAVE 等仿真器比较；这是"Simulator Development"题目最容易被问的地方。需要新增 4–6 条文献，正文 +300–400 词；目前字数余量 349（Word 式约 61），加之前要先删等量内容。
- NOAA 实测流仍未引用；`.bib` 里的 `noaa2024pm0101`、`noaa_coops_measure` 可以直接用。我没有替你加，因为需要确认 station/日期与 `v10` 的对应。
- 16 条未引用的 BibTeX 条目：至少 `gao2016depth`、`kim2018observer`、`kot2022review`、`zhao2020sim`、`tiboni2023dropo` 可以用在 LR/局限性；其余建议删除。

### 可选但建议

- 表 3.3 仍把 "Longitudinal reference" 与 "Python three-degree-of-freedom backend" 分成两行；可改为 "reference model / reference backend" 以消除"两套模型"的误读。
- 图/表在正文中的引用仍然偏少（7 张图未在正文点名）；建议逐张加 "as Figure X shows"。
- 参考文献 DOI 仍是等宽 `\url` 并在 "10." 后断行；可加 `\urlstyle{same}` 与 `\raggedright`。
- Table 4.4 的 baseline 8 N·m 仍大于分配器 7.5 N·m 上限；我在表后加了 "pre-allocation values" 的说明，但没有改数值（因为不确定原始配置是否故意如此）。

## 4. 回滚

原始 zip 未动：`docs/dissertation_15000_latex_source.zip`。如需回滚，解压覆盖即可；`git diff` 也能逐文件还原。
