# 《Simulator Development for UUV Path Planning with Obstacle Avoidance and Trajectory Tracking》审阅意见

**审阅对象**：`docs/dissertation_15000_latex_source.zip`（解压后 38 个文件；`docs/dissertation_15000/` 内另有同源 `main.pdf`，92 页，逐文件哈希与 zip 内 `.tex` 一致）

**审阅日期**：2026-12-07

**方法**：逐文件阅读 `.tex`、`.bib` 与脚本；用 PyMuPDF 逐页检查与源码同哈希的 `main.pdf`（本机未安装 TeX，未从源码重新编译）；运行 `word_count.py` 与 `audit.py`；把正文数字与附录 B 的逐条记录对照。

> 注：本报告记录的是审阅时的原始版本；其中 P0 项已在 2026-12-07 的修订中处理，修订清单见 [`dissertation_15000_revision_20261207.md`](dissertation_15000_revision_20261207.md)。

> 文件名简写：下文 `chapterN` 指 `chapterN_*.tex`，`appendix_a` / `appendix_b` 分别指 `appendix_a_model_config.tex` / `appendix_b_record_level_results.tex`；`p.xx` 指 `main.pdf` 的物理页码。

**总体结论**：研究内容与证据体系的基础很好，**但当前 PDF 不宜直接提交**。主要问题不在研究本身，而在三类"最后一公里"：① 版面有硬伤（无页码、公式/文字被裁切、孤行页）；② 若干数字与正文叙述不一致（Python 54/54 无表、U15/U20 已越安全线却未明说、D 的裕度数字对不上）；③ 结构上 RQ1–RQ3 与第 6 章 Q1–Q4 不对应，文献综述缺少"为什么用 LOTUSim、与现成 UUV 仿真器相比如何"的比较。建议用约 3 天做一轮集中修复，再提交。

---

## 最需要先做的 8 件事

1. **打印页码**，并让目录/图目录/表目录可定位（现在全文 0 个页码）。
2. 修 **公式 (4.2)** 的右侧越界与裁切（PDF p.37）。
3. 修 **§5.2 场景坐标行** 的越界（丢失 `z_max]`，PDF p.46）。
4. 修 **附录 A 末页孤行 + 路径裁切**（丢失 `.yaml`，PDF p.85）。
5. 删掉 **公式 (4.1) 后孤立的逗号**（PDF p.36）。
6. 把 **U15/U20 的 0.898/0.892 m** 明确写成"低于 0.90 m 安全阈值"。
7. 补一张 **Python 54/54** 的结果表，或改写摘要/结论的措辞。
8. 把 **Q1–Q4 与 RQ1–RQ3 的映射**说清楚，并补表 6.x 的 caption/label。

---

## 1. 总体评价

### 1.1 做得好的地方（建议保留）

- **验收体系非常扎实**：M1–M7 / C1–C3 / N1–N6 / R1–R2 都是"可失败"的规则，且写清了阈值来源，这是全文最强的部分。
- **S4 A/B/C 对比有真正的洞察**："几何更优 ≠ 闭环更优"，并用 guide 的 bend-speed 机制解释，论证克制，没有过度推广。
- **剂量（dose）与 "factor inactive" 分析**很成熟：把"标签上的电流"与"实际交付的电流"分开，是很多同类论文没有的。
- **学术诚信度高**：失败记录保留、分母分层、不把不同 tier 相加、不事后改阈值。
- **文字总体清楚**，术语一致，英式拼写基本统一。

### 1.2 主要风险

| 风险 | 性质 | 影响 |
|---|---|---|
| 无页码 + 公式/文字被裁切 | 版面 | 评审无法按目录翻阅；内容字面丢失 |
| Python 54/54 无结果表 | 证据 | 摘要的核心数字不可核验 |
| U15/U20 安全违规未明说 | 论证 | 最强的负面结果被低估，且与 N3 规则不一致 |
| Q1–Q4 与 RQ1–RQ3 错位 | 结构 | 读者需自行建立映射，RQ1 在结果章"消失" |
| 文献综述缺仿真器比较 | 内容 | 与题目 "Simulator Development" 不匹配 |
| 方法章承诺的评估未报告 | 完整性 | allocation-recovery、feedforward 等没有结果 |
| 过度防御的文风 | 可读性 | 像在与审稿人辩论，削弱贡献感 |

---

## 2. P0：提交前必须修（版面）

### 2.1 全文没有页码，目录无法使用

**位置**：`main.tex:17-20`

```latex
\pagestyle{empty}
\makeatletter
\let\ps@plain\ps@empty
\makeatother
```

**后果**：92 页没有一处页码；目录、图目录、表目录里的 1、9、24 等数字都无法在纸面上定位。目录写 "Abstract 9"，而 PDF 物理页是第 10 页（因为标题页不计数），读者按物理页翻会差一页。只要把页码印出来，这个差异就消失了；但当前完全没印。

**建议**：

```latex
% main.tex：删除 \pagestyle{empty} 和 \let\ps@plain\ps@empty
\pagestyle{plain}   % 或 fancyhdr：页脚居中页码
```

`front_matter.tex` 里三页 `\includepdf` 的 `pagecommand` 目前带 `\thispagestyle{empty}`，会继续压掉页码；若希望声明页也显示 1/2/3，把它改成 `\thispagestyle{plain}`。若按 NTU 常见格式，也可以 front matter 用 roman、正文用 arabic：

```latex
\begin{titlepage} ... \end{titlepage}
\pagenumbering{roman}
% 声明页、致谢、目录、摘要、图/表目录
\clearpage
\pagenumbering{arabic}
\input{chapter1_introduction}
```

### 2.2 公式 (4.2) 越界并被裁切

**位置**：`chapter4_planning_guidance_control.tex:99-103`（PDF p.37）

三个表达式用 `\qquad` 挤在一行，右端超出页面，`0 ≤ t ≤ 1` 被切掉（见下图）。

![公式 (4.2) 右侧越界](_review_dissertation_15000/evidence/eq4_2_overflow.png)

**建议**：拆成两行，并让最后一个逗号留在数学环境内。

```latex
\begin{equation}
\begin{aligned}
E &= B+\frac{d}{\|A-B\|}(A-B),\qquad
F  = B+\frac{d}{\|C-B\|}(C-B),\\
Q(t) &= (1-t)^2E+2(1-t)tB+t^2F,\qquad 0\le t\le 1.
\end{aligned}
\end{equation}
```

### 2.3 §5.2 场景坐标越界，丢失 `z_max]`

**位置**：`chapter5_evaluation_methodology.tex:30`（PDF p.46）

`\texttt{[9,10,$-$20,$-$8]}` 这类不可断行的串把行尾顶出页面，`z_max]` 直接消失，下一句从 "This progression..." 开始（见下图）。这是**内容丢失**，不是单纯的排版难看。

![§5.2 坐标行越界，z_max 丢失](_review_dissertation_15000/evidence/sec52_overflow.png)

**建议**：不要用 `\texttt` 包数学，改成可断行的数学或列表。

```latex
S1: $[9,10,-20,-8]$;\quad
S2: $[6,7,-20,-7]$ and $[13,14,-13,0]$;\quad
S3: $[6,7,-20,-5.5]$ and $[13,14,-14.5,0]$,
```
并把 "in metres as [x_min,x_max,z_min,z_max]" 改成 "in metres, as $(x_{\min},x_{\max},z_{\min},z_{\max})$"。

### 2.4 附录 A 末页孤行 + 路径裁切

**位置**：`appendix_a_model_config.tex:246`（PDF p.85）

整页只有一行，且 `config/vehicles/uuv_3dof_synthetic_v1` 被右缘裁掉，`.yaml` 丢失（见下图）。

![附录 A 末页孤行与路径裁切](_review_dissertation_15000/evidence/appendix_a_orphan.png)

**建议**：

- 用 `\path{config/vehicles/uuv_3dof_synthetic_v1.yaml}`，并允许在 `/` 处断行；或改写成 "the file `uuv_3dof_synthetic_v1.yaml` in the vehicle configuration directory"。
- 避免单行成页：可加 `\needspace{3\baselineskip}`，或把该句并入上一段、调整附录末尾的 `\clearpage`。

### 2.5 公式 (4.1) 后多一个逗号，单独成行

**位置**：`chapter4_planning_guidance_control.tex:89`

```latex
&+2\sum_i\max\{0,4-L_i\}+0.25N_{\mathrm{turn}}.
\end{aligned}\end{equation},
```

`\end{equation},` 把逗号留在数学环境外，PDF 上在公式下方左侧出现一个孤立逗号。删掉它，或把逗号放进最后一行（`...N_{\mathrm{turn}},$`），后接 "where ..."。

### 2.6 7.3.1 标题被断词且越界

**位置**：`chapter7_conclusion_future_work.tex:22`（PDF p.74）

"Diagnose the feedback interruption and strengthen reproducibil-ity" 被断成 `reproducibil-` + `ity`，且行尾越出右边界。建议缩短标题（"Diagnose the interruption and strengthen reproducibility"），并让 section 标题 `\raggedright`，避免两端对齐断词。

### 2.7 正文里的"代码式数学"不可断行、越界、难读

**位置**：第 4 章 §4.2.2/§4.3.1/§4.3.3，第 5 章 §5.2 等（PDF p.39/42）

如 `\texttt{s\_commit = min( max(s\_prev, s\_proj), ... )}`、`\texttt{0.45 L\_{i+1}}`、`\texttt{$\rho$ = 1.5 m}`。渲染结果是等宽字体 + 下划线 + 不规则空格，`L_i+1` 还会被读成 `L_i + 1`；长串不能换行，直接顶出页边（越界到 x≈555 pt，正文右边界约 524 pt）。

**建议**：

- 数学量全部改为数学模式：$s_{\mathrm{commit}}$、$s_{\mathrm{prev}}$、$L_{i+1}$、$\rho=1.5$ m。
- 代码标识符（`is_pose_valid` 等）只保留少量，集中到附录的 "Implementation identifiers" 表；正文用 "the point predicate / the segment predicate" 描述。
- 这是全文最影响"论文感"的一处，建议优先处理。

---

## 3. P0：数字与证据（会被答辩追问）

### 3.1 摘要与结论称 Python 54/54，但第 6 章没有这张表

`abstract.tex:6` 与 `chapter7:8` 都说 "The Python reference passed all 54 nominal records"，但第 6 章正文只给了 real backend 的 53/54（§6.3），表 6.2 是分组计数，附录 B.1 明确是 "real-backend records"。读者无法核验 Python 的 54/54。

**建议**：在 6.3 加一张 3×3 的 Python 通过表（或一句话 + 附录表），至少给出 45 个 distinct + 9 repeats 的分组计数；否则把摘要改为 "was run on all 54 records" 并说明结果表在何处。

### 3.2 U15/U20 已经越过 0.90 m 安全线，正文没有明说

表 6.9：U15 min clearance **0.898 m**，U20 **0.892 m**；N3 要求 ≥0.90 m（容差 1e-6）。按论文自己的规则，这两条是**安全违规**，不只是 "failed before arrival"。但摘要只说 "failed reference-model acceptance without recorded thrust saturation"，Q4 只说 "tracking and clearance result"。

**建议**：在 6.6、摘要、Q4、结论中明确写：

> U15 and U20 breached the 0.90 m swept-clearance criterion by 0.002 m and 0.008 m before arrival; these are safety failures, not only tracking failures.

这其实是全文最强的负面结果，应该正面写出来，而不是埋在表里。

### 3.3 D 的裕度数字与表中范围不一致

`chapter6:189`：clearances 1.441–1.656 m，但写 "margins ... 0.73–0.76 m of clearance"；1.441−0.90 = **0.541**，不是 0.73。RMS 0.131–0.278，margin 0.072–0.219，却写 "0.07–0.10"。

看起来 0.73–0.76 只对 F2 成立（F2 clearance 1.627–1.656），0.07–0.10 只对 F2 的 RMS 成立。**建议**改成"全 18 条的最差裕度"：clearance 0.54 m、RMS 0.07 m、max error 0.069 m；或明确写 "for the F2 cases, ..."。

### 3.4 C3 的判据与实测值对不上

表 5.5：C3 "Zero thrust no later than one integration step after the watchdog deadline"；B.3：0.05/0.25/0.30 s "after the last delivered command"。0.25/0.30 s 远大于一个 0.05 s 步长，读者无法判断是"deadline 之后一步"还是"最后指令之后 0.30 s"。

**建议**：给每个 case 列出 watchdog deadline 与响应时间两列；或把判据改成 "within one step of the deadline, and no later than 0.30 s after the last command"。

### 3.5 表 3.3 把同一套 Python 模型写成两层；表 4.6 写成 "Cascaded PID"

- 表 3.3 同时列 "Longitudinal reference (Python, independent implementation)" 与 "Python three-degree-of-freedom backend (Python, RK4)"；§5.1 说 Python backend 积分的正是 §3.3 的 reference equations，二者是模型与实现的关系，不是两套模型。建议合并为一行，或明确 "reference model" vs "reference backend"。
- 表 4.6 的 "Control | Cascaded PID with feedforward" 与 §4.4.1 矛盾：正式配置不用 outer loop，是 allocated inner PID。建议改为 "Allocated inner PID with rate feedback and restoring feedforward; G12 supplies the outer guidance"。

### 3.6 N1–N6 没有姿态包线，但验收清单用了 75°

第 3 章 requirement 3、§5.7.2 的 "75° actual guard"、§6.4.1 的 "actual pitch 72.4° vs 75°"、附录 B.3 的 `state_envelope` 都用了 75° 姿态限，但表 5.6 的 N1–N6 没有这一条，表 5.12 也没有列 75°。

**建议**：加 N7 "Attitude envelope: measured |pitch| ≤ 75°"（并说明与 70° reference 的关系），或在 N1/N6 中显式引用 §5.7.2 的 guard。

### 3.7 联合层 F2 与名义 F2 不是同一个因素

名义 F2 是 (0, +0.05) 向上；联合层 F2 是 v10 measured schedule。档案（`artifacts/current_comparison_20261119_01/README.md`）显示：v10 是 east-only，从 +0.0325 m/s 变到 −0.3146 m/s（后期为西向逆流），60–150 s onset，z=0；任务在 61 s 结束，正好落在 onset 的起点，因此剂量只有 0.7%。所以问题不是"顺流/逆流"，而是**时间窗错位**：后期确实是逆流，但从未在任务内发生。

**建议**：

- 在正文/图注写清 v10 的符号与 onset（本次修改已在 §5.7.4 加了一句）。
- 给联合层 F2 一个独立标签（如 C10 或 F2e），避免与名义 F2 混淆。
- 若要检验抑制能力，把 onset 前移到任务窗口内，或换一条在 0–61 s 内就有 0.05–0.10 m/s 的实测序列。

### 3.8 "唯一非平凡流是 F1" 与名义 F2 矛盾

`chapter6:426`："The only current evidence that exercises a non-trivial flow is the constant-current F1 case of the nominal matrix." 但名义 F2 也是 0.05 m/s 的恒定流，且 18 条记录都通过了。

**建议**：改为 "the only **adverse horizontal** current evidence is F1"，或 "F1 and F2 are the only constant non-zero flows"。

### 3.9 M6 的"独立性"站不住

M6 报 F1 7.52e-11 m、F2 9.03e-11 m（20 s），B.3 还有 3.4e-10 deg 的 pitch 差。对非线性 6-DOF 的两套"独立实现"，1e-10 m / 1e-10 deg 是同一段代码/同一条算术路径的量级；而且判据是 0.05 m，比实测松约 9 个数量级，这个检验没有区分度。

**建议**：

- 解释为什么这么小（是否共用系数生成器、同一 RK4、同一算术顺序）。
- 把 "independent check" 改为 "implementation/configuration consistency check"。
- 若要对得起 "independent" 二字，至少换一个积分器/步长，或做线性化/解析特例的对照，并把判据收紧到能区分"同实现"与"不同实现"的量级。

### 3.10 表 6.6 的 "1496 of 1501" 与 74.85 s、all-valid 检查矛盾

74.85/0.05 = 1497；若 1501 步中 1496 步 valid，则有 5 步 invalid，但该 run 通过了 `valid_states`（"Every transaction is marked valid"）。建议核对：是不是 1496 是"matched steps"而非 valid steps？在表头/脚注写清楚。

### 3.11 附录 B 的 B.5/B.6 编号错位

`appendix_b:4` 用 "B.5 and B.6" 指联合层（按节号读是对的），但按**表号**读，表 B.5 是 D 的 real pilots，表 B.6 才是 joint matrix，表 B.7 是 dose；`appendix_b:582` 的 provenance 表列名是 "Table"，却把 "B.5, B.6" 映射到 joint18，这就错位了。建议全部写成 "Table B.x" 并核对为 "B.6, B.7"。

### 3.12 表 4.4 的 baseline 8 N·m 超出分配器上限

分配器的可行域是 |X|+4|M| ≤ 30，纯力矩上限 7.5 N·m；baseline 的 wrench limit 写 8 N·m，永远不可达。虽然 baseline 不用于正式试验，但会让读者误解。建议改为 30 N / 7.5 N·m，或在表注说明 "baseline limits are pre-allocation and may be infeasible"。

---

## 4. P1：结构与论证（强烈建议）

### 4.1 RQ1–RQ3 与 Q1–Q4 不对应（最重要）

第 1 章有 RQ1（模型）、RQ2（集成）、RQ3（电流/参数）；第 6 章却用 Q1–Q4 组织：

- Q1 ≈ RQ2
- Q2（路径处理）不是 RQ
- Q3（失败定位）不是 RQ
- Q4 ≈ RQ3
- **RQ1 在 Q1–Q4 中没有对应位置**，尽管 §6.2 的 M1–M7 正是在回答 RQ1。

第 7 章又回到 RQ1–RQ3，读者需要自己建立映射。

**建议**：第 6 章开头加一张映射表：

| 研究问题 | 对应节 | 证据 |
|---|---|---|
| RQ1 | 6.2 M1–M7 | 表 6.1 |
| RQ2 | 6.3 名义矩阵 + 6.4 S4 | 表 6.2/6.4 |
| RQ3 | 6.6 边界 + 6.7 联合层 | 表 6.9/6.10 |
| 补充分析 S1 | 6.4 路径处理 | 表 6.4 |
| 补充分析 S2 | 6.5 失败定位 | 表 6.6 |

并把 Q1–Q4 改名为 S1–S4（supplementary questions），或直接按 RQ 重排。那张 "Four questions" 表还缺 caption/label，不在 List of Tables 中，也应补上。

### 4.2 文献综述缺"仿真器比较"

题目是 "Simulator Development"，但 §2.7 只有一段讲 LOTUSim/Gazebo/ROS；没有 UWSim、UUV Simulator、Stonefish、HoloOcean、DAVE 等同类平台的比较，也没有说明"为什么选 LOTUSim + xdyn 而不是别的"。

**建议**加 2–3 段 + 一张小表：

| 平台 | 水动力 | 海流 | 传感器 | ROS | 局限 |
|---|---|---|---|---|---|

并明确本文的差异化：可审计的验收链 + 预注册矩阵 + 剂量分析，而不是"又一个仿真器"。这会直接回答"你的 simulator development 贡献是什么"。

### 4.3 过度防御的文风

全文粗略统计 "does not" 约 38 次、"is not" 约 40 次、"cannot" 约 26 次、"not establish" 约 12 次。典型句：

- "Three readings of that table have to be resisted."
- "A reader who saw only '7 to 10' would conclude that the candidate is free."
- "A reader who trusted the labels would conclude..."
- "The honest statement is..."

这些句子像是在和审稿人辩论，而不是在陈述证据。**建议**改成中性表述：

- "Three cautions apply when reading Table 6.1."
- "The 7-to-10 change does not imply that the approach is cost-free; where both arms succeed it is slower."
- "The labels alone would suggest X; the recorded dose shows Y."

保留每章一次的 "limits" 段落，删掉段段免责。

### 4.4 表格/图冗余，56 张表偏多

- **表 5.3 与表 6.11 是同一张表**（同 4 行），一个在方法、一个在结果。保留一个。
- **图 6.1（热力图）与表 6.2、附录 B.1 三重呈现**同一 54 条记录。建议删图 6.1，保留表 6.2 + B.1。
- **图 5.2（三根电流箭头）与表 3.6 重复**。建议删图 5.2，把方向写进表 3.6 的 caption。
- 表 5.1（两个 backend 能 establish 什么）与 §5.1 正文重复，可压缩。

56 张表 / 92 页的密度更像技术报告；删 5–8 张表、2 张图，能显著提升"论文感"，也为文献综述腾出字数。

### 4.5 方法章承诺了、结果章没报告的评估

- §5.4 "The additional allocation-recovery case deliberately exercises saturation and back-calculation" —— **没有结果**。
- §5.7.3 "Four components are optional ... They are evaluated under one rule" —— 只报告了 terminal approach（7→10）；controlled startup、restoring feedforward、sampled terminal approach 都没有配对结果。
- §4.4.2 说 feedforward "its benefit can only be attributed by a comparison with the term disabled" —— **没有这个 comparison**。

**建议**：要么补三张小表（哪怕放在附录），要么把 §5.7.3 改成 "would be evaluated under the following rule"，并把 feedforward 句改成 "the term is included; its contribution was not isolated in this campaign"。

### 4.6 贡献表述与题目

题目是 "Simulator Development"，但 §1.4 的贡献更像"集成 + 评估"：没有新算法，仿真器基于 LOTUSim/xdyn/Gazebo。这不是问题，但需要把贡献说清楚：

- **工程贡献**：一条可审计、可复现、带预注册验收的 route→guidance→control→allocation→solver→observation 链；
- **经验贡献**：几何更优不一定闭环更优；剂量 ≠ 标签；单条失败可定位到 transport 而非 control。

建议在 §1.4 末尾加一段 "The contribution is therefore integration and evaluation, not a new planner or controller"，并考虑把题目改为 "Development and Evaluation of an Auditable UUV Simulation Testbed for ..."，让题目与内容一致。

### 4.7 其他逻辑点

- §4.2.1 "Four route sources exist" 但表 4.2 有 **5 行**（scene route + A/B/C/D）。改为 "Five"。
- §4.4.2 说 "the current is handled in the guidance stage"，但 §4.3.3 明确 `w_c` 只是 diagnostic，命令用的是 measured `w`；应改为 "current enters only through the measured state; there is no explicit current feedforward"。
- §3.3 "No variable-step integrator is used, because the sequence ... has to be uniform in time" 是因果倒置：变步长也可以按固定时刻采样。改为 "a fixed step keeps the control period and the record cadence identical"。
- §3.6 anti-windup 在 Ch3 说"用 applied force"，Ch4 又说"returns raw wrench"；三套机制（conditional integration、back-calculation、applied-force feedback）分散在两章，建议用一张小表汇总，避免读者以为互相矛盾。
- §6.5 "Q3 ... sibling arrival band" 是内部术语，改为 "the arrival range of the other S1/F1 records"。

---

## 5. P2：细节与润色

- **单位与数字**：`0.9 m` vs `0.90 m`（1 处 vs 6 处）、`1.5 m` vs `1.50 m`（7 vs 2）。阈值统一两位小数；正文数值与单位用 `\,` 或 `~` 绑定，避免 "0.90" 在页末、"m threshold" 在下一页（PDF p.62 就是这样断的）。
- **表格样式**：目前是 `\scriptsize` + 全网格 + 竖线，像电子表格；附录 B.8 又是无竖线的样式。建议统一 booktabs（`\toprule/\midrule/\bottomrule`），去掉竖线，正文字号 `\footnotesize`，表注放在表下。
- **图**：图 5.1 第三幅缺 y 轴标签，S2/S3 的 "Start" 与 "O1" 标签重叠，S2/S3 标题都叫 "alternating baffles"（S3 应叫 "steeper alternating baffles"）。图 6.4 的柱状图 y 轴从 0.75 起，柱子高度被截断，视觉上会夸大差异；建议改 dot/lollipop，或从 0 起，或直接画 "margin to 0.90 m"。图 6.2 下幅的 0.80 m 限值正好压在顶边框上，`ylim` 放到 0.85。图 5.3 的橙色"实测"线几乎与 x 轴重合，建议加一个局部放大或第二面板。
- **交叉引用**：全文只有 11 个唯一 `\ref`/`\eqref`，大量 `Table~3.1`、`\S{}3.6`、`Section~3.3` 是硬编码；**7 张图从未在正文中被引用**（图 3.1、5.1、5.2、5.3、5.4、6.1、6.4），多数表也没有被点名。建议全部加 `\label` 并用 `\ref`；每张图表在正文至少出现一次 "as Figure X shows"。
- **参考文献**：DOI 用等宽 `\url` 且会在 "10." 后断行（实际排成 "https://doi.org/10." 换行 "1109/TAC..."）。建议 `\urlstyle{same}`，并让参考文献 `\raggedright`，避免 DOI 难看地断开；同时核对 Buche et al. (2026) 的 IROS DOI/页码（该 DOI 形态与常见 IROS 编号不同）。
- **NOAA 数据**：正文只说 "samples from one NOAA station"，没有引用；`.bib` 里 `noaa2024pm0101`、`noaa_coops_measure` 两条都没用。建议在 §2.7/§5.7.4 加 `\citep{noaa2024pm0101,noaa_coops_measure}`，并给出 station ID、日期、采样率、处理方式。"v10" 也要定义（版本、时间基、为什么 150 s）。
- **未引用的 BibTeX 条目**：48 条里有 16 条未引用，包括 `gao2016depth`（垂直面深度控制）、`kim2018observer`（海流估计）、`kot2022review`（避障综述）、`zhao2020sim` / `tiboni2023dropo`（sim-to-real）、`do2009control`、`wang2004two`、`park2022three` 等。建议至少把前五条用在文献综述/局限性（深度控制、海流估计、避障、sim-to-real 都是目前 LR 的空白），其余删除，避免"书目比正文宽"的印象。若补引 `sahoo2019development`，需与 `sahoo2019advancements` 做 2019a/2019b 区分。
- **缩写/命名**：G12、S4、D、v10、F2、U10/15/20、D80/120、M1–M7、C1–C3、N1–N6、R1–R2 很多。建议加一页 Nomenclature / List of Abbreviations，或在第 3 章开头放一张 "Notation and labels" 表。这会显著降低阅读负担。
- **其他**：`optimized` 是美式，全文其余是英式（behaviour/localisation/modelling），统一为 `optimised`；em dash `---` 出现 36 次，偏多，可改逗号/括号；"1880 states"（M7）未解释；M2 "zero drift checks passed" 应给具体漂移值；M5/M6/R1 只报了部分指标（M6 只报 x，R1 只报 coverage），建议在附录 B.3 补全。
- **标题页**：建议加 "Supervisor: Prof. Su Rong"；NTU EEE 模板通常要求。声明 PDF 第 2 页（Supervisor Declaration，PDF p.3）目前无签名/日期，这是硬阻断；第 3 页（Authorship，PDF p.4）还留着 "Please select one of the following; *delete as appropriate" 的说明，提交前删掉。
- **致谢**：目前只有一句（"I thank my supervisor, Su Rong, for guidance..."），README 也标注待补；建议补充对实验室、同学、家人的致谢，并确认导师姓名/职称与声明页一致。
- **打包**：`audit.py` 依赖 `../dissertation`（zip 里没有），在 zip 内直接运行会 `AssertionError`；在项目目录运行则报 `FAIL: Chapter 4: changed table environment` 与 `FAIL: Chapter 5: changed table environment`。这两处修改本身是**正确**的（turn speed 0.10→0.12 与 Ch6/图 6.2 一致；C1/C2 30 s→32 s 也是对的），但 audit 的比较基准没更新。建议把基准改成 compact edition 自己的冻结清单，或在 README 注明"需要 `../dissertation` 才能跑 audit"，并记录这两处例外。README 说这个目录是 "self-contained"，与实际不符。
- **字数**：`word_count.py` 得 14,390；按"数字也算词"的 Word 式口径约 14,663，余量只有约 337。README 写 14,461，与当前源文件不符，请更新。若按计划加文献综述 300–400 词，需要先删掉等量的冗余（表 5.3、图 6.1、图 5.2、§4.2.5 circular fillet 等）。

---

## 6. 逐章速览

| 章 | 做得好 | 要改 |
|---|---|---|
| 1 | 问题、RQ、贡献清楚 | RQ 与 Ch6 的 Q 不对应；贡献表述偏"集成"；题目可再对齐 |
| 2 | 覆盖 dynamics/planning/guidance/V&V | 缺仿真器比较；NOAA 未引；防御性从句多；8 节略碎 |
| 3 | 模型推导完整、欠驱动解释好 | 表 3.3 两行 Python 重复；代码式表格；anti-windup 描述分散；"variable-step" 因果倒置 |
| 4 | 方法最完整，S4 设计好 | 代码式数学越界；公式 4.2 裁切；4.1 逗号；"four route sources" 实为 5；表 4.4 8 N·m |
| 5 | 验收体系是全文最强 | 表 5.3 与 6.11 重复；N 规则缺 75°；C3 判据不清；承诺的评估未报告 |
| 6 | S4 分析与 dose 分析有洞察 | Q/RQ 错位；Python 54/54 缺表；U15/U20 安全违规未明说；D 裕度数字错；"only F1" 错 |
| 7 | 结论克制、未来工作具体 | 7.3.1 标题断词越界；MPC 段落位置；部分结论重复 Ch6 |
| 附录 A | 6-DOF 参数完整 | 末页孤行/路径裁切；表 A.6 的 deg/rad 双列可简化 |
| 附录 B | 记录级证据非常扎实 | B.5/B.6 编号错位；表 B.1 字太小；provenance 表映射错 |

---

## 7. 可直接套用的修改片段

### 7.1 页码（main.tex）

```latex
\pagestyle{plain}
% 删除 \pagestyle{empty} 与 \let\ps@plain\ps@empty
```

### 7.2 公式 (4.2)

```latex
\begin{equation}
\begin{aligned}
E &= B+\frac{d}{\|A-B\|}(A-B),\qquad
F  = B+\frac{d}{\|C-B\|}(C-B),\\
Q(t) &= (1-t)^2E+2(1-t)tB+t^2F,\qquad 0\le t\le 1.
\end{aligned}
\end{equation}
```

### 7.3 数值与单位绑定

```latex
0.90\,m,\quad 1.50\,m,\quad 0.05\,m/s,\quad 75^\circ
```
不要写 `0.90 m`（普通空格），否则会像 p.62 那样在 "0.90" 与 "m threshold" 之间断页。

### 7.4 booktabs 表格骨架

```latex
\usepackage{booktabs}
...
\begin{table}[htbp]
\centering
\footnotesize
\caption{...}
\begin{tabularx}{\textwidth}{@{}lXr@{}}
\toprule
... \\
\midrule
... \\
\bottomrule
\end{tabularx}
\end{table}
```

### 7.5 图表引用

```latex
\begin{figure}
...
\caption{...}
\label{fig:ch5-scenes}
\end{figure}
...
as Figure~\ref{fig:ch5-scenes} shows, ...
```

---

## 8. 建议的修改顺序

**Day 1（版面）**：页码 → 公式 (4.2) → §5.2 坐标行 → 附录 A 末页 → 公式 (4.1) 逗号 → 7.3.1 标题 → 代码式数学。重新编译后检查 log 中的 `Overfull \hbox`，或临时加 `\overfullrule=2pt` 逐页看。

**Day 2（数字与一致性）**：Python 54/54 表 → U15/U20 措辞 → D 裕度 → C3 → 表 3.3/4.6 → N7 姿态规则 → 1496/1501 → 附录 B 编号 → 让 `audit.py` 通过或记录例外。

**Day 3（内容与润色）**：文献综述仿真器表 → NOAA/v10 引用 → RQ 映射 → 防御性文风 → 图 5.1/6.4/5.3 → README 字数与依赖 → 补导师签名 → 最终编译与通读。

---

## 9. 核查记录

以下为审阅时原始版本的核查；修订后的数字（14,651 词、audit 7 PASS + 12 NOTE）见修订清单。

- `word_count.py`：**14,390**（Abstract 245；Ch1 1,145；Ch2 1,569；Ch3 1,940；Ch4 2,973；Ch5 2,671；Ch6 2,507；Ch7 1,340）。
- `audit.py`：6 项 PASS + 2 项 FAIL（Ch4/Ch5 表格环境）；在 zip 内运行则 `AssertionError`（缺 `../dissertation`）。
- 编译结果：92 页；**无页码**；正文右边界约 524 pt，检测到 27 处 span 越界（分布于 13 页正文/附录 + 导入的声明 PDF 1 页），最远 x≈601 pt（p.46，页面宽 595 pt）。
- 图表与文献：10 图、56 张编号表（另有 1 张无编号表）、32 条参考文献、48 条 BibTeX（16 条未引用）。
- 主要越界页：23、36、37、38、39、42、43、46、67、68、71、74、85。

---

**一句话建议**：先把"能印出来、能翻得到、数字对得上"这三件事做完（Day 1–2），再补文献综述与文风（Day 3）。论文的骨架和证据是够的，主要缺的是一次彻底的"排版与一致性"收尾。
