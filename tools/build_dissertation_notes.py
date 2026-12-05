"""Build the bilingual speaker notes that accompany the defence deck.

Run with the bundled Python:
    <deps>/python.exe tools/build_dissertation_notes.py

Output: deliverables/UUV_Dissertation_Speaker_Notes_CN_EN_20261204.docx
"""

from pathlib import Path

from docx import Document
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml.ns import qn
from docx.shared import Pt, RGBColor

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "deliverables" / "UUV_Dissertation_Overview_Notes_CN_EN_20261204.docx"

NAVY = RGBColor(0x1F, 0x38, 0x64)
ACCENT = RGBColor(0x2E, 0x75, 0xB6)
GREY = RGBColor(0x40, 0x40, 0x40)
MUTED = RGBColor(0x6A, 0x6A, 0x6A)

CN = "Microsoft YaHei"
EN = "Calibri"


def style_run(run, size, bold=False, italic=False, color=GREY, font=CN):
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = color
    run.font.name = font
    run._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), CN)


def para(doc, text, size=10.5, bold=False, italic=False, color=GREY,
         space_before=0, space_after=4, font=CN, align=WD_ALIGN_PARAGRAPH.JUSTIFY):
    p = doc.add_paragraph()
    p.alignment = align
    p.paragraph_format.space_before = Pt(space_before)
    p.paragraph_format.space_after = Pt(space_after)
    p.paragraph_format.line_spacing = 1.25
    style_run(p.add_run(text), size, bold, italic, color, font)
    return p


def label(doc, text, space_before=10):
    p = doc.add_paragraph()
    p.paragraph_format.space_before = Pt(space_before)
    p.paragraph_format.space_after = Pt(2)
    style_run(p.add_run(text), 9.5, True, False, ACCENT)
    return p


def cn_en(doc, cn_text, en_text, space_before=0):
    para(doc, cn_text, 10.5, color=GREY, space_before=space_before, space_after=3)
    para(doc, en_text, 10, italic=True, color=MUTED, font=EN, space_after=6)


def slide_heading(doc, num, title_en, title_cn):
    p = doc.add_paragraph()
    p.paragraph_format.space_before = Pt(16)
    p.paragraph_format.space_after = Pt(2)
    style_run(p.add_run(f"Slide {num}"), 9.5, True, False, ACCENT)
    p2 = doc.add_paragraph()
    p2.paragraph_format.space_after = Pt(6)
    style_run(p2.add_run(f"{title_en}  |  {title_cn}"), 14, True, False, NAVY)


def qa(doc, q, a_cn, a_en):
    para(doc, "Q  " + q, 10, bold=True, color=NAVY, space_before=4, space_after=2)
    para(doc, "A  " + a_cn, 10, color=GREY, space_after=2)
    para(doc, "    " + a_en, 9.5, italic=True, color=MUTED, font=EN, space_after=4)


def table(doc, rows, widths=None, size=9.5):
    t = doc.add_table(rows=len(rows), cols=len(rows[0]))
    t.style = "Light Grid Accent 1"
    for r, row in enumerate(rows):
        for c, val in enumerate(row):
            cell = t.cell(r, c)
            cell.text = ""
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(1)
            p.paragraph_format.space_before = Pt(1)
            run = p.add_run(str(val))
            style_run(run, size, bold=(r == 0), color=RGBColor(0xFF, 0xFF, 0xFF) if r == 0 else GREY)
    if widths:
        for i, w in enumerate(widths):
            for row in t.rows:
                row.cells[i].width = w
    doc.add_paragraph().paragraph_format.space_after = Pt(2)
    return t


SLIDES = [
    dict(n=1, en="Title", cn="开场与定位",
         cn_text="开场先自我介绍一句，再用一句话说清项目，最后把边界放出来。这是一次会面，不是考试，所以不要用“最后总结”的口吻，"
                 "而是“我做了什么、发现了什么、还想做什么”。边界那句要提前说：没有实艇、没有传感器、没有海况。",
         en_text="Introduce yourself in one sentence, the project in one sentence, then the boundary. This is a meeting, "
                 "not a defence: the shape is what I did, what I found, what I would do next. State the boundary early — "
                 "no real vehicle, no sensing, no sea state.",
         numbers=["纵向平面 / vertical plane", "闭环 / closed loop", "可审计 / auditable"],
         q="Is this simulation only?",
         a_cn="是。所有结果是仿真内的，参数是合成的，状态是真值，没有传感器、没有海况。这句话我后面还会重复。",
         a_en="Yes. Every result is in simulation: synthetic parameters, ground-truth state, no sensors, no sea state."),

    dict(n=2, en="Two thrusters, three degrees of freedom", cn="欠驱动的根源",
         cn_text="先立一个事实：两个推进器只能给推力和俯仰力矩，垂向输入恒为零。所以深度只能靠俯仰角换出来——"
                 "ż = u·sinθ − w·cosθ。后面所有现象都可以回溯到这一句：路径好看不代表跑得好、要力矩就得牺牲推力、"
                 "低速时深度通道失去权限。",
         en_text="Start from one structural fact: two thrusters give surge force and pitch moment, and the heave input "
                 "is identically zero. Depth is reachable only through pitch. Everything later follows from it — why a "
                 "better-looking path can execute worse, why asking for moment costs thrust, why the depth channel "
                 "loses authority at low speed.",
         numbers=["X = T_u + T_l", "M = 0.25(T_l − T_u)", "Z ≡ 0"],
         q="Why not simply add a vertical thruster?",
         a_cn="一句话带过，不在这一页展开：这是巡航型 AUV 的主流形态，不是更差的执行器；完整理由与边界见附录 E。",
         a_en="One line, then move on: this is the dominant cruise-type AUV form, not a worse actuator set; "
              "the full reasoning and its boundary are in Appendix E."),

    dict(n=3, en="Aim and research questions", cn="三个研究问题",
         cn_text="三个问题分别对应：实现是否等于规格、链路是否能闭合、边界在哪里。最后补一句关键的否定："
                 "没有任何一个问题在问“这个仿真器能不能预测某条真实艇”。先把这句话放出来，后面每个结论都不会被误读。",
         en_text="Three questions: is the implementation the specification, does the chain close, and where does it stop. "
                 "Then the negative clause that protects every later claim — none of them asks whether the simulator "
                 "predicts an identified real vehicle.",
         numbers=["RQ1 规格一致性", "RQ2 端到端闭合", "RQ3 运行边界"],
         q="Which question is the main contribution?",
         a_cn="RQ2 与 RQ3。RQ1 是前提，不做就不能谈后面两个。",
         a_en="RQ2 and RQ3. RQ1 is the precondition; without it the other two are unreadable."),

    dict(n=4, en="One chain, two backends", cn="架构：一条链，两套后端",
         cn_text="讲两点。第一是层边界：控制器只输出广义力，不知道推进器存在——这正是两套后端能共用同一个控制器的原因。"
                 "第二是两套后端的关系：Python 先筛，真实后端只跑筛过的；这不是省时间，是让失败可归因。",
         en_text="Two points. First, the layer boundary: the controller emits generalised force and never sees a thruster — "
                 "which is why both backends can share it. Second, the relation between backends: Python screens, the "
                 "real backend only runs what passed. That is about attribution, not about saving time.",
         numbers=["8 层 / 8 layers", "同一控制器 / same controller", "先筛后跑 / screen then run"],
         q="Why keep the Python backend at all?",
         a_cn="为了归因。如果一条案例在 Python 就失败，就不该把失败算到传输或求解器头上。",
         a_en="For attribution. A case that fails in the reference model cannot be blamed on transport or the solver."),

    dict(n=5, en="Vehicle and actuation configuration", cn="车辆与执行器配置",
         cn_text="参数照念会无聊，所以只强调一件事：这套配置故意简单。没有电机模型、没有转速-推力曲线、没有不对称。"
                 "代价是不真实，收益是 54 条矩阵里的差异可以被归因到控制器、几何或传输，而不是“电机今天状态不好”。"
                 "那个菱形约束也要点一下：|X| + 4|M| ≤ 30。",
         en_text="Do not read the parameter table. Make one point: the configuration is deliberately simple — no motor model, "
                 "no RPM-to-thrust curve, no asymmetry. The cost is realism; the benefit is that differences across the "
                 "54 cases can be attributed. And point at the diamond: |X| + 4|M| <= 30, so moment withdraws surge authority.",
         numbers=["20 kg, I = 8", "±15 N each", "0.25 m lever", "|X| + 4|M| ≤ 30"],
         q="Are these real vehicle parameters?",
         a_cn="不是。全部是合成值，从未表述为 REMUS 一类，也没有做辨识。",
         a_en="No. All synthetic, never described as a REMUS-class vehicle, and never identified."),

    dict(n=6, en="From map to motion", cn="从地图到运动：五个阶段",
         cn_text="每个阶段有自己的契约：A* 只保证几何连通、捷径要逐边重验、圆角要证明弧在弦的胶囊体内、制导给的是单调进度、"
                 "控制器只出广义力。最后一句要留个钩子：速度是制导决定的，不是轨迹生成器决定的——这直接导致下一页那个反直觉结果。",
         en_text="Each stage has its own contract: A* guarantees connectivity, the shortcut re-validates every edge, the "
                 "rounding proves the arc inside the chord capsule, the guide gives monotonic progress, the controller "
                 "gives force only. Plant the hook: the guide owns speed, not the trajectory generator.",
         numbers=["0.5 m grid, 8-connected", "lookahead 2.3 m", "0.05 s step"],
         q="Is the shortcut guaranteed optimal?",
         a_cn="不是。它是最远可见点的贪心，只在有限候选里比较，不声称全局最优。",
         a_en="No. It is a farthest-visible-point greedy rule, compared only within a finite candidate set."),

    dict(n=7, en="A record must prove itself", cn="验收设计：一条记录必须自证",
         cn_text="这是全场最该慢下来的一页。别人报成功率，我先定义什么算结果：28 项检查，包括状态流连续、指令能被分配器复算、"
                 "Gazebo 位姿与求解器在 1 cm 内对齐、最后四步推力为零、进程干净退出。一句话总结代价与收益：飞得好但证明不了自己的记录，不算通过。",
         en_text="Slow down here. Others report a success rate; this work defines what counts as a result first: 28 checks, "
                 "covering state continuity, allocator replay, pose mirroring within one centimetre, zero final thrust, "
                 "clean exits. A mission that flies well but cannot prove its own transport is not a pass.",
         numbers=["54 条 / 54 records", "28 项检查 / 28 checks", "普查非抽样 / census, not sample"],
         q="Isn't that too strict — you lost a record to it?",
         a_cn="是丢了一条。但换回来的是：没有任何一条记录声称了它文件证明不了的事。",
         a_en="It did cost one record. What it bought is that no record claims more than its files can prove."),

    dict(n=8, en="RQ1 — implementation is the specification", cn="RQ1：实现等于规格",
         cn_text="M1 到 M7 逐条过是浪费时间，只说两类：结构类（秩 2、升沉为零、坐标往返）和行为类（零输入不漂、撤力能量不增）。"
                 "然后把那个数字推出去：Python 与 xdyn 在 20 秒开环下末端差 7.5×10⁻¹¹ m——这不是“接近”，是同一个方程。"
                 "正是这个数字，才允许用 Python 去筛真实矩阵。",
         en_text="Do not walk through M1 to M7. Group them: structural checks and behavioural checks. Then push the one number: "
                 "7.5e-11 m maximum position difference between Python and xdyn over a 20 s open-loop schedule. That is not "
                 "close agreement; it is the same equation. It is what licenses screening.",
         numbers=["M1–M7 met", "7.5×10⁻¹¹ m pairing", "2.7×10⁻¹⁰ m step refinement"],
         q="M3 reports an acceleration — is that the solver's derivative?",
         a_cn="不是。那是 0.05 秒有限步的估计，1% 容差就是按这个设的。",
         a_en="No. It is a finite-step estimate at 0.05 s, and the 1% tolerance is set for exactly that."),

    dict(n=9, en="RQ2 — 53 of 54 records", cn="RQ2：54 条中 53 条通过",
         cn_text="先给分解：44/45 个不同工况，加 9/9 次重复。再说两个容易被忽略的点：每个组都满足组判据（≥4/5、P0 通过、无安全违规），"
                 "以及最紧的余量只有 0.016 m。最后提醒：Python 是 54/54，差的那一条不是算法差，是层数多了一层。",
         en_text="Give the decomposition first: 44 of 45 distinct cases plus 9 of 9 repeats. Then two subtleties: every group met "
                 "its criterion, and the tightest clearance margin is 0.016 m. Finally: Python passed 54/54, so the difference "
                 "is one layer, not one algorithm.",
         numbers=["53/54", "44/45 + 9/9", "S3/F2 余量 0.016 m"],
         q="So 53/54 means 98% reliability?",
         a_cn="不能这么说。54 条是固定设计的普查，不是从任务总体里抽样，没有抽样误差可估。",
         a_en="No. The 54 records are a census of a fixed design, not a sample; there is no sampling error to estimate."),

    dict(n=10, en="A shorter, smoother path executed worse", cn="更短更平滑的路径跑得更差",
         cn_text="S4 只改路径处理，其他全部冻结。A 到 B：长度只短 6.9%，到达快 60%——因为拐弯少了，制导不再一直踩在减速区间。"
                 "B 到 C：更短、最大转角从 40° 降到 1.4°，但慢了 6.65 秒、RMS 翻倍。机制是：速度按前方弯度规划，圆角改了弯度就改了速度。"
                 "结论要收窄：一次运行，不能说圆角有害，只能说几何指标不是闭环性能的代理。",
         en_text="S4 changes only path processing. A to B: 6.9% shorter, 60% sooner, because shortcutting removes turns and the "
                 "guide stops sitting in its slowdown band. B to C: shorter and far smoother, yet 6.65 s slower and twice the RMS — "
                 "the guide plans speed from the bend ahead, so rounding the corner changes the speed plan. One run per variant, "
                 "so do not claim rounding is harmful in general.",
         numbers=["A 18.49 → B 17.21 m", "B 52.45 s vs C 59.10 s", "RMS 0.084 → 0.172 m"],
         q="Could the slowdown be the controller's fault?",
         a_cn="不可能排除，因为只跑了一次。所以我说的是机制一致，不是因果分解。",
         a_en="It cannot be excluded with one run, which is why I say the mechanism is consistent, not decomposed."),

    dict(n=11, en="The one failure is a transport failure", cn="唯一失败发生在传输层",
         cn_text="按层过：模型层 270 步全部有效、包络正常；跟踪层净距 1.85 m、RMS 0.045 m、饱和为零——该失败的反而是通过的；"
                 "真正失败的是反馈停滞、清理失败、关停段错误。再给复现：74.85 秒到达，落在同组四条成功记录的 74.65–75.00 秒区间内。"
                 "所以它不是临界工况，但首因仍未确认。",
         en_text="Go layer by layer: all 270 steps valid and inside the envelope; clearance 1.85 m, RMS 0.045 m, zero saturation — "
                 "the layers that would indicate a control problem passed. What failed was feedback staleness, cleanup and a "
                 "shutdown-time crash. The reproduction reached the goal at 74.85 s, inside the sibling band of 74.65 to 75.00 s. "
                 "So it is not a marginal case, and it is still not a diagnosis.",
         numbers=["270 步 / 13.50 s", "1.853 m, RMS 0.045", "复现 74.85 s"],
         q="Did the reproduction replace the failure?",
         a_cn="没有。它是另一条记录，54 的分母不动，53/54 也不变。",
         a_en="No. It is a separate record; the denominator does not move, and 53/54 stands."),

    dict(n=12, en="RQ3 — boundary, and where it is not", cn="RQ3：边界在哪里，以及哪里不是边界",
         cn_text="两件事分开说。第一，强流三项：0.10 到达但 RMS 和最大误差超限，0.15 与 0.20 在到达前净距跌破 0.90；"
                 "三者的饱和比例都是零，所以不是推力不够，而是跟踪与净距边界；而且真实后端根本没启动，那是门禁拒绝，不是失败。"
                 "第二，实测流那一组：窗口内最大 3.5×10⁻⁴ m/s，只有名义值的 0.7%——因子没生效，所以 45/45 不能说成“对实测流鲁棒”。",
         en_text="Two separate things. First the strong current: 0.10 arrives but breaches RMS and max error; 0.15 and 0.20 breach "
                 "clearance before arrival; saturation is zero in all three, so it is a tracking and clearance limit, not an authority "
                 "limit — and the real backend never started, which is a gate rejection. Second the measured current: 3.5e-4 m/s in "
                 "the window, 0.7% of nominal, so the factor was not exercised and 45/45 supports no robustness claim.",
         numbers=["0.10 / 0.15 / 0.20 m/s", "饱和 0 / saturation 0", "剂量 0.7% / dose 0.7%"],
         q="Why run a test whose factor did not act?",
         a_cn="因为设计时看的是标签，报告时才发现剂量不够。这正是我把“剂量报告”写进方法章的原因。",
         a_en="Because the design trusted the label and the report recomputed the dose. That is why dose reporting became a rule in the methodology."),

    dict(n=13, en="What the evidence cannot carry", cn="证据承载不了什么",
         cn_text="主动交底，不要等人问。六类威胁里点两个：内部威胁是真的——它吃掉了我们一条记录，而且首因至今没有确认；"
                 "外部威胁是结构性的——三个场景、三种常流、一个模型，不能外推到任务总体。再补一句量化的自我批评：0.25 秒的判据在实时因子 0.75 下不到四个控制步。",
         en_text="Volunteer this. Two of the six matter most. The internal threat is real — it cost one record and the cause is "
                 "still unconfirmed. The external threat is structural — three scenes, three constant currents, one vehicle, so no "
                 "population inference. And the quantified self-criticism: at a real-time factor of 0.75, the 0.25 s criterion is "
                 "under four control steps.",
         numbers=["6 类威胁 / six threats", "0.25 s ≈ 3.8 步", "RTF ≈ 0.75"],
         q="If the watchdog is too tight, why keep it?",
         a_cn="因为它防的是真正的陈旧控制。改它是新修订的事，要整批重跑，不能回头改这条记录。",
         a_en="Because it prevents genuinely stale control. Changing it is a new revision with a full rerun, not a patch to this record."),

    dict(n=14, en="What this dissertation establishes", cn="本文确立了什么",
         cn_text="按 RQ 收口，每条都带边界：RQ1 实现与规格一致、配对到 1e-11；RQ2 链路闭合 53/54，一条失败定位到传输，"
                 "并证明路径质量不等于执行质量；RQ3 边界是跟踪与净距，不是推力，且一个因子剂量不足。最后给未来工作排序，按“最便宜且最站得住”排。",
         en_text="Close by RQ, each with its bound: RQ1 consistency to 1e-11; RQ2 the chain closes at 53/54 with one failure localised "
                 "to transport, and path quality shown distinct from execution quality; RQ3 the boundary is tracking and clearance "
                 "rather than authority, and one factor was under-dosed. Then order the future work by cheapest-and-most-defensible.",
         numbers=["RQ1 / RQ2 / RQ3", "未来工作 5 项 / 5 directions"],
         q="What would you do first with another six months?",
         a_cn="先查清那次中断并让看门狗可辩护，再把实测流的 onset 挪进任务窗口——两件都不改算法。",
         a_en="Diagnose the interruption and make the watchdog defensible, then move the current onset inside the mission window. Neither needs an algorithm change."),

    dict(n=15, en="Discussion", cn="讨论：我想请教的问题",
         cn_text="最后不总结，而是问对方三个问题：组里现在最缺什么、怎么权衡仿真验证与现场试验、以及第一年学生碰实艇之前应该具备什么。"
                 "这三问本身就在说明：我知道仿真结果和现场项目之间还有多远。",
         en_text="End by asking, not summarising: what the group needs most, how they weigh simulation verification against "
                 "field trials, and what a first-year student should have before touching a vehicle. The questions show you "
                 "understand the distance between a simulation result and a field programme.",
         numbers=["3 个问题 / three questions"],
         q="(把时间交给对方)",
         a_cn="记下他关心的方向，会后跟进邮件就写这个；不要当场承诺做不到的事。",
         a_en="Take notes; his answers are the material for your follow-up email. Do not promise what you cannot do."),
]

QA_BANK = [
    ("Why 3-DOF if you claim 6-DOF?",
     "真实后端是 xdyn 的 6-DOF；3-DOF 是同一套参数在纵向平面的参考投影，用来做独立校验。两套实现在 20 秒开环下差 7.5×10⁻¹¹ m。",
     "The real backend is xdyn 6-DOF. The 3-DOF model is a reference projection used for independent checks; the two agree to 7.5e-11 m over 20 s."),
    ("What is novel — A*, LOS and PID are standard.",
     "算法不是贡献。贡献是三件事：两套后端可归因、记录级验收、以及两个负面结果（几何更好但执行更差、因子剂量不足）。",
     "Not the algorithms. The contribution is attribution across two backends, record-level acceptance, and two negative results."),
    ("Can it go on a real vehicle?",
     "现在不能。缺状态估计、执行器动态、时延补偿、硬件接口和安全论证——四样都要单独做。",
     "Not yet. It lacks state estimation, actuator dynamics, delay compensation and a hardware interface, plus a safety argument."),
    ("Is 53/54 a reliability figure?",
     "不是。它是固定矩阵的普查，没有抽样误差，也没有置信区间；它只说明这套配置能完成这套设计。",
     "No. It is a census of a fixed design: no sampling error, no confidence interval, no statement beyond this matrix."),
    ("Why did S1/F1/P4 fail?",
     "首因未确认。可以确认的是失败层（反馈停滞、清理、关停），不是失败原因（主机卡顿还是传输缺陷）。",
     "The initiating cause is unconfirmed. The failing layer is confirmed: feedback staleness, cleanup, shutdown."),
    ("Why no external baseline or significance test?",
     "因为对照组是同一配置下的内部消融，不是算法竞赛；54 条是普查，做显著性检验没有意义。",
     "Because the comparisons are internal ablations under one configuration, and a census does not admit a significance test."),
    ("What is the weakest part of this work?",
     "三处：参数未辨识、无传感器与估计、以及一个未解释的传输中断。前两个是范围选择，第三个是必须查清的缺陷。",
     "Three: unidentified parameters, no sensing or estimation, and one unexplained transport interruption. "
     "The first two are scope choices; the third is a defect to close."),
    ("What would you want to work on in a PhD?",
     "把“可核查”的标准带到有传感器、有真实水流、有海况的问题上：先做流估计，再做执行器动态与三维，最后现场迁移。",
     "Take the same verification standard to problems with sensing, real current and sea state: estimation first, "
     "then actuator dynamics and 3-D, then field transfer."),
]

QUICK = [
    ["项目", "数值 / Value"],
    ["名义矩阵 / nominal matrix", "54 = 3 scenes × 3 currents × (5 + 1)"],
    ["真实后端 / real backend", "53 / 54（44 / 45 + 9 / 9）"],
    ["Python 后端", "54 / 54"],
    ["唯一失败 / the failure", "S1/F1/P4, 270 steps, 13.50 s"],
    ["失败记录净距 / clearance at abort", "1.853 m, RMS 0.045 m"],
    ["独立复现 / reproduction", "74.85 s（同组区间 74.65–75.00）"],
    ["最紧余量 / tightest margin", "S3/F2, 0.916 m vs 0.900 m → 0.016 m"],
    ["M6 配对 / pairing", "7.5 × 10⁻¹¹ m"],
    ["M5 步长 / refinement", "2.7 × 10⁻¹⁰ m"],
    ["S4 A / B / C 长度", "18.49 / 17.21 / 17.07 m"],
    ["S4 A / B / C 到达", "132.90 / 52.45 / 59.10 s"],
    ["S4 RMS B → C", "0.084 → 0.172 m"],
    ["强流边界 / boundary", "0.10 fail RMS; 0.15 & 0.20 fail clearance; saturation 0"],
    ["实测流剂量 / dose", "3.5 × 10⁻⁴ m/s = 0.7% of 0.05"],
    ["看门狗 / watchdog", "0.25 s ≈ 3.8 steps at RTF 0.75"],
    ["验收项 / checks per record", "28"],
]


def save_doc(doc, out):
    """Save, falling back to a revision copy when the target is open elsewhere."""
    try:
        doc.save(out)
        print(f"saved {out.relative_to(ROOT)}")
        return out
    except PermissionError:
        alt = out.with_name(out.stem + "_rev2" + out.suffix)
        doc.save(alt)
        print(f"target locked by another application; wrote {alt.relative_to(ROOT)}")
        return alt


def main():
    doc = Document()
    section = doc.sections[0]
    section.left_margin = section.right_margin = Pt(56)
    section.top_margin = section.bottom_margin = Pt(48)

    normal = doc.styles["Normal"]
    normal.font.name = EN
    normal.font.size = Pt(10.5)
    normal.element.rPr.rFonts.set(qn("w:eastAsia"), CN)

    para(doc, "UUV 研究介绍 · 讲稿与提示", 20, bold=True, color=NAVY, space_after=2,
         font=CN, align=WD_ALIGN_PARAGRAPH.LEFT)
    para(doc, "Introducing the Dissertation to a Prospective PhD Supervisor  |  中英对照", 11,
         color=ACCENT, space_after=10, align=WD_ALIGN_PARAGRAPH.LEFT)
    para(doc, "对应文件：UUV_Dissertation_Overview_20261204.pptx（15 页）  ·  LIU Songyuan  ·  NTU  ·  2026",
         9, italic=True, color=MUTED, space_after=2, align=WD_ALIGN_PARAGRAPH.LEFT)
    para(doc, "导师：Prof Su Rong   ·   日常联络：Dr Lu Yun (Research Fellow)",
         9, italic=True, color=MUTED, space_after=14, align=WD_ALIGN_PARAGRAPH.LEFT)

    label(doc, "怎么用这份稿子  /  HOW TO USE THIS DOCUMENT", space_before=0)
    para(doc, "这不是一份汇报稿。场景是你和一位潜在导师的会面：他先问“你做了什么”，然后决定要不要继续问下去。"
              "所以每一页的目标不是“讲完”，而是“给他一个可以追问的点”。中文段落是你要讲的内容，英文段落是可以直接念的版本；"
              "两者不是逐字互译，英文更短。每节末尾的提问只给一句答法，完整问答在附录 A。",
         10.5, space_after=6)
    para(doc, "This is not a defence script. The setting is a conversation with a prospective supervisor: he asks what "
              "you did and then decides whether to keep asking. Each slide exists to give him something worth asking "
              "about. The English paragraphs are speakable versions, shorter than the thesis prose.", 10,
         italic=True, color=MUTED, font=EN, space_after=12)

    label(doc, "开场 60 秒  /  OPENING, 60 SECONDS")
    para(doc, "您好，我是刘松源，南洋理工大学计算机控制与自动化硕士。我的论文做的是一条纵向平面内的欠驱动 UUV 导航闭环："
              "从规划、制导、控制，到外部 6-DOF 求解器与场景回写，重点是让每一步都可核查。我现在想把这套方法带到有传感器、"
              "有真实水流、有海况的问题上，所以特别想听听您组里现在最需要什么。",
         10.5, space_after=6)
    para(doc, "I am Songyuan Liu; I have just finished an MSc in Computer Control and Automation at NTU. My dissertation "
              "is a closed-loop navigation chain for an underactuated UUV in the vertical plane, with an emphasis on "
              "making every step checkable. I would like to take that method to problems with sensing, real current and "
              "sea state — so I am keen to hear what your group needs most.", 10, italic=True, color=MUTED,
         font=EN, space_after=12)

    label(doc, "90 秒版  /  THE 90-SECOND VERSION")
    para(doc, "我做的是一条纵向平面内的欠驱动 UUV 闭环：从规划、制导、控制，到外部 6-DOF 求解器、场景回写，再到可审计的记录。"
              "车辆只有两个推进器，没有垂向输入，所以深度只能靠俯仰换。算法本身是标准的，我的重点不在算法，而在让每条结论都能被检验："
              "一条记录必须证明自己的状态连续、指令可复算、位姿对齐、以及干净关停。结果是 54 条里通过 53 条，"
              "并且得到两个我认为最有用的负面结论：更平滑的路径执行更差；以及一组“实测流”实验里流其实没有生效。",
         10.5, space_after=6)
    para(doc, "I built an auditable closed loop for an underactuated UUV in the vertical plane: planning, guidance, control, "
              "an external 6-DOF solver, scene write-back, and a record that can be checked. The vehicle has two axial "
              "thrusters and no heave input, so depth is reachable only through pitch. The algorithms are standard; the work "
              "is in making each claim checkable — a record must prove its own state continuity, command replay, pose "
              "alignment and clean shutdown. That gave 53 of 54 records, and two negative results I consider the most useful: "
              "a smoother path that executed worse, and a measured-current test where the current was never actually applied.",
         10, italic=True, color=MUTED, font=EN, space_after=12)

    label(doc, "3 分钟版  /  THE 3-MINUTE VERSION")
    para(doc, "扩张顺序：① 欠驱动结构（Z ≡ 0，深度靠俯仰）；② 证据设计（28 项检查、门禁、普查非抽样）；"
              "③ 两个负面结果（S4 的 B 与 C；实测流剂量 0.7%）；④ 边界（合成参数、无传感器、无海况）。",
         10.5, space_after=4)
    para(doc, "Expand in this order: (1) the underactuated structure; (2) the acceptance design; (3) the two negative "
              "results; (4) the boundary of inference. Stop after (4) — do not offer future work unless asked.",
         10, italic=True, color=MUTED, font=EN, space_after=4)
    doc.add_page_break()

    for s in SLIDES:
        slide_heading(doc, s["n"], s["en"], s["cn"])
        label(doc, "讲稿 · 中文", space_before=2)
        para(doc, s["cn_text"], 10.5, space_after=6)
        label(doc, "Script · English", space_before=4)
        para(doc, s["en_text"], 10, italic=True, color=MUTED, font=EN, space_after=6)
        label(doc, "关键数字 · Numbers", space_before=4)
        para(doc, "   ·   ".join(s["numbers"]), 9.5, color=ACCENT, space_after=6)
        label(doc, "可能被问 · Likely question", space_before=4)
        qa(doc, s["q"], s["a_cn"], s["a_en"])

    doc.add_page_break()
    para(doc, "附录 A  问答银行", 15, bold=True, color=NAVY, space_after=2)
    para(doc, "Answer bank: the six questions most likely to arrive, each with a one-sentence answer in both languages.",
         9.5, italic=True, color=MUTED, font=EN, space_after=8)
    for i, (q, a_cn, a_en) in enumerate(QA_BANK, 1):
        para(doc, f"A{i}.  {q}", 10.5, bold=True, color=NAVY, space_before=6, space_after=2)
        para(doc, a_cn, 10, space_after=2)
        para(doc, a_en, 9.5, italic=True, color=MUTED, font=EN, space_after=4)

    para(doc, "附录 B  三个禁忌", 15, bold=True, color=NAVY, space_before=14, space_after=4)
    for cn_text, en_text in [
        ("不要说“54/54 通过”。那是 Python 层；真实层是 53/54。混一次，后面所有数字都会被怀疑。",
         "Never say 54/54 without naming the tier. The real backend is 53/54."),
        ("不要说 validated 或 verified the vehicle。用 verified the implementation against its specification。",
         "Say 'verified the implementation against its specification', not 'validated the vehicle'."),
        ("不要主动承诺下一步上真艇。缺感知、执行器动态与安全论证，承诺了会被追问细节。",
         "Do not promise sea trials next. State estimation, actuator dynamics and a safety argument are missing."),
    ]:
        para(doc, "✕  " + cn_text, 10.5, space_after=2)
        para(doc, "    " + en_text, 9.5, italic=True, color=MUTED, font=EN, space_after=6)

    para(doc, "附录 C  数字速查", 15, bold=True, color=NAVY, space_before=14, space_after=4)
    table(doc, QUICK, size=9)

    para(doc, "附录 D  会面时我想问的三个问题", 15, bold=True, color=NAVY, space_before=14, space_after=4)
    para(doc, "放在最后问，不要一开始就问。问完记下原话——跟进邮件里引用他的回答，比重复自己的项目更有用。",
         10, italic=True, color=MUTED, space_after=6)
    for i, (cn_q, en_q) in enumerate([
        ("您组里现在最缺哪一块：估计、控制，还是现场作业？",
         "What does your group need most right now — estimation, control, or field operations?"),
        ("您怎么权衡仿真验证和现场试验在第一年学生工作中的比重？",
         "How do you weigh simulation verification against field trials for a first-year student?"),
        ("在我真正碰实艇之前，您希望我已经具备什么？",
         "What would you expect me to have done before I touch a vehicle?"),
    ], 1):
        para(doc, f"D{i}.  {cn_q}", 10.5, bold=True, color=NAVY, space_before=4, space_after=2)
        para(doc, "      " + en_q, 9.5, italic=True, color=MUTED, font=EN, space_after=4)

    para(doc, "附录 E  为什么没有垂向推进器", 15, bold=True, color=NAVY, space_before=14, space_after=4)
    para(doc, "被问“为什么不用垂推”时用这一节。它不是“我们的执行器更差”，而是“这是巡航型 AUV 的主流形态”。",
         10, italic=True, color=MUTED, space_after=6)

    label(doc, "E.1 定位  /  Positioning", space_before=2)
    para(doc, "我们选的不是“更差的执行器”，而是“巡航型 AUV 的主流形态”：它用主推加俯仰完成定深，把续航、阻力、成本和现役"
              "机队的共性放在第一位；代价是低速与垂直流下能力弱，而本文做的正是把这套形态的能力边界量出来。",
         10.5, space_after=3)
    para(doc, "The vehicle is not a worse actuator set; it is the dominant form of a cruise-type AUV. It holds depth with "
              "pitch and forward speed, prioritising endurance, drag, cost and fleet commonality. The price is weak "
              "authority at low speed and in vertical current — and measuring that boundary is exactly what this work does.",
         10, italic=True, color=MUTED, font=EN, space_after=6)

    label(doc, "E.2 五条能站住的好处  /  Five defensible advantages")
    table(doc, [
        ["优势", "机制", "代价 / 边界"],
        ["续航与能耗",
         "定深靠“抬头/低头 + 前向速度”，垂向分量来自已经在工作的主推，不需要额外推力；垂推在巡航速度下要顶着来流"
         "产生垂向力，功耗与阻力都要另算",
         "低速或悬停时没有定深能力"],
        ["阻力、成本、结构",
         "少一台推进器、少一套驱动与开孔；艇体更接近鱼雷形，阻力小、密封点少、维护简单、单艇成本低",
         "没有垂向冗余，垂直方向能力天生弱"],
        ["载荷与容积",
         "没有垂推通道与桨，腾出的体积给电池、声呐、采样器",
         "—"],
        ["现役机队共性",
         "巡航型（鱼雷形）AUV 普遍没有垂推，靠俯仰定深；这里验证的规划—引导—控制链可直接迁移到现有平台，不需要新硬件",
         "只对这类平台成立"],
        ["容错与饱和的通用性",
         "任何一台推进器失效、或请求超出可行域时，载具都“临时变成欠驱动”；按欠驱动设计的方法会降级工作，"
         "按全驱动假设设计的方法会直接失稳",
         "这是“方法更一般”，不是“硬件更好”"],
    ], size=9)

    table(doc, [
        ["Advantage", "Mechanism", "Cost / boundary"],
        ["Endurance and energy",
         "Depth is held by pitch plus forward speed; the vertical component comes from the main thruster already running. "
         "A vertical thruster must fight the inflow at cruise speed, with its own power and drag",
         "No depth control at low speed or in hover"],
        ["Drag, cost, structure",
         "One fewer thruster, driver and hull penetration; a torpedo-like body gives lower drag, fewer seals, simpler "
         "maintenance, lower unit cost",
         "No vertical redundancy; the vertical axis is intrinsically weak"],
        ["Payload and volume",
         "No vertical duct or propeller; the freed volume goes to battery, sonar, sampler",
         "--"],
        ["Fleet commonality",
         "Cruise-type AUVs in service generally carry no vertical thruster and hold depth by pitch; the planning-guidance-"
         "control chain transfers without new hardware",
         "Holds only for this class of platform"],
        ["Fault tolerance and saturation",
         "If a thruster fails or the request leaves the feasible set, any vehicle becomes temporarily underactuated; a method "
         "designed for underactuation degrades, one assuming full actuation destabilises",
         "A more general method, not better hardware"],
    ], size=8.5)

    label(doc, "E.3 研究层面：欠驱动是更一般的情形  /  Underactuation is the general case")
    para(doc, "全驱动只是输入矩阵多一列的特例：欠驱动的方法加上一列就能覆盖它；反过来，假设全驱动的方法在丢推力或饱和时会崩。"
              "所以“先做欠驱动”不是妥协，而是方法上更稳的起点。",
         10.5, space_after=3)
    para(doc, "Full actuation is the special case of one more column in the input matrix: a method written for underactuation "
              "extends to it, while the converse fails once a thruster is lost or the request saturates. Starting from the "
              "underactuated case is therefore the more conservative choice, not a compromise.",
         10, italic=True, color=MUTED, font=EN, space_after=6)

    label(doc, "E.4 未来应用中这些优势如何体现  /  Where the advantages show up")
    for cn_text, en_text in [
        ("长航程测绘与环境监测：一次布放几十公里，续航与阻力优先，垂推的能耗与阻力是净损失。",
         "Long-endurance survey and monitoring: tens of kilometres per deployment, where endurance and drag dominate and "
         "vertical-thruster power is a net loss."),
        ("冰下与受限水域：外露推进器越少，缠绕与碰撞风险越低。",
         "Under ice and in confined water: fewer exposed thrusters means lower entanglement and collision risk."),
        ("集群与多艇：单艇成本与维护量直接决定规模，少一台推进器就是少一份成本与故障点。",
         "Swarms and multi-vehicle operations: unit cost and maintenance set the scale; one fewer thruster is one fewer "
         "cost item and failure point."),
        ("故障降级：丢一台推进器后仍能完成任务，对高价值任务比额定性能更重要。",
         "Graceful degradation: completing the mission after losing a thruster matters more than rated performance for "
         "high-value tasks."),
        ("从中小平台布放：体积更小、执行器更少，布放与回收更容易。",
         "Deployment from small platforms: smaller volume and fewer actuators make launch and recovery easier."),
    ]:
        para(doc, "·  " + cn_text, 10, space_after=2)
        para(doc, "   " + en_text, 9.5, italic=True, color=MUTED, font=EN, space_after=4)

    label(doc, "E.5 边界声明  /  What this argument is not")
    para(doc, "以上是设计取舍的论证，不是本文测得的结论。本文没有比较“有垂推”与“无垂推”两种构型，也没有测量垂推的功耗；"
              "本文提供的是这套形态的能力边界：53/54 的记录、强流三点的失败位置、以及实测流剂量 0.7% 这一条。"
              "如果被追问，要区分“这类平台为何这样设计”与“本文证明了它更好”——后者没有做。",
         10.5, space_after=3)
    para(doc, "The above is a design argument, not a measured result of this thesis. No configuration comparison was run and "
              "no vertical-thruster power was measured. What the thesis provides is the capability boundary of this "
              "configuration. If pressed, separate why such platforms are designed this way from a claim that this work "
              "proved them better — the latter was not tested.",
         10, italic=True, color=MUTED, font=EN, space_after=6)

    para(doc, "收尾句  /  Closing line", 12, bold=True, color=NAVY, space_before=8, space_after=2)
    para(doc, "这套工作的价值不是“比谁算得更好”，而是每一条结论——包括两条负面结论——都能追溯到文件。",
         10.5, space_after=2)
    para(doc, "The value is not that it computes better, but that every claim, including two negative ones, traces back to a file.",
         10, italic=True, color=MUTED, font=EN, space_after=4)

    OUT.parent.mkdir(parents=True, exist_ok=True)
    save_doc(doc, OUT)


if __name__ == "__main__":
    main()
