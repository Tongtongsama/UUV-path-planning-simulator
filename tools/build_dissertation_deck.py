"""Build the dissertation defence deck from the project's archived figures.

Run with the bundled Python:
    <deps>/python.exe tools/build_dissertation_deck.py

Output: deliverables/UUV_Dissertation_Defence_20261204.pptx
"""

from copy import deepcopy
from pathlib import Path

from PIL import Image
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Emu, Inches, Pt

import re

ROOT = Path(__file__).resolve().parents[1]
FIG = ROOT / "docs" / "dissertation" / "figures"
OUT = ROOT / "deliverables" / "UUV_Dissertation_Overview_20261204.pptx"

NAVY = RGBColor(0x1F, 0x38, 0x64)
ACCENT = RGBColor(0x2E, 0x75, 0xB6)
GREY = RGBColor(0x59, 0x59, 0x59)
LIGHT = RGBColor(0xF2, 0xF5, 0xFA)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)

W, H = Inches(13.333), Inches(7.5)


def new_deck():
    prs = Presentation()
    prs.slide_width = W
    prs.slide_height = H
    return prs


def blank(prs):
    return prs.slides.add_slide(prs.slide_layouts[6])


def textbox(slide, left, top, width, height, text, size, bold=False,
            color=GREY, align=PP_ALIGN.LEFT, anchor=MSO_ANCHOR.TOP, italic=False,
            line_spacing=1.1):
    box = slide.shapes.add_textbox(left, top, width, height)
    tf = box.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    tf.margin_left = 0
    tf.margin_right = 0
    tf.margin_top = 0
    tf.margin_bottom = 0
    p = tf.paragraphs[0]
    p.alignment = align
    p.line_spacing = line_spacing
    r = p.add_run()
    r.text = text
    r.font.size = Pt(size)
    r.font.bold = bold
    r.font.italic = italic
    r.font.color.rgb = color
    r.font.name = "Calibri"
    return box


def header(slide, title, kicker=None):
    textbox(slide, Inches(0.7), Inches(0.42), Inches(11.9), Inches(0.7), title, 27,
            bold=True, color=NAVY)
    if kicker:
        textbox(slide, Inches(0.7), Inches(1.05), Inches(11.9), Inches(0.35), kicker, 12,
                color=ACCENT, italic=True)
    line = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.7), Inches(1.45),
                                  Inches(11.95), Emu(12700))
    line.fill.solid()
    line.fill.fore_color.rgb = ACCENT
    line.line.fill.background()


def footer(slide, n):
    textbox(slide, Inches(0.7), Inches(7.02), Inches(8), Inches(0.28),
            "LIU Songyuan  ·  Nanyang Technological University  ·  2026", 9, color=GREY)
    textbox(slide, Inches(11.9), Inches(7.02), Inches(0.75), Inches(0.28), str(n), 9,
            color=GREY, align=PP_ALIGN.RIGHT)


def bullets(slide, items, left, top, width, size=15, space=10, color=GREY,
            height=None):
    """items: list of (level, text) or (level, text, bold)."""
    if height is None:
        height = min(Inches(4.6), Inches(7.05) - top)
    box = slide.shapes.add_textbox(left, top, width, height)
    tf = box.text_frame
    tf.word_wrap = True
    tf.margin_left = 0
    tf.margin_top = 0
    first = True
    for item in items:
        level, text = item[0], item[1]
        bold = item[2] if len(item) > 2 else False
        p = tf.paragraphs[0] if first else tf.add_paragraph()
        first = False
        p.space_after = Pt(space)
        p.line_spacing = 1.05
        p.level = 0
        run = p.add_run()
        run.text = ("\u2022  " if level == 0 else "\u2013  ") + text
        run.font.size = Pt(size if level == 0 else size - 2)
        run.font.bold = bold
        run.font.color.rgb = NAVY if bold else color
        run.font.name = "Calibri"
        if level:
            p.space_before = Pt(0)
    return box


def picture(slide, name, left, top, max_w, max_h):
    path = FIG / name
    with Image.open(path) as im:
        pw, ph = im.size
    scale = min(max_w / pw, max_h / ph)
    w, h = int(pw * scale), int(ph * scale)
    x = left + (max_w - w) // 2
    y = top + (max_h - h) // 2
    return slide.shapes.add_picture(str(path), x, y, w, h)


def table(slide, rows, left, top, width, height, col_widths=None, size=11,
          header_size=11):
    shape = slide.shapes.add_table(len(rows), len(rows[0]), left, top, width, height)
    tbl = shape.table
    if col_widths:
        total = sum(col_widths)
        for i, cw in enumerate(col_widths):
            tbl.columns[i].width = int(width * cw / total)
    for r, row in enumerate(rows):
        for c, val in enumerate(row):
            cell = tbl.cell(r, c)
            cell.text = ""
            cell.margin_left = Inches(0.08)
            cell.margin_right = Inches(0.06)
            cell.margin_top = Inches(0.03)
            cell.margin_bottom = Inches(0.03)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            p = cell.text_frame.paragraphs[0]
            p.alignment = PP_ALIGN.LEFT if c == 0 else PP_ALIGN.CENTER
            run = p.add_run()
            run.text = str(val)
            run.font.size = Pt(header_size if r == 0 else size)
            run.font.bold = r == 0
            run.font.color.rgb = WHITE if r == 0 else GREY
            run.font.name = "Calibri"
            cell.fill.solid()
            cell.fill.fore_color.rgb = NAVY if r == 0 else (
                LIGHT if r % 2 == 0 else WHITE)
    return shape


def block(slide, left, top, width, height, text, size=10, fill=LIGHT, color=NAVY,
          line=ACCENT):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, left, top, width, height)
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    shp.line.color.rgb = line
    shp.line.width = Pt(0.75)
    shp.adjustments[0] = 0.12
    tf = shp.text_frame
    tf.word_wrap = True
    tf.margin_left = Inches(0.05)
    tf.margin_right = Inches(0.05)
    tf.margin_top = Inches(0.02)
    tf.margin_bottom = Inches(0.02)
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = text
    r.font.size = Pt(size)
    r.font.bold = True
    r.font.color.rgb = color
    r.font.name = "Calibri"
    return shp


def arrow(slide, left, top, width=Inches(0.22), height=Inches(0.16)):
    shp = slide.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW, left, top, width, height)
    shp.fill.solid()
    shp.fill.fore_color.rgb = ACCENT
    shp.line.fill.background()


def notes(slide, text):
    slide.notes_slide.notes_text_frame.text = text


SUB = re.compile(r"([A-Za-z\u03b1-\u03c9\u0391-\u03a9])_(\{?[A-Za-z0-9\u03b1-\u03c9]+\}?)")


def _split_runs(paragraph):
    """Turn `T_u` style tokens into a base run plus a real subscript run."""
    for run in list(paragraph.runs):
        text = run.text
        if "_" not in text or not SUB.search(text):
            continue
        parts, last = [], 0
        for m in SUB.finditer(text):
            if m.start() > last:
                parts.append((text[last:m.start()], False))
            parts.append((m.group(1), False))
            parts.append((m.group(2).strip("{}"), True))
            last = m.end()
        if last < len(text):
            parts.append((text[last:], False))
        if len(parts) <= 1:
            continue
        anchor = run._r
        for chunk, is_sub in parts:
            new_r = deepcopy(run._r)
            ts = new_r.findall(qn("a:t"))
            if ts:
                ts[0].text = chunk
                for extra in ts[1:]:
                    new_r.remove(extra)
            if is_sub:
                rPr = new_r.find(qn("a:rPr"))
                if rPr is not None:
                    rPr.set("baseline", "-25000")
                    if rPr.get("sz"):
                        rPr.set("sz", str(int(int(rPr.get("sz")) * 0.7)))
            anchor.addnext(new_r)
            anchor = new_r
        run._r.getparent().remove(run._r)


def apply_subscripts(prs):
    for slide in prs.slides:
        for shape in slide.shapes:
            if shape.has_text_frame:
                for paragraph in shape.text_frame.paragraphs:
                    _split_runs(paragraph)
            elif shape.has_table:
                for row in shape.table.rows:
                    for cell in row.cells:
                        for paragraph in cell.text_frame.paragraphs:
                            _split_runs(paragraph)


# ---------------------------------------------------------------- slides ----

def s_title(prs):
    s = blank(prs)
    bg = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, 0, 0, W, H)
    bg.fill.solid()
    bg.fill.fore_color.rgb = NAVY
    bg.line.fill.background()

    textbox(s, Inches(0.9), Inches(1.55), Inches(11.5), Inches(0.4),
            "RESEARCH OVERVIEW  ·  PREPARED FOR DISCUSSION", 13, bold=True, color=ACCENT)
    textbox(s, Inches(0.9), Inches(2.0), Inches(11.5), Inches(1.9),
            "Underactuated UUV Navigation", 44, bold=True, color=WHITE,
            line_spacing=1.0)
    textbox(s, Inches(0.9), Inches(3.35), Inches(11.2), Inches(1.0),
            "Simulation, verification, and the limits of the evidence\nin the vertical plane",
            18, color=RGBColor(0xD6, 0xE0, 0xF0), line_spacing=1.15)

    rule = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.9), Inches(4.68),
                              Inches(1.6), Emu(25400))
    rule.fill.solid()
    rule.fill.fore_color.rgb = ACCENT
    rule.line.fill.background()

    textbox(s, Inches(0.9), Inches(4.95), Inches(11.2), Inches(0.4),
            "LIU SONGYUAN", 15, bold=True, color=WHITE)
    textbox(s, Inches(0.9), Inches(5.35), Inches(11.2), Inches(0.35),
            "MSc Computer Control & Automation   ·   Nanyang Technological University   ·   2026",
            11.5, color=RGBColor(0xB4, 0xC4, 0xDE))
    textbox(s, Inches(0.9), Inches(5.78), Inches(11.2), Inches(0.35),
            "Supervisor: Prof Su Rong      ·      Research Fellow: Dr Lu Yun",
            11, color=RGBColor(0x8F, 0xA6, 0xC8))

    notes(s, "This is a research introduction, not a defence. Open with one sentence on scope: an "
             "underactuated UUV in the vertical plane, closed loop, auditable evidence — and say what it is not: "
             "no real vehicle, no certification.")
    return s


def s_problem(prs, n):
    s = blank(prs)
    header(s, "Two thrusters, three degrees of freedom", "Why the vehicle, not the algorithm, sets the problem")
    bullets(s, [
        (0, "Two axial thrusters on a 0.25 m lever: surge force and pitch moment only.", True),
        (0, "No direct heave channel — Z is identically zero."),
        (1, "\u017c = u\u00b7sin \u03b8 \u2212 w\u00b7cos \u03b8   \u2192   depth is reachable only through pitch."),
        (0, "Consequences that shape every later result:", True),
        (1, "A path that looks better can execute worse."),
        (1, "Asking for moment costs thrust — the two share one 15 N budget."),
        (1, "Near zero speed the depth channel loses authority."),
    ], Inches(0.7), Inches(1.75), Inches(7.1), size=14, space=11)

    picture(s, "ch5_nominal_scenes.png", Inches(8.1), Inches(1.6), Inches(4.5), Inches(4.3))

    textbox(s, Inches(8.1), Inches(5.95), Inches(4.5), Inches(0.9),
            "Nominal scenes S1\u2013S3: one baffle, two alternating baffles, and a tighter double baffle.",
            10, color=GREY, italic=True)
    footer(s, n)
    notes(s, "Establish underactuation first. Everything later — the depth-to-pitch outer loop, "
             "the terminal fragility, the joint saturation — follows from Z being zero.")
    return s


def s_aim(prs, n):
    s = blank(prs)
    header(s, "Aim and research questions", "Three questions about specification, integration and operating limits")
    textbox(s, Inches(0.7), Inches(1.62), Inches(11.9), Inches(0.5),
            "Build and evaluate a UUV simulator for point-to-point navigation in known static scenes — "
            "and make every claim checkable.", 13, color=NAVY, italic=True)

    rows = [
        ["", "Question", "What it is really asking"],
        ["RQ1", "How can a synthetic two-thruster UUV be specified and checked, so that its longitudinal "
                "response and its lack of heave are explicit?",
         "Is the implementation the model I said it is?"],
        ["RQ2", "How can planning, guidance, control, allocation and dynamics be connected to execute a safe "
                "point-to-point task in known static scenes?",
         "Does the chain close, end to end?"],
        ["RQ3", "How do prescribed currents, actuator limits and parameter changes affect tracking, clearance "
                "and arrival?",
         "Where does it stop working?"],
    ]
    table(s, rows, Inches(0.7), Inches(2.25), Inches(11.9), Inches(2.4),
          col_widths=[0.7, 6.4, 3.8], size=10.5)
    textbox(s, Inches(0.7), Inches(5.55), Inches(11.9), Inches(1.1),
            "None of the three asks whether the simulator predicts an identified real vehicle. "
            "That boundary is stated in Chapter 1 and repeated wherever a result could be misread.",
            12, color=GREY, italic=True)
    footer(s, n)
    notes(s, "State the three RQs verbatim-ish, then the negative clause: not a vehicle-prediction claim. "
             "That clause is what keeps the rest defensible.")
    return s


def s_architecture(prs, n):
    s = blank(prs)
    header(s, "One chain, two backends", "The controller never sees a thruster; the planner never sees time")

    labels = ["Core\ndata types", "Environment\nscene, current", "Planner\nA*", "Trajectory\ntiming",
              "Guidance\nLOS", "Controller\nPID", "Allocation\nT_u, T_l", "Dynamics\nxdyn 6-DOF"]
    left0, top, w, gap = Inches(0.62), Inches(1.95), Inches(1.42), Inches(0.17)
    for i, lab in enumerate(labels):
        x = left0 + i * (w + gap) - (Inches(0.0) if i == 0 else 0)
        block(s, x, top, w, Inches(0.95), lab, size=9.5)
        if i < len(labels) - 1:
            arrow(s, x + w + Inches(0.01), top + Inches(0.4), Inches(0.14), Inches(0.14))

    back = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.62), Inches(3.35),
                              Inches(12.05), Inches(1.35))
    back.fill.solid()
    back.fill.fore_color.rgb = LIGHT
    back.line.color.rgb = ACCENT
    back.line.width = Pt(0.75)
    textbox(s, Inches(0.85), Inches(3.55), Inches(5.5), Inches(0.95),
            "Python reference backend\n3-DOF longitudinal model, RK4 at 0.05 s, all in one process",
            11.5, color=NAVY, line_spacing=1.15)
    textbox(s, Inches(6.7), Inches(3.55), Inches(5.7), Inches(0.95),
            "Real backend\nxdyn 6-DOF  +  ROS 2 + WebSocket gateway  +  Gazebo scene and pose write-back",
            11.5, color=NAVY, line_spacing=1.15)

    bullets(s, [
        (0, "Same controller, same guidance, same thresholds, same parameters in both backends.", True),
        (0, "Python screens; the real backend only runs cases that passed screening."),
        (0, "Controller emits generalised force, not thruster commands — so the two backends can share it."),
    ], Inches(0.7), Inches(4.95), Inches(11.9), size=13, space=9)

    footer(s, n)
    notes(s, "Two points: the layer boundary (controller emits force, allocation owns thrusters) and the "
             "screen-then-run relation between backends. The pairing evidence comes two slides later.")
    return s


def s_vehicle(prs, n):
    s = blank(prs)
    header(s, "Vehicle and actuation configuration", "Synthetic, reversible, and deliberately simple")

    rows = [
        ["Quantity", "Value"],
        ["Rigid-body inertia", "diag(20, 20, 20, 8, 8, 8)"],
        ["Added mass", "diag(5, 5, 8, 2, 2, 2)"],
        ["Linear damping", "diag(4, 6, 6, 3, 3, 3)"],
        ["Quadratic damping", "diag(1, 1.5, 1.5, 0.5, 0.5, 0.5)"],
        ["Restoring moment", "\u22126 sin(\u03c6), \u22126 sin(\u03b8) N\u00b7m"],
        ["Thrusters", "2 \u00d7 \u00b115 N, at z = \u00b10.25 m"],
    ]
    table(s, rows, Inches(0.7), Inches(1.72), Inches(5.5), Inches(3.1),
          col_widths=[2.2, 3.0], size=11)

    textbox(s, Inches(6.6), Inches(1.7), Inches(6.0), Inches(0.4),
            "Requested-to-delivered mapping", 13, bold=True, color=NAVY)
    for i, line in enumerate(["X = T_upper + T_lower", "M = 0.25 \u00b7 (T_lower \u2212 T_upper)",
                              "Z \u2261 0"]):
        textbox(s, Inches(6.6), Inches(2.12 + i * 0.42), Inches(6.0), Inches(0.4),
                line, 17, color=ACCENT if i < 2 else RGBColor(0xC0, 0x00, 0x00), bold=True)

    textbox(s, Inches(6.6), Inches(3.55), Inches(6.0), Inches(0.35),
            "Attainable wrench set:   |X| + 4|M| \u2264 30", 15, bold=True, color=NAVY)
    textbox(s, Inches(6.6), Inches(3.95), Inches(6.0), Inches(1.0),
            "A diamond, not a rectangle: every newton-metre of moment withdraws surge authority. "
            "The allocator scales both thrusters by one factor so the direction of the wrench is preserved.",
            11.5, color=GREY, line_spacing=1.15)

    textbox(s, Inches(0.7), Inches(5.1), Inches(11.9), Inches(1.5),
            "Parameters are synthetic and not identified. The policy is that they are never described as a "
            "REMUS-class vehicle or as measured values. The 6 N\u00b7m restoring coefficient is a lumped term, "
            "not a metacentric-height model.", 12, color=GREY, italic=True, line_spacing=1.2)
    footer(s, n)
    notes(s, "If asked why so simple: because a real actuator model would make the 54-case differences "
             "unattributable. Simplicity is the control on confounds, not a shortcut.")
    return s


def s_method(prs, n):
    s = blank(prs)
    header(s, "From map to motion", "Five stages, each with its own contract")

    stages = [
        ("A* on a 0.5 m grid\n8-connected, no corner cutting", "Route"),
        ("Safe shortcut\nfarthest visible point, every edge revalidated", "De-clutter"),
        ("Corner rounding\nB\u00e9zier, trim \u2264 40% of the adjacent edge", "Smooth"),
        ("Finite-segment LOS\nlookahead 2.3 m, monotonic progress", "Guide"),
        ("Cascaded PID\nsurge + pitch, conditional integration", "Control"),
    ]
    x0, y0, w, gap = Inches(0.62), Inches(1.95), Inches(2.28), Inches(0.22)
    for i, (body, tag) in enumerate(stages):
        x = x0 + i * (w + gap)
        block(s, x, y0, w, Inches(1.55), body, size=9.5)
        textbox(s, x, y0 + Inches(1.62), w, Inches(0.3), tag, 10, bold=True,
                color=ACCENT, align=PP_ALIGN.CENTER)
        if i < len(stages) - 1:
            arrow(s, x + w + Inches(0.02), y0 + Inches(0.68), Inches(0.17), Inches(0.16))

    bullets(s, [
        (0, "Every edge and every returned path is re-validated against continuous obstacle clearance.", True),
        (0, "The executed reference is the checked polyline — not an unchecked analytic curve."),
        (0, "Speed is planned by the guide, not by the trajectory generator: time parameterisation is constant "
            "speed, so the guide owns the slowdown."),
    ], Inches(0.7), Inches(4.2), Inches(11.9), size=13, space=9)
    footer(s, n)
    notes(s, "Emphasise the last bullet: it is the reason the S4 rounding result turned out as it did — "
             "changing geometry changes the speed plan.")
    return s


def s_evidence(prs, n):
    s = blank(prs)
    header(s, "A record must prove itself", "The distinctive part of the work is the acceptance design, not the algorithms")

    bullets(s, [
        (0, "54 records per backend:  3 scenes \u00d7 3 currents \u00d7 (5 initial states + 1 repeat).", True),
        (0, "A record is accepted only if 28 checks hold, including:"),
        (1, "state stream contiguous at 0.05 s; every command reproducible by replaying the allocator;"),
        (1, "Gazebo pose mirrors the solver within 0.01 m and 1\u00b0 for \u2265 95% of steps;"),
        (1, "last four applied commands are exactly zero; three processes exit cleanly; no native crash."),
        (0, "A gate refuses to launch unless release hash and three probes agree.", True),
        (0, "The 54 records are a census of a fixed design — no confidence interval, no p-value.", True),
    ], Inches(0.7), Inches(1.75), Inches(7.4), size=13.5, space=9)

    box = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(8.35), Inches(1.8),
                             Inches(4.3), Inches(3.5))
    box.fill.solid()
    box.fill.fore_color.rgb = LIGHT
    box.line.color.rgb = ACCENT
    box.line.width = Pt(0.75)
    textbox(s, Inches(8.6), Inches(2.0), Inches(3.8), Inches(0.4),
            "Why this matters", 12, bold=True, color=NAVY)
    textbox(s, Inches(8.6), Inches(2.42), Inches(3.8), Inches(2.7),
            "A mission that flies well but cannot prove its own transport is not a pass.\n\n"
            "The cost is visible: one record in fifty-four was lost to this layer.\n\n"
            "The benefit is that no record claims more than its files can prove.",
            11.5, color=GREY, line_spacing=1.2)
    footer(s, n)
    notes(s, "This is the slide to slow down on. Most simulators report a success rate; this one "
             "defines what counts as a result before running anything.")
    return s


def s_rq1(prs, n):
    s = blank(prs)
    header(s, "RQ1 — the implementation is the specification", "Every check compares the code to the stated model")

    rows = [
        ["Rule", "What it checks", "Result"],
        ["M1", "Allocation rank 2; heave input identically zero", "met"],
        ["M2", "Zero input, level, 30 s: no drift", "met"],
        ["M3", "Zero-state response: 0.08 m/s\u00b2 and 0.05 rad/s\u00b2", "met (0.4%, 0.8% finite-step)"],
        ["M4", "Energy does not increase after release", "met"],
        ["M5", "Step refinement 0.05 \u2192 0.025 s", "met (2.7e-10 m)"],
        ["M6", "Python\u2013xdyn pairing, 20 s open loop", "met (7.5e-11 m)"],
        ["M7", "Coordinate round-trip and time continuity", "met (4.5e-16)"],
    ]
    table(s, rows, Inches(0.7), Inches(1.7), Inches(7.6), Inches(3.4),
          col_widths=[0.8, 4.4, 2.4], size=10.5)

    textbox(s, Inches(8.7), Inches(1.75), Inches(3.9), Inches(0.4),
            "The load-bearing number", 13, bold=True, color=NAVY)
    textbox(s, Inches(8.7), Inches(2.15), Inches(3.9), Inches(1.0),
            "7.5 \u00d7 10\u207b\u00b9\u00b9 m", 30, bold=True, color=ACCENT)
    textbox(s, Inches(8.7), Inches(2.95), Inches(3.9), Inches(1.8),
            "Maximum position difference between the Python model and xdyn over a 20 s schedule. "
            "That is not agreement in the loose sense; it is the same equation, two implementations.",
            11.5, color=GREY, line_spacing=1.2)
    textbox(s, Inches(8.7), Inches(4.55), Inches(3.9), Inches(1.2),
            "This is what licenses using the Python matrix to screen the real one.",
            11.5, color=NAVY, italic=True, line_spacing=1.2)

    textbox(s, Inches(0.7), Inches(5.4), Inches(7.6), Inches(1.0),
            "C1\u2013C3 (speed step, pitch step, fault injection) and R1\u2013R2 (pose write-back, repetition) "
            "also passed; full rule-by-rule values are in Appendix B.3.",
            11, color=GREY, italic=True, line_spacing=1.15)
    footer(s, n)
    notes(s, "If asked about M3: it is a finite-step estimate, and the tolerance is set for that. "
             "If asked about M6: it is a pairing, not vehicle validation.")
    return s


def s_rq2_matrix(prs, n):
    s = blank(prs)
    header(s, "RQ2 — 53 of 54 records through the real backend", "44 of 45 distinct cases and 9 of 9 repetitions")

    picture(s, "ch6_nominal_matrix.png", Inches(0.55), Inches(1.62), Inches(7.4), Inches(4.9))

    bullets(s, [
        (0, "Every scene\u2013current group met its criterion: \u2265 4 of 5, P0 passing, no safety violation.", True),
        (0, "The 4/5 cell is S1/F1/P4 — analysed two slides later."),
        (0, "Worst clearance: 0.916 m at S3/F2, against 0.90 m."),
        (1, "A 0.016 m margin — narrower than the trajectory discretisation."),
        (0, "Python tier passed 54/54. The difference is one layer, not one algorithm."),
    ], Inches(8.15), Inches(1.8), Inches(4.5), size=12, space=9)
    footer(s, n)
    notes(s, "Do not say 54/54 without saying which tier. The gap between 54/54 and 53/54 is the "
             "transport layer — that is the whole point of the evidence design.")
    return s


def s_rq2_s4(prs, n):
    s = blank(prs)
    header(s, "A shorter, smoother path executed worse", "S4 ablation: geometry held fixed everywhere except the path")

    picture(s, "ch6_s4_guidance_comparison.png", Inches(0.5), Inches(1.6), Inches(7.1), Inches(4.95))

    rows = [
        ["", "A raw A*", "B shortcut", "C + rounding"],
        ["Length (m)", "18.49", "17.21", "17.07"],
        ["Max turn (\u00b0)", "45.0", "40.3", "1.4"],
        ["Arrival (s)", "132.90", "52.45", "59.10"],
        ["RMS (m)", "0.195", "0.084", "0.172"],
    ]
    table(s, rows, Inches(7.85), Inches(1.75), Inches(4.9), Inches(1.9),
          col_widths=[1.5, 1.2, 1.2, 1.3], size=10.5)

    bullets(s, [
        (0, "B is 6.9% shorter than A but arrives 60% sooner — turns, not distance, set the clock.", True),
        (0, "C is shorter and far smoother than B, yet 6.65 s slower and twice the RMS."),
        (0, "Mechanism: the guide plans speed from the bend ahead; rounding changes the bend."),
        (0, "Claim: path metrics are not proxies for closed-loop performance."),
    ], Inches(7.85), Inches(3.85), Inches(4.9), size=11.5, space=8)
    footer(s, n)
    notes(s, "One run per variant — say so. The mechanism is supported by the traces, not decomposed. "
             "Do not claim rounding is harmful in general.")
    return s


def s_rq2_failure(prs, n):
    s = blank(prs)
    header(s, "The one failure is a transport failure", "S1/F1/P4: safe and accurate, then the state stream stopped")

    picture(s, "ch6_s1f1p4_failure_reproduction.png", Inches(0.55), Inches(1.6), Inches(7.4), Inches(4.9))

    rows = [
        ["", "Original", "Reproduction"],
        ["Outcome", "failed", "passed"],
        ["Arrival (s)", "\u2014", "74.85"],
        ["Steps", "270", "1496"],
        ["Clearance (m)", "1.853", "1.629"],
        ["RMS (m)", "0.045", "0.242"],
    ]
    table(s, rows, Inches(8.15), Inches(1.75), Inches(4.4), Inches(2.3),
          col_widths=[1.4, 1.2, 1.4], size=10.5)

    bullets(s, [
        (0, "Safety, tracking, allocation and pose checks all passed at termination.", True),
        (0, "It failed on feedback staleness, then cleanup and shutdown."),
        (0, "The reproduction lands at 74.85 s \u2014 inside the sibling band 74.65\u201375.00 s."),
        (0, "So: not a marginal case, and not a diagnosed one either."),
    ], Inches(8.15), Inches(4.2), Inches(4.4), size=11, space=7)
    footer(s, n)
    notes(s, "Be precise: the initiating cause is unconfirmed. The reproduction weakens infeasibility; "
             "it does not explain the interruption, and it does not turn 53/54 into 54/54.")
    return s


def s_rq3(prs, n):
    s = blank(prs)
    header(s, "RQ3 — where the operating boundary is, and where it is not", "One boundary is real; one test never delivered its factor")

    picture(s, "ch6_boundary_python.png", Inches(0.5), Inches(1.6), Inches(6.3), Inches(4.4))

    bullets(s, [
        (0, "Strong current: 0.10 m/s arrived but breached RMS and max error; 0.15 and 0.20 m/s breached "
            "clearance before arrival.", True),
        (1, "Saturation fraction was zero in all three — not a thrust-authority failure."),
        (1, "The gate then refused to start the real backend: rejection, not failure."),
        (0, "Measured current: dosed at 0.7% of its nominal level.", True),
        (1, "The v10 schedule peaks after the mission ends."),
        (1, "So 45/45 is evidence about the chain, not about current robustness."),
    ], Inches(7.0), Inches(1.75), Inches(5.7), size=11.5, space=8)
    footer(s, n)
    notes(s, "This is the most self-critical slide, and the most valuable. A factor reported by label "
             "rather than by dose would have produced a false robustness claim.")
    return s


def s_limits(prs, n):
    s = blank(prs)
    header(s, "What the evidence cannot carry", "Stated before the conclusion, not after the questions")

    rows = [
        ["Threat", "How it shows up", "Residual risk"],
        ["Construct", "The measure is an acceptance verdict", "A pass is not operational value"],
        ["Internal", "Host load, shutdown race, wall-clock watchdog", "One record lost; cause open"],
        ["External", "3 scenes, 3 constant currents, one vehicle", "No population inference"],
        ["Statistical", "Census of a fixed design", "Cannot rank variants"],
        ["Parameter", "Synthetic, unidentified", "No real-vehicle statement"],
        ["Reproducibility", "Single host and toolchain", "Clean build not verified"],
    ]
    table(s, rows, Inches(0.7), Inches(1.75), Inches(11.9), Inches(3.2),
          col_widths=[1.8, 5.0, 4.2], size=11.5)

    textbox(s, Inches(0.7), Inches(5.3), Inches(11.9), Inches(1.3),
            "The transport watchdog is a concrete example: at the measured real-time factor of about 0.75, "
            "the 0.25 s staleness criterion is under four control steps. That is tight enough for a host stall "
            "to trip it — which is why the failure is reported as unconfirmed rather than diagnosed.",
            12, color=GREY, line_spacing=1.2)
    footer(s, n)
    notes(s, "Volunteering limits is the fastest way to be trusted. Do not wait to be asked.")
    return s


def s_conclusion(prs, n):
    s = blank(prs)
    header(s, "What the work establishes", "Three answers, each bounded by the record that produced it")

    items = [
        ("RQ1", "A two-thruster synthetic vehicle was specified, integrated and checked; the longitudinal "
                "reference and the 6-DOF solver agree to 1e-11 m under the tested schedules."),
        ("RQ2", "The chain closes: 53 of 54 records through the real backend, one recorded failure localised "
                "to transport, and a demonstration that path quality is not execution quality."),
        ("RQ3", "The operating boundary is a tracking and clearance limit without thrust saturation; and one "
                "prescribed current was dosed at 0.7% of nominal, so it supports no robustness claim."),
    ]
    y = 1.75
    for tag, text in items:
        chip = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(0.7), Inches(y),
                                  Inches(0.85), Inches(0.42))
        chip.fill.solid()
        chip.fill.fore_color.rgb = NAVY
        chip.line.fill.background()
        tf = chip.text_frame
        tf.margin_top = 0
        tf.margin_bottom = 0
        p = tf.paragraphs[0]
        p.alignment = PP_ALIGN.CENTER
        r = p.add_run()
        r.text = tag
        r.font.size = Pt(11)
        r.font.bold = True
        r.font.color.rgb = WHITE
        textbox(s, Inches(1.75), Inches(y + 0.02), Inches(10.8), Inches(1.0), text, 13,
                color=GREY, line_spacing=1.2)
        y += 1.28

    textbox(s, Inches(0.7), Inches(5.65), Inches(11.9), Inches(1.2),
            "None of the three is a claim about a real vehicle. On the next slide I would rather ask you "
            "three questions than summarise the work again.",
            12, color=NAVY, italic=True, line_spacing=1.2)
    footer(s, n)
    notes(s, "Close on the bounded claim, not on the count. The future-work order is deliberate: "
             "cheapest and most defensible first.")
    return s


def s_next(prs, n):
    s = blank(prs)
    header(s, "Where I would take it next", "Three directions, ordered by what is cheap and what is defensible")

    cards = [
        ("01", "Close the loop on trust",
         "Diagnose the interruption, make the staleness criterion defensible, and turn the record into a "
         "replication package. Cheap, and it removes the only unexplained failure in the campaign."),
        ("02", "Make the current a real factor",
         "Move the onset inside the mission window, then add an estimator so the controller works from an "
         "estimate rather than from ground truth. This is where simulation meets ocean data."),
        ("03", "Go where the couplings are",
         "Actuator dynamics, then three-dimensional motion, then field transfer. Each breaks an assumption "
         "this work depends on — which is what makes it research rather than more tuning."),
    ]
    y = 1.7
    for tag, title, body in cards:
        chip = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(0.7), Inches(y),
                                  Inches(0.72), Inches(0.52))
        chip.fill.solid()
        chip.fill.fore_color.rgb = NAVY
        chip.line.fill.background()
        tf = chip.text_frame
        tf.margin_top = 0
        tf.margin_bottom = 0
        p = tf.paragraphs[0]
        p.alignment = PP_ALIGN.CENTER
        r = p.add_run()
        r.text = tag
        r.font.size = Pt(13)
        r.font.bold = True
        r.font.color.rgb = WHITE

        textbox(s, Inches(1.65), Inches(y - 0.02), Inches(10.9), Inches(0.36), title, 15,
                bold=True, color=NAVY)
        textbox(s, Inches(1.65), Inches(y + 0.38), Inches(10.9), Inches(0.72), body, 11.5,
                color=GREY, line_spacing=1.15)
        y += 1.55

    textbox(s, Inches(0.7), Inches(6.35), Inches(11.9), Inches(0.5),
            "The first is weeks of work; the second is a paper; the third is a programme.",
            12, color=ACCENT, italic=True)
    footer(s, n)
    notes(s, "This is the slide a supervisor reads most closely. Say which one you would start with, and why "
             "it is the cheapest defensible step rather than the most interesting one.")
    return s


def s_discussion(prs):
    s = blank(prs)
    bg = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, 0, 0, W, H)
    bg.fill.solid()
    bg.fill.fore_color.rgb = NAVY
    bg.line.fill.background()

    textbox(s, Inches(0.95), Inches(0.85), Inches(11), Inches(0.8), "Discussion", 36, bold=True, color=WHITE)
    textbox(s, Inches(0.95), Inches(1.6), Inches(11), Inches(0.4),
            "Three things I would like to ask you", 14, color=RGBColor(0xD6, 0xE0, 0xF0))

    questions = [
        ("What does your group need most right now \u2014 estimation, control, or field operations?"),
        ("How do you weigh simulation verification against field trials for a first-year student?"),
        ("What would you expect me to have done before I touch a vehicle?"),
    ]
    y = 2.35
    for i, q in enumerate(questions, 1):
        textbox(s, Inches(0.95), Inches(y), Inches(0.5), Inches(0.4), f"{i}", 16,
                bold=True, color=ACCENT)
        textbox(s, Inches(1.55), Inches(y), Inches(10.4), Inches(0.7), q, 15,
                color=WHITE, line_spacing=1.15)
        y += 0.95

    line = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.95), Inches(5.35),
                              Inches(1.4), Emu(19050))
    line.fill.solid()
    line.fill.fore_color.rgb = ACCENT
    line.line.fill.background()

    textbox(s, Inches(0.95), Inches(5.6), Inches(11), Inches(0.4),
            "LIU SONGYUAN   ·   Nanyang Technological University", 12, bold=True, color=WHITE)
    textbox(s, Inches(0.95), Inches(6.0), Inches(11), Inches(0.4),
            "MSc Computer Control & Automation, 2026", 11, color=RGBColor(0xB4, 0xC4, 0xDE))
    notes(s, "End by asking, not by summarising. These three questions signal that you understand the "
             "difference between a simulation result and a field programme.")
    return s


def main():
    prs = new_deck()
    s_title(prs)
    s_problem(prs, 2)
    s_aim(prs, 3)
    s_architecture(prs, 4)
    s_vehicle(prs, 5)
    s_method(prs, 6)
    s_evidence(prs, 7)
    s_rq1(prs, 8)
    s_rq2_matrix(prs, 9)
    s_rq2_s4(prs, 10)
    s_rq2_failure(prs, 11)
    s_rq3(prs, 12)
    s_limits(prs, 13)
    s_conclusion(prs, 14)
    s_discussion(prs)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    apply_subscripts(prs)
    prs.save(OUT)
    print(f"saved {OUT.relative_to(ROOT)}  slides={len(prs.slides)}")


if __name__ == "__main__":
    main()
