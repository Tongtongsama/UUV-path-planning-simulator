"""Repair the slide-3 block of the speaker notes after an index-shift during deletion.

Rebuilds paragraphs 44..52 (spoken CN, Script label, spoken EN, Numbers label, numbers line)
with the same formatting as the rest of the document, leaving the surrounding sections intact.
"""

from pathlib import Path

from docx import Document
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml.ns import qn
from docx.shared import Pt, RGBColor

SRC = Path("deliverables/UUV_Dissertation_Overview_Notes_CN_EN_20261204_rev2.docx")

NAVY = RGBColor(0x1F, 0x38, 0x64)
ACCENT = RGBColor(0x2E, 0x75, 0xB6)
GREY = RGBColor(0x40, 0x40, 0x40)
MUTED = RGBColor(0x6A, 0x6A, 0x6A)
CN = "Microsoft YaHei"
EN = "Calibri"

CN_TEXT = (
    "任务可以一句话定义：在已知静态地图上做点对点导航，载具是双推进器配置的欠驱动 UUV——只有推力与俯仰力矩，"
    "没有垂向输入；环境是预设水流，约束是执行器可达域与参数变化。所以它不是三个并列的问题，而是同一类任务在三重"
    "约束下的表现：这条链路能不能闭合、每个结论能不能被核查、以及它在哪里失效。仍然要补那句否定——这并不等于"
    "问它能否预测某条真实艇。"
)
EN_TEXT = (
    "The task can be defined in one sentence: point-to-point navigation on a known static map with a two-thruster "
    "underactuated UUV — thrust and pitch moment only, no vertical input — under prescribed currents, an actuator "
    "envelope and parameter variation. It is not three parallel questions but one class of task seen under three "
    "constraints: can the chain close, can each claim be checked, and where does it fail. The negative clause still "
    "applies: none of this asks whether the simulator predicts an identified real vehicle."
)
NUMBERS = "已知静态地图 · 双推进器欠驱动 · 预设水流 · 执行器可达域 · 参数变化"


def styled(paragraph, text, size, bold=False, italic=False, color=GREY, font=CN,
           space_before=0, space_after=4):
    p = paragraph
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    p.paragraph_format.space_before = Pt(space_before)
    p.paragraph_format.space_after = Pt(space_after)
    p.paragraph_format.line_spacing = 1.25
    run = p.add_run(text)
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = color
    run.font.name = font
    run._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), CN)
    return p


def main():
    doc = Document(SRC)
    paras = doc.paragraphs
    assert paras[43].text.strip() == "讲稿 · 中文", paras[43].text[:30]

    # Remove the damaged block: everything from the old CN paragraph up to (not incl.) 可能被问.
    start = 44
    end = next(i for i in range(44, 70) if paras[i].text.startswith("可能被问"))
    for i in range(end - 1, start - 1, -1):
        el = doc.paragraphs[i]._element
        el.getparent().remove(el)

    anchor = doc.paragraphs[start - 1]
    block = [
        ("cn", CN_TEXT),
        ("blank", ""),
        ("label", "Script · English"),
        ("en", EN_TEXT),
        ("blank", ""),
        ("label", "关键数字 · Numbers"),
        ("num", NUMBERS),
        ("blank", ""),
    ]
    for kind, text in block:
        p = doc.add_paragraph()
        anchor._p.addnext(p._p)
        anchor = p
        if kind == "blank":
            p.paragraph_format.space_after = Pt(0)
        elif kind == "label":
            styled(p, text, 9.5, bold=True, color=ACCENT, space_before=8, space_after=2)
        elif kind == "num":
            styled(p, text, 9.5, color=ACCENT, space_after=4)
        elif kind == "en":
            styled(p, text, 10, italic=True, color=MUTED, font=EN, space_after=4)
        else:
            styled(p, text, 10.5, color=GREY, space_after=4)

    try:
        doc.save(SRC)
        print(f"saved {SRC}")
    except PermissionError:
        alt = SRC.with_name(SRC.stem.replace("_rev2", "_rev3") + SRC.suffix)
        doc.save(alt)
        print(f"locked; saved {alt}")


if __name__ == "__main__":
    main()
