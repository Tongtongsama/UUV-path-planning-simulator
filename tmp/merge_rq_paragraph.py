"""Merge the three RQ paragraphs in the speaker notes into one task-scenario paragraph.

Edits the user's rev2 file in place (falls back to rev3 if the file is locked).
Only paragraphs 44 (spoken CN), 47-51 (three RQ lines and blanks) and 53 (spoken EN)
are touched; everything else the user edited is preserved.
"""

from pathlib import Path

from docx import Document

SRC = Path("deliverables/UUV_Dissertation_Overview_Notes_CN_EN_20261204_rev2.docx")

CN = (
    "任务可以一句话定义：在已知静态地图上做点对点导航，载具是双推进器配置的欠驱动 UUV——只有推力与俯仰力矩，"
    "没有垂向输入；环境是预设水流，约束是执行器可达域与参数变化。所以它不是三个并列的问题，而是同一类任务在"
    "三重约束下的表现：这条链路能不能闭合、每个结论能不能被核查、以及它在哪里失效。仍然要补那句否定——"
    "这并不等于问它能否预测某条真实艇。"
)

EN = (
    "The task can be defined in one sentence: point-to-point navigation on a known static map with a "
    "two-thruster underactuated UUV — thrust and pitch moment only, no vertical input — under prescribed "
    "currents, an actuator envelope and parameter variation. It is not three parallel questions but one class "
    "of task seen under three constraints: can the chain close, can each claim be checked, and where does it "
    "fail. The negative clause still applies: none of this asks whether the simulator predicts an identified "
    "real vehicle."
)


def set_text(paragraph, text):
    """Replace text while keeping the first run's formatting."""
    runs = paragraph.runs
    if not runs:
        paragraph.add_run(text)
        return
    runs[0].text = text
    for run in runs[1:]:
        run._element.getparent().remove(run._element)


def main():
    doc = Document(SRC)
    paras = doc.paragraphs
    assert paras[44].text.startswith("三个问题分别对应"), paras[44].text[:40]
    assert "how can a synthetic" in paras[47].text.lower() or paras[47].text.startswith("如何对一种"), paras[47].text[:40]
    assert paras[53].text.startswith("Three questions"), paras[53].text[:40]

    set_text(paras[44], CN)
    set_text(paras[53], EN)

    # Remove the three separate RQ lines and the blank spacers between them.
    for idx in (47, 48, 49, 50, 51):
        para = doc.paragraphs[idx]
        para._element.getparent().remove(para._element)

    try:
        doc.save(SRC)
        print(f"saved {SRC}")
    except PermissionError:
        alt = SRC.with_name(SRC.stem.replace("_rev2", "_rev3") + SRC.suffix)
        doc.save(alt)
        print(f"locked; saved {alt}")


if __name__ == "__main__":
    main()
