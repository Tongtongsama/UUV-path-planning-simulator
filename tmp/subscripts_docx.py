"""Convert T_u / T_l style tokens into real subscripts in the speaker notes (in place).

Preserves every run's formatting and every other edit in the file.
"""

import re
from copy import deepcopy
from pathlib import Path

from docx import Document

SRC = Path("deliverables/UUV_Dissertation_Overview_Notes_CN_EN_20261204_rev2.docx")
PAT = re.compile(r"([A-Za-z\u03b1-\u03c9\u0391-\u03a9])_(\{[^}]+\}|[A-Za-z0-9\u03b1-\u03c9]+)")
SKIP = (".pptx", ".docx", "Dissertation_Overview")


def split_run(paragraph, run):
    text = run.text
    if "_" not in text or not PAT.search(text):
        return 0
    parts, last = [], 0
    for m in PAT.finditer(text):
        if m.start() > last:
            parts.append((text[last:m.start()], False))
        parts.append((m.group(1), False))
        parts.append((m.group(2).strip("{}"), True))
        last = m.end()
    if last < len(text):
        parts.append((text[last:], False))
    if len(parts) <= 1:
        return 0

    anchor = run._element
    made = 0
    for chunk, is_sub in parts:
        new_run = paragraph.add_run(chunk)
        if run._element.rPr is not None:
            new_run._element.insert(0, deepcopy(run._element.rPr))
        if is_sub:
            new_run.font.subscript = True
            made += 1
        anchor.addnext(new_run._element)
        anchor = new_run._element
    run._element.getparent().remove(run._element)
    return made


def main():
    doc = Document(SRC)
    converted = 0
    for para in doc.paragraphs:
        if any(tag in para.text for tag in SKIP):
            continue
        for run in list(para.runs):
            converted += split_run(para, run)
    for table in doc.tables:
        for row in table.rows:
            for cell in row.cells:
                for para in cell.paragraphs:
                    for run in list(para.runs):
                        converted += split_run(para, run)

    print(f"subscript runs created: {converted}")
    try:
        doc.save(SRC)
        print(f"saved {SRC}")
    except PermissionError:
        alt = SRC.with_name(SRC.stem.replace("_rev2", "_rev3") + SRC.suffix)
        doc.save(alt)
        print(f"locked; saved {alt}")


if __name__ == "__main__":
    main()
