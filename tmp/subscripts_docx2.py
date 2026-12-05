"""Second pass: rebuild paragraphs so tokens split across runs still get subscripts.

Keeps each character's source formatting and any subscript already applied.
"""

import re
from copy import deepcopy
from pathlib import Path

from docx import Document
from docx.oxml.ns import qn

SRC = Path("deliverables/UUV_Dissertation_Overview_Notes_CN_EN_20261204_rev2.docx")
PAT = re.compile(r"([A-Za-z\u03b1-\u03c9\u0391-\u03a9])_(\{[^}]+\}|[A-Za-z0-9\u03b1-\u03c9]+)")
SKIP = (".pptx", ".docx", "Dissertation_Overview")


def rebuild(paragraph):
    runs = paragraph.runs
    text = "".join(r.text for r in runs)
    if "_" not in text or not PAT.search(text):
        return 0
    if "{" in text or "}" in text:
        return 0

    owner, sub = [], []
    for idx, run in enumerate(runs):
        flag = bool(run.font.subscript)
        for _ in run.text:
            owner.append(idx)
            sub.append(flag)

    made = 0
    for m in PAT.finditer(text):
        for k in range(m.start(2), m.end(2)):
            if not sub[k]:
                sub[k] = True
                made += 1
    if not made:
        return 0

    body = paragraph._p
    first = runs[0]._element
    prev = first.getprevious()
    for run in runs:
        run._element.getparent().remove(run._element)

    i = 0
    while i < len(text):
        j = i
        while j < len(text) and owner[j] == owner[i] and sub[j] == sub[i]:
            j += 1
        new_run = paragraph.add_run(text[i:j])
        src = runs[owner[i]]
        if src._element.rPr is not None:
            new_run._element.insert(0, deepcopy(src._element.rPr))
        if sub[i]:
            new_run.font.subscript = True
        element = new_run._element
        if prev is not None:
            prev.addnext(element)
        else:
            ppr = body.find(qn("w:pPr"))
            if ppr is not None:
                ppr.addnext(element)
            else:
                body.insert(0, element)
        prev = element
        i = j
    return made


def main():
    doc = Document(SRC)
    total = 0
    for para in doc.paragraphs:
        if any(tag in para.text for tag in SKIP):
            continue
        total += rebuild(para)
    print(f"characters newly subscripted: {total}")
    try:
        doc.save(SRC)
        print(f"saved {SRC}")
    except PermissionError:
        alt = SRC.with_name(SRC.stem.replace("_rev2", "_rev3") + SRC.suffix)
        doc.save(alt)
        print(f"locked; saved {alt}")


if __name__ == "__main__":
    main()
