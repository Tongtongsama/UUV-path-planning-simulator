"""Third pass: rebuild token-bearing paragraphs, removing the underscore and applying subscripts.

Works at paragraph level so tokens split across runs are handled, and keeps each
character's source run formatting.
"""

import re
from copy import deepcopy
from pathlib import Path

from docx import Document
from docx.oxml.ns import qn

SRC = Path("deliverables/UUV_Dissertation_Overview_Notes_CN_EN_20261204_rev2.docx")
PAT = re.compile(r"([A-Za-z\u03b1-\u03c9\u0391-\u03a9])_(\{[^}]+\}|[A-Za-z0-9\u03b1-\u03c9]+)")
SKIP = (".pptx", ".docx", "Dissertation_Overview")


def plan(text, owner):
    """Return [(chunk, is_sub, owner_index)] with separators removed."""
    out = []

    def emit(a, b, flag=False):
        i = a
        while i < b:
            j = i
            while j < b and owner[j] == owner[i]:
                j += 1
            out.append((text[i:j], flag, owner[i]))
            i = j

    pos = 0
    for m in PAT.finditer(text):
        emit(pos, m.start())
        emit(m.start(1), m.end(1))
        emit(m.start(2), m.end(2), True)
        pos = m.end()
    emit(pos, len(text))
    return out


def rebuild(paragraph):
    runs = paragraph.runs
    text = "".join(r.text for r in runs)
    if "_" not in text or not PAT.search(text):
        return 0
    if "{" in text or "}" in text:
        return 0

    owner = []
    for idx, run in enumerate(runs):
        owner.extend([idx] * len(run.text))

    pieces = plan(text, owner)

    body = paragraph._p
    first = runs[0]._element
    prev = first.getprevious()
    for run in runs:
        run._element.getparent().remove(run._element)

    made = 0
    merged = []
    for chunk, flag, idx in pieces:
        if not chunk:
            continue
        if merged and merged[-1][1] == flag and merged[-1][2] == idx:
            merged[-1][0] += chunk
        else:
            merged.append([chunk, flag, idx])

    for chunk, flag, idx in merged:
        new_run = paragraph.add_run(chunk)
        src = runs[idx]
        if src._element.rPr is not None:
            new_run._element.insert(0, deepcopy(src._element.rPr))
        if flag:
            new_run.font.subscript = True
            made += 1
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
    return made


def main():
    doc = Document(SRC)
    total = 0
    for para in doc.paragraphs:
        if any(tag in para.text for tag in SKIP):
            continue
        total += rebuild(para)
    print(f"runs subscripted: {total}")
    try:
        doc.save(SRC)
        print(f"saved {SRC}")
    except PermissionError:
        alt = SRC.with_name(SRC.stem.replace("_rev2", "_rev3") + SRC.suffix)
        doc.save(alt)
        print(f"locked; saved {alt}")


if __name__ == "__main__":
    main()
