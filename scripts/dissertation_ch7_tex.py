"""Build Chapter 7 TeX from its reviewed Markdown source."""
import re
from pathlib import Path

root=Path(__file__).resolve().parents[1]/"docs/dissertation"
source=(root/"chapter7_conclusion_future_work.md").read_text(encoding="utf-8").splitlines()

def plain(s):
    s=s.replace("&",r"\&").replace("%",r"\%").replace("#",r"\#").replace("_",r"\_")
    for a,b in [("×",r"$\times$"),("−","$-$"),("–","--"),("—","---"),
                ("≤",r"$\leq$"),("≥",r"$\geq$"),("±",r"$\pm$"),
                ("°",r"$^\circ$"),("§",r"\S{}"),("→",r"$\rightarrow$")]:s=s.replace(a,b)
    return s

def inline(s):
    s=s.replace("A*","A_STAR_TOKEN")
    parts=re.split(r"(`[^`]*`|\*\*[^*]+\*\*|(?<!\*)\*[^*]+\*(?!\*))",s)
    out=[]
    for p in parts:
        if p.startswith("`") and p.endswith("`"):out.append(r"\texttt{"+plain(p[1:-1])+"}")
        elif p.startswith("**") and p.endswith("**"):out.append(r"\textbf{"+inline(p[2:-2])+"}")
        elif p.startswith("*") and p.endswith("*"):out.append(r"\emph{"+inline(p[1:-1])+"}")
        else:out.append(plain(p))
    return "".join(out).replace(r"A\_STAR\_TOKEN",r"A\textsuperscript{*}")

out=[r"\chapter{Conclusion and Future Work}",r"\label{chap:conclusion-future-work}",""]
i=1
while i<len(source):
    s=source[i].strip()
    if not s:i+=1;continue
    if s.startswith("## "):
        out.extend([r"\section{"+inline(re.sub(r"^7\.\d+\s+","",s[3:]))+"}",""]);i+=1;continue
    if s.startswith("### "):
        out.extend([r"\subsection{"+inline(re.sub(r"^7\.\d+\.\d+\s+","",s[4:]))+"}",""]);i+=1;continue
    paragraph=[s];i+=1
    while i<len(source) and source[i].strip() and not source[i].startswith(("## ","### ")):
        paragraph.append(source[i].strip());i+=1
    out.extend([inline(" ".join(paragraph)),""])
(root/"chapter7_conclusion_future_work.tex").write_text("\n".join(out)+"\n",encoding="utf-8")
