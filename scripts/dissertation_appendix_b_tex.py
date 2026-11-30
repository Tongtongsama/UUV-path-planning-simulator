"""Render generated Appendix B Markdown as multipage portrait LaTeX tables."""
from pathlib import Path
import re

root=Path(__file__).resolve().parents[1]/"docs/dissertation"
src=(root/"appendix_b_record_level_results.md").read_text(encoding="utf-8").splitlines()

def plain(s):
    s=s.replace("&",r"\&").replace("%",r"\%").replace("#",r"\#").replace("_",r"\_")
    for a,b in [("×",r"$\times$"),("−","$-$"),("–","--"),("—","---"),
                ("≤",r"$\leq$"),("≥",r"$\geq$"),("±",r"$\pm$"),
                ("°",r"$^\circ$"),("Δ",r"$\Delta$")]:s=s.replace(a,b)
    return s

def inline(s):
    chunks=re.split(r"(`[^`]*`|\*\*[^*]+\*\*)",s)
    out=[]
    for c in chunks:
        if c.startswith("`") and c.endswith("`"):
            v=c[1:-1]
            out.append(r"\path{"+v+"}" if len(v)>24 or "/" in v else r"\texttt{"+plain(v)+"}")
        elif c.startswith("**") and c.endswith("**"):out.append(r"\textbf{"+inline(c[2:-2])+"}")
        else:out.append(plain(c))
    return "".join(out)

def split(row):return [x.strip() for x in row.strip().strip("|").split("|")]

formats={
  1:[.55,.65,.65,1.35,.7,1.15,1.15,.9,1.15],
  2:[1.2,1.7,1.7,1.55,1.7,1.7],
  3:[.6,3.4,.85,6.9],
  4:[1.35,1.0,1.15,1.15,.9,1.15,1.0],
  5:[1.65,.85,1.15,1.2,1.0,1.2],
  6:[1.65,1.1,1.2,1.05,.9,1.05,.8],
  7:[2.1,1.4,1.6,1.1,1.2],
  8:[4.2,7.0],
  9:[2.2,9.0],
}
captions={1:"Nominal matrix: individual real-backend records",2:"P0 repeatability by scene and current",
          3:"Implementation and control checks",4:"S4 D candidate: Python records",
          5:"S4 D candidate: external-solver pilots",6:"S4 joint tier: initial matrix records",
          7:"S4 joint tier: recorded factor dose",8:"Per-record acceptance checks",
          9:"Appendix table provenance"}

out=[r"\chapter{Record-level results}",r"\label{app:record-level-results}",""]
i=1;table_no=0
while i<len(src):
    s=src[i].strip()
    if not s:i+=1;continue
    if s.startswith("## "):
        title=re.sub(r"^B\.\d+\s+","",s[3:]);out.extend([r"\section{"+inline(title)+"}",""]);i+=1;continue
    if s.startswith("### "):
        title=re.sub(r"^B\.\d+\.\d+\s+","",s[4:]);out.extend([r"\subsection{"+inline(title)+"}",""]);i+=1;continue
    if s.startswith("|"):
        rows=[]
        while i<len(src) and src[i].lstrip().startswith("|"):
            row=split(src[i]);i+=1
            if not all(re.fullmatch(r":?-+:?",v) for v in row):rows.append(row)
        table_no+=1
        assert table_no in formats and all(len(r)==len(formats[table_no]) for r in rows),(table_no,[len(r) for r in rows])
        widths=formats[table_no]
        spec="@{}"+"".join(f"p{{{w}cm}}" for w in widths)+"@{}"
        fontsize=r"\tiny" if len(widths)>=7 else r"\scriptsize"
        out.extend([r"\begingroup",fontsize,r"\setlength{\tabcolsep}{2pt}",
                    r"\renewcommand{\arraystretch}{1.12}",r"\begin{longtable}{"+spec+"}",
                    r"\caption{"+captions[table_no]+r"}\label{tab:app-b-"+str(table_no)+r"}\\",
                    r"\hline"])
        header=" & ".join(inline(v) for v in rows[0])+r" \\"
        out.extend([header,r"\hline",r"\endfirsthead",r"\hline",header,r"\hline",r"\endhead"])
        for row in rows[1:]:out.extend([" & ".join(inline(v) for v in row)+r" \\",r"\hline"])
        out.extend([r"\end{longtable}",r"\endgroup",""]);continue
    paragraph=[s];i+=1
    while i<len(src) and src[i].strip() and not src[i].startswith(("## ","### ","|")):
        paragraph.append(src[i].strip());i+=1
    out.extend([inline(" ".join(paragraph)),""])

assert table_no==9
(root/"appendix_b_record_level_results.tex").write_text("\n".join(out)+"\n",encoding="utf-8")
print("Appendix B tables:",table_no)
