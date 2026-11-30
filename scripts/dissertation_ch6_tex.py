"""Convert the reviewed Chapter 6 Markdown source to a portrait LaTeX chapter.

The production note stays in Markdown. Run the table generator before this script.
"""
from __future__ import annotations
import re
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]/"docs/dissertation"
SRC=ROOT/"chapter6_results_and_discussion.md"
DST=ROOT/"chapter6_results_and_discussion.tex"
lines=SRC.read_text(encoding="utf-8").splitlines()
cut=next((i for i,s in enumerate(lines) if s.startswith("## Figure and table sources")),len(lines))
lines=lines[:cut]

def plain(s):
    s=s.replace("&",r"\&").replace("%",r"\%").replace("#",r"\#").replace("_",r"\_")
    subs=[("×",r"$\times$"),("−","$-$"),("–","--"),("—","---"),
          ("≤",r"$\leq$"),("≥",r"$\geq$"),("±",r"$\pm$"),
          ("°",r"$^\circ$"),("Δ",r"$\Delta$"),("→",r"$\rightarrow$"),
          ("§",r"\S{}"),("·",r"$\cdot$")]
    for a,b in subs:s=s.replace(a,b)
    return s

def inline(s):
    parts=re.split(r"(`[^`]*`|\*\*[^*]+\*\*|(?<!\*)\*[^*]+\*(?!\*))",s)
    out=[]
    for p in parts:
        if p.startswith("`") and p.endswith("`"):out.append(r"\texttt{"+plain(p[1:-1])+"}")
        elif p.startswith("**") and p.endswith("**"):out.append(r"\textbf{"+inline(p[2:-2])+"}")
        elif p.startswith("*") and p.endswith("*"):out.append(r"\emph{"+inline(p[1:-1])+"}")
        else:out.append(plain(p))
    return "".join(out)

def split_row(row):
    s=row.strip().strip("|");result=[];buf=[];tick=False;esc=False
    for c in s:
        if c=="`":tick=not tick
        if c=="|" and not tick and not esc:
            result.append("".join(buf).strip());buf=[]
        else:buf.append(c)
        esc=(c=="\\" and not esc)
    result.append("".join(buf).strip())
    return result

def add_table(out,caption,number,rows):
    cols=len(rows[0]);assert all(len(r)==cols for r in rows),(number,[len(r) for r in rows])
    fmt="|"+"|".join([r">{\raggedright\arraybackslash}X"]*cols)+"|"
    out.extend([r"\begin{table}[htbp]",r"\centering",r"\scriptsize",
                r"\caption{"+inline(caption.rstrip("."))+"}",
                r"\label{tab:ch6-"+str(number)+"}",
                r"\begin{tabularx}{\textwidth}{"+fmt+"}",r"\hline"])
    for row in rows:
        out.extend([" & ".join(inline(c) for c in row)+" \\\\",r"\hline"])
    out.extend([r"\end{tabularx}",r"\end{table}",""])

FIGS={1:"ch6_nominal_matrix",2:"ch6_s4_guidance_comparison",
      3:"ch6_s1f1p4_failure_reproduction",4:"ch6_boundary_python"}

out=[r"\chapter{Results and Discussion}",r"\label{chap:results-discussion}",""]
i=1
while i<len(lines):
    s=lines[i].strip()
    if not s:i+=1;continue
    if s.startswith("## "):
        title=re.sub(r"^6\.\d+\s+","",s[3:]);out.extend([r"\section{"+inline(title)+"}",""]);i+=1;continue
    if s.startswith("### "):
        title=re.sub(r"^6\.\d+\.\d+\s+","",s[4:]);out.extend([r"\subsection{"+inline(title)+"}",""]);i+=1;continue
    fig=re.match(r"^\*\*Figure 6\.(\d+)\.\*\*\s*(.+)$",s)
    if fig:
        n=int(fig.group(1));assert n in FIGS
        out.extend([r"\begin{figure}[htbp]",r"\centering",
                    r"\includegraphics[width=\textwidth]{figures/"+FIGS[n]+".pdf}",
                    r"\caption{"+inline(fig.group(2).rstrip("."))+"}",
                    r"\label{fig:ch6-"+str(n)+"}",r"\end{figure}",""])
        i+=1;continue
    cap=re.match(r"^\*\*Table 6\.(\d+)\.\*\*\s*(.+)$",s)
    if cap:
        n=int(cap.group(1));i+=1
        while i<len(lines) and not lines[i].strip():i+=1
        if n==8:
            # One numbered table, two compact panels.
            out.extend([r"\begin{table}[htbp]",r"\centering",r"\scriptsize",
                        r"\caption{"+inline(cap.group(2).rstrip("."))+"}",
                        r"\label{tab:ch6-8}"])
            for part in ("(a)","(b)"):
                assert lines[i].strip()==f"**{part}**";i+=1
                while i<len(lines) and not lines[i].strip():i+=1
                rows=[]
                while i<len(lines) and lines[i].lstrip().startswith("|"):
                    row=split_row(lines[i]);i+=1
                    if not all(re.fullmatch(r":?-+:?",x) for x in row):rows.append(row)
                fmt="|"+"|".join([r">{\raggedright\arraybackslash}X"]*len(rows[0]))+"|"
                out.extend([r"\textbf{"+part+r"}\par\smallskip",r"\begin{tabularx}{\textwidth}{"+fmt+"}",r"\hline"])
                for row in rows:out.extend([" & ".join(inline(c) for c in row)+" \\\\",r"\hline"])
                out.extend([r"\end{tabularx}",r"\smallskip"])
                while i<len(lines) and not lines[i].strip():i+=1
            out.extend([r"\end{table}",""]);continue
        rows=[]
        while i<len(lines) and lines[i].lstrip().startswith("|"):
            row=split_row(lines[i]);i+=1
            if not all(re.fullmatch(r":?-+:?",x) for x in row):rows.append(row)
        add_table(out,cap.group(2),n,rows);continue
    if s.startswith("|"):
        # Unnumbered research-question overview in section 6.1.
        rows=[]
        while i<len(lines) and lines[i].lstrip().startswith("|"):
            row=split_row(lines[i]);i+=1
            if not all(re.fullmatch(r":?-+:?",x) for x in row):rows.append(row)
        fmt="|"+"|".join([r">{\raggedright\arraybackslash}X"]*len(rows[0]))+"|"
        out.extend([r"\begin{center}",r"\scriptsize",r"\begin{tabularx}{\textwidth}{"+fmt+"}",r"\hline"])
        for row in rows:out.extend([" & ".join(inline(c) for c in row)+" \\\\",r"\hline"])
        out.extend([r"\end{tabularx}",r"\end{center}",""]);continue
    if s.startswith("- "):
        out.append(r"\begin{itemize}")
        while i<len(lines) and lines[i].strip().startswith("- "):
            out.append(r"\item "+inline(lines[i].strip()[2:]));i+=1
        out.extend([r"\end{itemize}",""]);continue
    paragraph=[s];i+=1
    while i<len(lines) and lines[i].strip() and not re.match(r"^(## |### |\*\*Table 6\.|\*\*Figure 6\.|\| |- )",lines[i].strip()):
        paragraph.append(lines[i].strip());i+=1
    out.extend([inline(" ".join(paragraph)),""])

tex="\n".join(out)+"\n"
for kind,label in [("Figure", "fig"),("Table","tab")]:
    tex=re.sub(rf"{kind} 6\.(\d+)",lambda m:kind+r"~\ref{"+label+":ch6-"+m.group(1)+"}",tex)
tex=re.sub(r"Figure 5\.3",r"Figure~\ref{fig:ch5-measured-current-window}",tex)
tex=re.sub(r"Figure 5\.4",r"Figure~\ref{fig:ch5-s4-variants}",tex)
tex=re.sub(r"Table 5\.1",r"Table~\ref{tab:ch5-1}",tex)
DST.write_text(tex,encoding="utf-8")
print(DST, "tables",tex.count(r"\begin{table}"),"figures",tex.count(r"\begin{figure}"))
