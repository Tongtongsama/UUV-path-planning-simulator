"""Regenerate four Chapter 6 discussion figures from archived records.

Run from the repository root with .venv/Scripts/python.exe.
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/dissertation/figures"
OUT.mkdir(parents=True, exist_ok=True)
plt.rcParams.update({"font.size": 9, "pdf.fonttype": 42,
                     "axes.spines.top": False, "axes.spines.right": False})
BLUE, ORANGE, GREEN, GREY = "#1761a0", "#c05d25", "#268365", "#555d66"


def read(path):
    return json.loads((ROOT/path).read_text(encoding="utf-8"))


def jsonl(path):
    return [json.loads(line) for line in (ROOT/path).read_text(encoding="utf-8").splitlines() if line.strip()]


def save(fig, stem):
    fig.savefig(OUT/f"{stem}.pdf", bbox_inches="tight")
    fig.savefig(OUT/f"{stem}.png", dpi=190, bbox_inches="tight")
    plt.close(fig)


def matrix():
    audit = read("artifacts/twin_axial_g12_real_matrix_20261113_01/final_audit_20261114.json")
    scenes, flows = ("S1","S2","S3"), ("F0","F1","F2")
    counts = np.zeros((3,3), int)
    for i,s in enumerate(scenes):
        for j,f in enumerate(flows):
            rows = [r for r in audit["runs"] if r["scene"]==s and r["flow"]==f
                    and "repeat" not in r["run_case"].lower()]
            assert len(rows)==5
            counts[i,j] = sum(r["passed"] for r in rows)
    fig,ax=plt.subplots(figsize=(5.3,3.3), constrained_layout=True)
    ax.imshow(counts, vmin=4, vmax=5, cmap=ListedColormap(["#f6ceb4","#cce6dc"]))
    ax.set(xticks=range(3),xticklabels=flows,yticks=range(3),yticklabels=scenes,
           xlabel="prescribed current",ylabel="scene")
    for i in range(3):
        for j in range(3):
            ax.text(j,i,f"{counts[i,j]}/5",ha="center",va="center",weight="bold",fontsize=12)
    ax.set_xlim(-.5,2.5);ax.set_ylim(2.5,-.5)
    save(fig,"ch6_nominal_matrix")


def s4_comparison():
    base=Path("artifacts/twin_axial_s4_planning_20261116_04")
    specs=[("A_raw_astar","A raw A*",GREY),("B_safe_shortcut","B shortcut",BLUE),
           ("C_safe_smoothing","C rounded",ORANGE)]
    fig,axs=plt.subplots(3,1,figsize=(7.0,7.0),sharex=True,constrained_layout=True)
    for folder,label,color in specs:
        rows=jsonl(base/folder/"states.jsonl")
        t=np.array([r["t"] for r in rows])
        axs[0].plot(t,[r["nav"]["target_speed"] for r in rows],color=color,label=label,lw=1.1)
        axs[1].plot(t,[r["nav"]["bend_preview"] for r in rows],color=color,lw=1.1)
        axs[2].plot(t,[r["nav"]["path_error"] for r in rows],color=color,lw=1.1)
        report=read(base/folder/"report.json")
        axs[0].axvline(report["metrics"]["arrival_time"],color=color,ls=":",lw=.8)
    axs[0].set_ylabel("target speed (m/s)");axs[0].legend(ncol=3,frameon=False,fontsize=8)
    axs[1].set_ylabel("bend preview (rad)");axs[1].axhline(.35,color="#999999",ls="--",lw=.8)
    axs[2].set_ylabel("path error (m)");axs[2].set_xlabel("elapsed simulation time (s)")
    axs[2].axhline(.8,color="#999999",ls="--",lw=.8)
    axs[0].set_xlim(0,135)
    save(fig,"ch6_s4_guidance_comparison")


def failure():
    old=Path("artifacts/twin_axial_g12_real_matrix_20261113_01/S1/F1/P4")
    new=Path("artifacts/gui_reproduction_formal_20261115_01/S1/F1/P4")
    fig,axs=plt.subplots(2,1,figsize=(6.6,5.0),sharex=True,constrained_layout=True)
    for path,label,color in [(old,"original matrix run",ORANGE),(new,"independent reproduction",BLUE)]:
        rows=jsonl(path/"navigation.jsonl")
        t=np.array([r["elapsed"] for r in rows])
        axs[0].plot(t,[r["progress_s"] for r in rows],color=color,label=label,lw=1.5)
        axs[1].plot(t,[r["swept_clearance_m"] for r in rows],color=color,lw=1.5)
        if path==old:
            axs[0].axvline(t[-1],color=ORANGE,ls="--",lw=.9)
            axs[0].annotate(f"last valid state: {t[-1]:.2f} s",(t[-1],.7),
                            xytext=(18,3.0),arrowprops={"arrowstyle":"-", "color":ORANGE},fontsize=8)
    axs[0].set_ylabel("committed progress (m)");axs[0].legend(frameon=False,fontsize=8)
    axs[1].set(ylabel="swept clearance (m)",xlabel="elapsed simulation time (s)")
    axs[1].axhline(.9,color=GREY,ls="--",lw=.8,label="safety threshold")
    axs[1].legend(frameon=False,fontsize=8)
    axs[1].set_xlim(0,80)
    save(fig,"ch6_s1f1p4_failure_reproduction")


def boundary():
    # Values extracted directly from the frozen five-case report, not inferred
    # from the separate S4 measured-current tier.
    report=(ROOT/"docs/lotusim_twin_axial_g12_boundary_20261115.md").read_text(encoding="utf-8")
    import re
    rows={}
    for label in ("U10","U15","U20","D80","D120"):
        match=re.search(r"^\|"+label+r"\|Python\|[^|]+\|([^|]+)\|([^|]+)\|([^|]+)\|([^|]+)\|",report,re.M)
        assert match,label
        rows[label]=tuple(float(x) if x!="—" else np.nan for x in match.groups())
    labels=list(rows)
    fig,axs=plt.subplots(2,1,figsize=(6.6,5.0),sharex=True,constrained_layout=True)
    x=np.arange(len(labels))
    axs[0].bar(x,[rows[k][2] for k in labels],color=[ORANGE]*3+[BLUE]*2,width=.65)
    axs[0].axhline(.35,color=GREY,ls="--",lw=.9)
    axs[0].set_ylabel("path RMS (m)")
    axs[1].bar(x,[rows[k][1] for k in labels],color=[ORANGE]*3+[BLUE]*2,width=.65)
    axs[1].axhline(.9,color=GREY,ls="--",lw=.9)
    axs[1].set(ylabel="minimum clearance (m)",xticks=x,xticklabels=labels,
               xlabel="Python boundary case (U: upward current; D: damping scale)")
    axs[1].set_ylim(.75,1.35)
    for ax,threshold in [(axs[0],"RMS limit 0.35 m"),(axs[1],"safety limit 0.90 m")]:
        ax.text(4.4, ax.get_ylim()[1]*.86, threshold,ha="right",color=GREY,fontsize=8)
    save(fig,"ch6_boundary_python")


if __name__=="__main__":
    matrix();s4_comparison();failure();boundary()
