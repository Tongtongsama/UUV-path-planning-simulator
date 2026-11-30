"""Rebuild selected Chapter 6 Markdown tables from archived trial records.

Usage: python scripts/dissertation_ch6_tables.py [--write]
Without --write, compare generated tables with the chapter and fail on drift.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CHAPTER = ROOT / "docs/dissertation/chapter6_results_and_discussion.md"
USED: set[Path] = set()

def data(rel):
    p = ROOT / rel
    USED.add(p)
    return json.loads(p.read_text(encoding="utf-8"))

def lines(rel):
    p = ROOT / rel
    USED.add(p)
    with p.open(encoding="utf-8") as f:
        for line in f:
            if line.strip(): yield json.loads(line)

def table(header, rows):
    return "\n".join(["| " + " | ".join(header) + " |",
                      "|" + "|".join(["---"]*len(header)) + "|",
                      *["| " + " | ".join(map(str,row)) + " |" for row in rows]])

def table1():
    base="artifacts/"
    model=data(base+"dissertation_closeout_20261115_01/read_only_evidence_audit.json")
    num=data(base+"twin_axial_v2_numerics/recheck_20261031/acceptance.json")
    current=data(base+"twin_axial_navigation/current_m6_20261031/report.json")
    zero=data(base+"twin_axial_v2/suite_recheck_20261031/zero/acceptance.json")
    speed=data(base+"twin_axial_pid/suite_recheck_20261031/speed_step/acceptance.json")
    pp=data(base+"twin_axial_pid/suite_recheck_20261031/pitch_positive/acceptance.json")
    pn=data(base+"twin_axial_pid/suite_recheck_20261031/pitch_negative/acceptance.json")
    faults=[data(base+f"twin_axial_motion/suite_recheck_20261031/{name}/acceptance.json")
            for name in ("stale_state","state_loss","command_loss")]
    audit=data(base+"twin_axial_g12_real_matrix_20261113_01/final_audit_20261114.json")
    m3=model["M3"]; m7=model["M7"]
    surge=max(x["relative_error"] for x in m3.values() if x["axis"]=="u")*100
    pitch=max(x["relative_error"] for x in m3.values() if x["axis"]=="q")*100
    conv=num["convergence"]["xdyn"]["pairs"][0]["endpoint"]["position_m"]
    f1=current["flows"]["F1"];f2=current["flows"]["F2"]
    pose=min(r["pose_coverage"] for r in audit["runs"])
    rows=[
      ("M1 allocation and underactuation","met",f"rank {model['M1_static']['rank']}; zero direct heave input"),
      ("M2 zero input, level, 30 s","met",f"{zero['valid_steps']} valid steps; zero drift checks passed"),
      ("M3 zero-state response","met",f"finite-step deviations {surge:.3f}% surge, {pitch:.3f}% pitch"),
      ("M4 input removed, 10 s","met",f"xdyn final/release energy ratio {num['energy']['xdyn_0.05']['ratio']:.4f}"),
      ("M5 step refinement","met",f"xdyn endpoint position difference {conv:.2e} m (0.05 vs 0.025 s)"),
      ("M6 Python–xdyn pairing","met",f"F1 max x {f1['max_x_m']:.2e} m; F2 max x {f2['max_x_m']:.2e} m (20 s)"),
      ("M7 coordinates and time","met",f"{m7['recorded_steps']} states; rotation {m7['max_rotation_roundtrip_element']:.2e}; dt {m7['max_dt_error_s']:.2e} s"),
      ("C1 speed step, 0 → 0.4 m/s","met",f"settling {speed['speed']['settling_s']:.1f} s; final-5 s MAE {speed['speed']['final_5s_mae']:.4g} m/s; overshoot {speed['speed']['overshoot']:.0f}"),
      ("C2 pitch step, 0 → ±20°","met",f"+20°/−20°: settling {pp['pitch_degrees']['settling_s']:.1f}/{pn['pitch_degrees']['settling_s']:.1f} s; MAE {pp['pitch_degrees']['final_5s_mae']:.3f}/{pn['pitch_degrees']['final_5s_mae']:.3f}°; overshoot {pp['pitch_degrees']['overshoot']:.3f}°"),
      ("C3 fault injection","met","zero thrust after last command: "+" / ".join(f"{x['metrics']['zero_delay_from_last_command_s']:.2f}" for x in faults)+" s"),
      ("R1 pose write-back","met",f"minimum nominal pose coverage {pose:.2f} across 54 real records"),
    ]
    assert all(x["passed"] for x in (zero,speed,pp,pn,*faults)) and num["passed"] and current["passed"]
    return table(["Rule","Outcome","Measured value"],rows)

def table2():
    root="artifacts/twin_axial_g12_real_matrix_20261113_01"
    rows=[]
    for s in ("S1","S2","S3"):
      for f in ("F0","F1","F2"):
        aa=[data(f"{root}/{s}/{f}/P{i}/acceptance.json") for i in range(5)]
        ok=[a for a in aa if a["passed"]]
        arrivals=[a["arrival_time_s"] for a in ok]
        rows.append((s,f,f"{len(ok)}/5",f"{min(arrivals):.2f}–{max(arrivals):.2f}",
                     f"{min(a['minimum_clearance_m'] for a in ok):.3f}",
                     f"{max(a['path_rms_m'] for a in ok):.3f}",
                     f"{max(a['path_max_m'] for a in ok):.3f}"))
    return table(["Scene","Flow","Passed","Arrival (s)","Min clearance (m)","Largest RMS (m)","Largest max error (m)"],rows)

def positions(rel, backend):
    if backend=="python":
        return [(r["t"],r["state"][0],r["state"][1]) for r in lines(rel)]
    return [(r["elapsed_end"],r["solver_state_ned_frd"]["y"],
             20-r["solver_state_ned_frd"]["z"]) for r in lines(rel)]

def table3():
    rows=[]
    for s in ("S1","S2","S3"):
      for f in ("F0","F1","F2"):
        metrics=[]
        for backend,root,name in [
            ("python","artifacts/twin_axial_g12_matrix/python_20261110_01","states.jsonl"),
            ("real","artifacts/twin_axial_g12_real_matrix_20261113_01","state.jsonl")]:
          pre=f"{root}/{s}/{f}"
          a=positions(f"{pre}/P0/{name}",backend)
          b=positions(f"{pre}/P0_repeat/{name}",backend)
          matched=[(x,y) for x,y in zip(a,b) if abs(x[0]-y[0])<1e-8]
          assert len(matched)==min(len(a),len(b)),(s,f,backend,len(a),len(b),len(matched))
          delta=max(math.hypot(x[1]-y[1],x[2]-y[2]) for x,y in matched)
          ac=data(f"{pre}/P0/"+("report.json" if backend=="python" else "acceptance.json"))
          bc=data(f"{pre}/P0_repeat/"+("report.json" if backend=="python" else "acceptance.json"))
          def arrival(x):return x["metrics"]["arrival_time"] if backend=="python" else x["arrival_time_s"]
          metrics.append((delta,len(matched),abs(arrival(ac)-arrival(bc))))
        py,real=metrics
        rows.append((f"{s}/{f}",f"{py[0]:.2g}",f"{real[0]:.2g}",real[1],f"{real[2]:.2f}"))
    return table(["Group","Python max Δp (m)","Real max Δp (m)","Matched steps (real)","Δ arrival (s)"],rows)

def table5():
    root="artifacts/twin_axial_s4_terminal_real_pilot_20261118_01/real/S4"
    rows=[]
    for flow,case in [("F0","P0"),("F1","P0"),("F2","P0"),("F2","P2"),("F2","P4")]:
      a=data(f"{root}/{flow}/{case}/acceptance.json");assert a["passed"]
      rows.append((f"S4/{flow}/{case}",f"{a['arrival_time_s']:.2f}",f"{a['minimum_clearance_m']:.3f}",
                   f"{a['path_rms_m']:.3f}",f"{a['path_max_m']:.3f}"))
    return table(["Trial","Arrival (s)","Clearance (m)","RMS (m)","Max error (m)"],rows)

def table10():
    root="artifacts/s4_joint18_20261120_01"
    rows=[]
    for flow,label in [("F0","none"),("F1","constant 0.05 m/s"),("F2","v10 measured schedule")]:
      aa=[data(f"{root}/{flow}/{case}/acceptance.json") for case in
          [f"P{i}{suffix}" for i in range(5) for suffix in ("","_repeat","_repeat2")]]
      assert len(aa)==15 and all(a["passed"] for a in aa)
      rows.append((flow,label,len(aa),f"{min(a['arrival_time_s'] for a in aa):.2f}–{max(a['arrival_time_s'] for a in aa):.2f}",
                   f"{min(a['minimum_clearance_m'] for a in aa):.3f}",f"{max(a['path_rms_m'] for a in aa):.3f}"))
    return table(["Flow","Current","Records","Arrival (s)","Min clearance (m)","Largest RMS (m)"],rows)

def dose(rel):
    vals=[math.hypot(*r["current_xz"]) for r in lines(rel)]
    assert vals
    return max(vals)

def table11():
    spec=[("nominal/S1/F0/P0","nominal",0.0,"artifacts/twin_axial_g12_real_matrix_20261113_01/S1/F0/P0/navigation.jsonl"),
          ("nominal/S1/F2/P0","nominal",.05,"artifacts/twin_axial_g12_real_matrix_20261113_01/S1/F2/P0/navigation.jsonl"),
          ("joint/S4/F1/P0","joint",.05,"artifacts/s4_joint18_20261120_01/F1/P0/navigation.jsonl"),
          ("joint/S4/F2/P0","joint",.05,"artifacts/s4_joint18_20261120_01/F2/P0/navigation.jsonl")]
    rows=[]
    for name,tier,level,path in spec:
      d=dose(path);ratio=d/level if level else None
      label="control" if level==0 else "inactive" if ratio<.1 else "active"
      rows.append((name,tier,f"{level:.3f}","0" if not d else f"{d:.3g}",
                   "—" if ratio is None else f"{ratio:.3f}",label))
    return table(["Record","Tier","Level (m/s)","Dose (m/s)","Ratio","Label"],rows)

def main():
    ap=argparse.ArgumentParser();ap.add_argument("--write",action="store_true");args=ap.parse_args()
    generated={1:table1(),2:table2(),3:table3(),5:table5(),10:table10(),11:table11()}
    doc=CHAPTER.read_text(encoding="utf-8")
    changed=[]
    for number,body in generated.items():
      pattern=rf"(\*\*Table 6\.{number}\.\*\*[^\n]*\n\n)(\|[^\n]+\n(?:\|[^\n]+\n)+)"
      found=re.search(pattern,doc)
      assert found,number
      old=found.group(2).strip()
      if old!=body:changed.append(number)
      doc=doc[:found.start(2)]+body+"\n"+doc[found.end(2):]
    if args.write:
      CHAPTER.write_text(doc,encoding="utf-8")
      manifest={"script_sha256":hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                "inputs":{str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(USED)}}
      target=ROOT/"docs/dissertation/chapter6_table_provenance.json"
      target.write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
      print("updated",changed,"tables;",len(USED),"input files; manifest",target)
    elif changed:
      raise SystemExit("Generated tables differ: "+str(changed)+"; run with --write")
    else:print("All six generated tables match;",len(USED),"inputs read")

if __name__=="__main__":main()
