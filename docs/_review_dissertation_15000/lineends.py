from pathlib import Path
for name in ["main.tex","chapter4_planning_guidance_control.tex","README.md","audit.py","abstract.tex"]:
    p = Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")/name
    b = p.read_bytes()
    print(name, "CRLF", b.count(b"\r\n"), "LF-only", b.count(b"\n")-b.count(b"\r\n"))
