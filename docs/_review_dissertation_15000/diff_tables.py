import re, difflib
from pathlib import Path
old_dir = Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation")
new_dir = Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")
for n in (4,5):
    old = next(old_dir.glob(f"chapter{n}_*.tex")).read_text(encoding="utf-8")
    new = next(new_dir.glob(f"chapter{n}_*.tex")).read_text(encoding="utf-8")
    pat = r"\\begin\{table\}.*?\\end\{table\}"
    o = re.findall(pat, old, re.S)
    w = re.findall(pat, new, re.S)
    print(f"=== chapter {n}: old {len(o)} tables, new {len(w)} tables")
    for i,(a,b) in enumerate(zip(o,w)):
        if a != b:
            print(f"--- table {i+1} differs")
            for line in difflib.unified_diff(a.splitlines(), b.splitlines(), lineterm="", n=1):
                print(line)
