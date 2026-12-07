import re, pathlib
root = pathlib.Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")
for p in sorted(root.glob("*.tex")):
    t = p.read_text(encoding="utf-8")
    t = re.sub(r"(?m)(?<!\\)%.*$", "", t)
    # remove inline and display math crudely
    t = re.sub(r"\\\[.*?\\\]", " ", t, flags=re.S)
    t = re.sub(r"\$[^$]*\$", " ", t)
    for m in re.finditer(r"[<>]", t):
        s = t[max(0,m.start()-40):m.start()+40].replace("\n"," ")
        print(p.name, repr(s))
