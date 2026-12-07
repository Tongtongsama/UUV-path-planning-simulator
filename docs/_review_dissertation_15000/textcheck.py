import re, pathlib
root = pathlib.Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")
files = [root/'abstract.tex'] + sorted(root.glob('chapter*.tex')) + sorted(root.glob('appendix*.tex'))
text = "\n".join(p.read_text(encoding='utf-8') for p in files)
plain = re.sub(r"\\[a-zA-Z]+\*?", " ", text)
plain = re.sub(r"[{}$\\]", " ", plain)
print("double spaces:", len(re.findall(r"[A-Za-z,;]  +[A-Za-z]", plain)))
for pat in [r"\b(\w+) \1\b"]:
    m = re.findall(pat, plain, re.I)
    print("repeated words:", sorted(set(m))[:40])
for w in ["optimized","optimised","modeling","modelling","behavior","behaviour","localization","localisation","analyze","analyse","utilize","utilise","acknowledgment","acknowledgement"]:
    print(w, len(re.findall(r"\b"+w+r"\b", plain, re.I)))
print("0.9 m:", len(re.findall(r"0\.9 m", plain)), "0.90 m:", len(re.findall(r"0\.90 m", plain)))
print("1.5 m:", len(re.findall(r"1\.5 m", plain)), "1.50 m:", len(re.findall(r"1\.50 m", plain)))
print("data is:", len(re.findall(r"data is", plain, re.I)), "data are:", len(re.findall(r"data are", plain, re.I)))
print("em dash ---:", text.count("---"), "en --:", text.count("--"))
