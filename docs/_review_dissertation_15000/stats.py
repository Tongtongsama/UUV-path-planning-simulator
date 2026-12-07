import re, pathlib
root = pathlib.Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")
files = [root/'abstract.tex'] + sorted(root.glob('chapter*.tex'))
text = "\n".join(p.read_text(encoding='utf-8') for p in files)
text = re.sub(r"\\[a-zA-Z]+\*?(\[[^\]]*\])?(\{[^{}]*\})?", " ", text)
for phrase in ["does not", "do not", "cannot", "is not", "not a claim", "no claim", "not claimed", "not establish", "not support", "not prove", "not imply"]:
    print(f"{phrase!r}: {len(re.findall(phrase, text, re.I))}")
words = len(re.findall(r"[A-Za-z]+", text))
print("words approx", words)
print("Q1-Q4 mentions", len(re.findall(r"\bQ[1-4]\b", text)))
print("RQ mentions", len(re.findall(r"\bRQ[1-3]\b", text)))
