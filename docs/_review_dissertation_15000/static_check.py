import re, pathlib, collections
root = pathlib.Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")
files = sorted(root.glob("*.tex")) + sorted(root.glob("figures/*.tex"))
for p in files:
    t = p.read_text(encoding="utf-8")
    # strip comments
    t2 = re.sub(r"(?m)(?<!\\)%.*$", "", t)
    # environments
    begins = collections.Counter(re.findall(r"\\begin\{([^}]+)\}", t2))
    ends = collections.Counter(re.findall(r"\\end\{([^}]+)\}", t2))
    if begins != ends:
        print("ENV MISMATCH", p.name, dict(begins-ends), dict(ends-begins))
    # braces (rough: remove escaped braces and \verb/\path contents)
    s = re.sub(r"\\[{}$]", "", t2)
    s = re.sub(r"\\(?:path|url|texttt|verb)\{[^{}]*\}", "", s)
    bal = 0; bad = None
    for i,ch in enumerate(s):
        if ch == "{": bal += 1
        elif ch == "}":
            bal -= 1
            if bal < 0: bad = i; break
    if bal != 0 or bad is not None:
        print("BRACE", p.name, "balance", bal, "first_neg", bad)
    # dollars (remove escaped)
    d = re.sub(r"\\[$]", "", t2)
    n = d.count("$")
    if n % 2:
        print("DOLLAR ODD", p.name, n)
print("done")
