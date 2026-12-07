import re
p = r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\literature_review_sources_20261125.bib"
t = open(p, encoding="utf-8").read()
for m in re.finditer(r"@\w+\{([^,]+),(.*?)\n\}", t, re.S):
    key, body = m.group(1), m.group(2)
    title = re.search(r"title\s*=\s*[{\"](.+?)[}\"],", body, re.S)
    year = re.search(r"year\s*=\s*[{\"]?(\d{4})", body)
    print(key, "|", (title.group(1)[:90] if title else "?"), "|", year.group(1) if year else "?")
