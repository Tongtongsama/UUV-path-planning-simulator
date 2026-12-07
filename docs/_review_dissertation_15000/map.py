import pymupdf, re
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
for i in range(d.page_count):
    t = d[i].get_text().strip().splitlines()
    head = " / ".join(x.strip() for x in t[:2] if x.strip())
    if re.match(r"^(Abstract|Contents|List of|Chapter|[1-7]\s|A\s|B\s)", head) or "Introduction" in head[:40]:
        print(i+1, head[:90])
