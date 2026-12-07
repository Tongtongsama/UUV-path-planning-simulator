import pymupdf
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
for p in (11,12):
    t = d[p-1].get_text()
    print(f"--- page {p} ---")
    print(t[:2500])
