import pymupdf
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
W = d[0].rect.width
print("page width", W)
bad = {}
for i in range(d.page_count):
    for b in d[i].get_text("dict")["blocks"]:
        for l in b.get("lines", []):
            for s in l["spans"]:
                if s["bbox"][2] > 528 and s["text"].strip():
                    bad.setdefault(i+1, []).append((round(s["bbox"][2],1), s["text"][:80]))
for p, items in bad.items():
    print("PAGE", p)
    for it in items[:6]:
        print("   ", it)
print("pages with overflow:", len(bad))
