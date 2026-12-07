import pymupdf
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
found = []
for i in range(d.page_count):
    h = d[i].rect.height
    for b in d[i].get_text("dict")["blocks"]:
        for l in b.get("lines", []):
            for s in l["spans"]:
                t = s["text"].strip()
                if s["bbox"][1] > h - 90 and t and any(ch.isdigit() for ch in t):
                    found.append((i+1, t, round(s["bbox"][1],1)))
print("pages with bottom-area digits:", len(found))
for f in found[:20]: print(f)
