import pymupdf
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
rows = []
for i in range(d.page_count):
    for b in d[i].get_text("dict")["blocks"]:
        for l in b.get("lines", []):
            for s in l["spans"]:
                if s["bbox"][2] > 526 and s["text"].strip():
                    rows.append((i+1, round(s["bbox"][2],1), s["text"][:70].encode("ascii","replace").decode()))
with open(r"C:\Users\Songyuan\uuv_simulator\docs\_review_dissertation_15000\overflow.txt","w",encoding="utf-8") as f:
    for r in rows: f.write(f"{r[0]}\t{r[1]}\t{r[2]}\n")
print("count", len(rows), "pages", len({r[0] for r in rows}))
