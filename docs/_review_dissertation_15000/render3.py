import pymupdf, os
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
out = r"C:\Users\Songyuan\uuv_simulator\docs\_review_dissertation_15000\pages"
for p in [13,24,26,44,59,86,10]:
    d[p-1].get_pixmap(dpi=110).save(os.path.join(out, f"page{p:03d}.png"))
print("ok")
