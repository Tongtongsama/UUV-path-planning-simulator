import pymupdf
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
out = r"C:\Users\Songyuan\uuv_simulator\docs\_review_dissertation_15000\pages"
import os; os.makedirs(out, exist_ok=True)
for p in [1,6,10,34,35,36,37,50,53,62,77,86,91]:
    pix = d[p-1].get_pixmap(dpi=110)
    pix.save(os.path.join(out, f"page{p:03d}.png"))
print("done")
