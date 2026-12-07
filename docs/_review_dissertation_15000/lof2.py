import pymupdf
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
out=[]
for p in (11,12):
    out.append(f"--- page {p} ---\n"+d[p-1].get_text())
open(r"C:\Users\Songyuan\uuv_simulator\docs\_review_dissertation_15000\lof.txt","w",encoding="utf-8").write("\n".join(out))
print("ok")
