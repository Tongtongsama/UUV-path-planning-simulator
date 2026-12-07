import pymupdf, os
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
out = r"C:\Users\Songyuan\uuv_simulator\docs\_review_dissertation_15000\evidence"
os.makedirs(out, exist_ok=True)
crops = {
 "eq4_2_overflow": (37, (40, 55, 560, 540)),
 "sec52_overflow": (46, (40, 80, 595, 330)),
 "appendix_a_orphan": (85, (30, 60, 595, 190)),
 "heading_overflow": (74, (40, 650, 560, 800)),
 "table_grid_style": (35, (40, 90, 560, 470)),
}
for name,(page,rect) in crops.items():
    pg = d[page-1]
    pix = pg.get_pixmap(dpi=170, clip=pymupdf.Rect(*rect))
    pix.save(os.path.join(out, name+".png"))
print("saved")
