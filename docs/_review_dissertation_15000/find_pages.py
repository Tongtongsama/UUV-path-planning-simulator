import pymupdf, re
d = pymupdf.open(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000\main.pdf")
needles = ["Planning, Guidance and Control", "Stage contracts", "where", "Table 4.2", "S4 comparison protocol", "Nominal groups", "References", "Record-level results", "Acceptance checks, per record"]
for i in range(d.page_count):
    t = d[i].get_text()
    for n in needles:
        if n in t:
            print(i+1, n)
