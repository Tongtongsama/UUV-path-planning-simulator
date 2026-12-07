from pathlib import Path
for name, lines in [("appendix_a_model_config.tex", range(240,247)), ("chapter7_conclusion_future_work.tex", [11,12,21,22]), ("appendix_b_record_level_results.tex", [4,580,582,584])]:
    p = Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")/name
    data = p.read_text(encoding="utf-8").splitlines()
    print("---", name)
    for n in lines:
        if 1 <= n <= len(data):
            s = data[n-1]
            print(n, repr(s[-40:]))
