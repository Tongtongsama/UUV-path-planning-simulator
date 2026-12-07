from pathlib import Path
for name in ["chapter7_conclusion_future_work.tex","appendix_a_model_config.tex","appendix_b_record_level_results.tex","chapter1_introduction.tex","chapter5_evaluation_methodology.tex","chapter6_results_and_discussion.tex"]:
    b = (Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")/name).read_bytes()
    print(name, "CRLF", b.count(b"\r\n"), "LF-only", b.count(b"\n")-b.count(b"\r\n"))
