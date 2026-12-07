from pathlib import Path
p = Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000_revision_20261207.md")
t = p.read_text(encoding="utf-8")
t = t.replace("字数改为 14,650、margin 349", "字数改为 14,651、margin 349")
t = t.replace("Ch4 2,968", "Ch4 2,969")
t = t.replace("目前字数余量 350（Word 式约 60）", "目前字数余量 349（Word 式约 61）")
p.write_text(t, encoding="utf-8")
print("ok")
