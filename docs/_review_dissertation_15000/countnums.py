import importlib.util, re
from pathlib import Path
root = Path(r"C:\Users\Songyuan\uuv_simulator\docs\dissertation_15000")
spec = importlib.util.spec_from_file_location("wc", root/"word_count.py")
wc = importlib.util.module_from_spec(spec); spec.loader.exec_module(wc)
total_words = 0; total_numbers = 0
for p in wc.FILES:
    text = wc.prose(p)
    w = len(wc.WORD.findall(text))
    nums = re.findall(r"(?<![\w.])\d+(?:\.\d+)?(?![\w.])", text)
    total_words += w; total_numbers += len(nums)
    print(p.name, w, len(nums))
print("words", total_words, "numbers", total_numbers, "combined", total_words+total_numbers)
