import re, sys, zlib

def streams(data: bytes):
    for m in re.finditer(rb'stream\r?\n', data):
        start = m.end()
        end = data.find(b'endstream', start)
        if end == -1:
            continue
        raw = data[start:end]
        try:
            yield zlib.decompress(raw)
        except Exception:
            continue

def text_from_content(c: bytes) -> str:
    out = []
    # strings in parentheses: (....) Tj  or within [ ... ] TJ
    for m in re.finditer(rb'\((?:\\.|[^()\\])*\)', c):
        s = m.group(0)[1:-1]
        s = s.replace(b'\\(', b'(').replace(b'\\)', b')').replace(b'\\\\', b'\\')
        try:
            out.append(s.decode('latin-1'))
        except Exception:
            pass
    return ' '.join(out)

path = sys.argv[1]
data = open(path, 'rb').read()
print(f"file={path} bytes={len(data)}")
n = 0
alltext = []
for c in streams(data):
    n += 1
    t = text_from_content(c)
    if t.strip():
        alltext.append(t)
print(f"decompressed streams={n} text_streams={len(alltext)}")
joined = '\n'.join(alltext)
open(path + '.txt', 'w', encoding='utf-8').write(joined)
print(joined[:1500])
