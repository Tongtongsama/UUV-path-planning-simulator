"""Check the compact dissertation against its unabridged source and build inputs."""
from pathlib import Path
import importlib.util
import re
import sys

ROOT = Path(__file__).resolve().parent
ORIGINAL = ROOT.parent / 'dissertation'
spec = importlib.util.spec_from_file_location('dissertation_word_count', ROOT / 'word_count.py')
word_count = importlib.util.module_from_spec(spec)
spec.loader.exec_module(word_count)

def chapter(directory: Path, number: int) -> Path:
    matches = list(directory.glob(f'chapter{number}_*.tex'))
    assert len(matches) == 1, f'Expected one chapter {number} in {directory}'
    return matches[0]

def check() -> list[str]:
    findings = []
    sources = [ROOT / 'abstract.tex'] + [chapter(ROOT, i) for i in range(1, 8)]
    total = sum(len(word_count.WORD.findall(word_count.prose(path))) for path in sources)
    if total > 15_000:
        findings.append(f'Body exceeds limit: {total} words')
    else:
        print(f'PASS: Abstract and Chapters 1–7: {total}/15,000 words')

    main = (ROOT / 'main.tex').read_text(encoding='utf-8')
    if not (main.index(r'\input{references_apa7}') < main.index(r'\appendix') < main.index(r'\input{appendix_a_model_config}')):
        findings.append('References must precede appendices')
    else:
        print('PASS: References precede appendices')
    for required in (r'\input{front_matter}', r'\tableofcontents', r'\listoffigures', r'\listoftables'):
        if required not in main:
            findings.append(f'Missing front matter command: {required}')
    if not findings:
        print('PASS: Title/declaration front matter and contents lists included')

    tex = '\n'.join(path.read_text(encoding='utf-8') for path in ROOT.glob('*.tex'))
    tex += '\n' + '\n'.join(path.read_text(encoding='utf-8') for path in (ROOT / 'figures').glob('*.tex'))
    labels = set(re.findall(r'\\label\{([^}]+)\}', tex))
    refs = set(re.findall(r'\\(?:ref|eqref|pageref)\{([^}]+)\}', tex))
    missing = refs - labels
    if missing:
        findings.append(f'Missing cross-reference labels: {sorted(missing)}')
    else:
        print(f'PASS: {len(refs)} unique cross-references resolve')
    citations = {key.strip() for group in re.findall(r'\\cite[pt]?\{([^}]+)\}', tex) for key in group.split(',')}
    bibliography = set(re.findall(r'\\bibitem\[[^]]+\]\{([^}]+)\}', (ROOT / 'references_apa7.tex').read_text(encoding='utf-8')))
    if citations != bibliography:
        findings.append(f'Citation/bibliography mismatch: uncited={sorted(bibliography-citations)}, missing={sorted(citations-bibliography)}')
    else:
        print(f'PASS: {len(citations)} cited sources match {len(bibliography)} references')
    images = re.findall(r'\\includegraphics(?:\[[^]]*\])?\{([^}]+)\}', tex)
    missing_images = [name for name in images if not (ROOT / name).exists()]
    if missing_images:
        findings.append(f'Missing images: {missing_images}')
    else:
        print(f'PASS: {len(images)} included images exist')

    for number in range(1, 8):
        old = chapter(ORIGINAL, number).read_text(encoding='utf-8')
        new = chapter(ROOT, number).read_text(encoding='utf-8')
        for environment in ('table', 'figure', 'longtable', 'equation', 'align', 'gather'):
            pattern = r'\\begin\{' + environment + r'\}.*?\\end\{' + environment + r'\}'
            if re.findall(pattern, old, re.S) != re.findall(pattern, new, re.S):
                findings.append(f'Chapter {number}: changed {environment} environment')
    if not any('environment' in message for message in findings):
        print('PASS: Numbered tables, figures and displayed equations match unabridged source')
    return findings

if __name__ == '__main__':
    problems = check()
    for problem in problems:
        print('FAIL:', problem, file=sys.stderr)
    sys.exit(bool(problems))
