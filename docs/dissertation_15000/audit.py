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

# Intentional edits to numbered environments, keyed by (chapter, environment, 1-based index).
# Each entry records why the compact edition differs from the unabridged source, so an
# accidental edit is still reported while the documented corrections are not.
KNOWN_ENVIRONMENT_EDITS = {
    (3, 'table', 3): 'reference model and reference backend distinguished from one another',
    (4, 'table', 3): 'G12 turn/pitch-rate/speed-rate values corrected to the frozen configuration',
    (4, 'table', 4): 'baseline configuration label shortened to avoid an unbreakable code token',
    (4, 'table', 6): 'traceability names the allocated inner PID used in the formal matrix',
    (4, 'equation', 1): 'stray comma after the displayed ranking score removed',
    (4, 'equation', 2): 'three-part Bezier display split to fit the text block',
    (5, 'table', 5): 'C1/C2 durations corrected to 32 s (30 s after the step)',
    (5, 'table', 6): 'N7 attitude-envelope rule added',
    (5, 'table', 10): 'British spelling "optimised" used in the gate description',
    (5, 'table', 12): '70/75 degree pitch guard added to the threshold provenance',
    (6, 'table', 6): 'text-mode > replaced by math mode in the recorded-cause row',
    (6, 'table', 13): 'Q3/Q4 answers state the 0.90 m safety breach and use plain wording',
}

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

    if not ORIGINAL.exists():
        print(f'SKIP: {ORIGINAL} not present; table/figure/equation comparison skipped')
        return findings

    for number in range(1, 8):
        old = chapter(ORIGINAL, number).read_text(encoding='utf-8')
        new = chapter(ROOT, number).read_text(encoding='utf-8')
        for environment in ('table', 'figure', 'longtable', 'equation', 'align', 'gather'):
            pattern = r'\\begin\{' + environment + r'\}.*?\\end\{' + environment + r'\}'
            old_envs = re.findall(pattern, old, re.S)
            new_envs = re.findall(pattern, new, re.S)
            if len(old_envs) != len(new_envs):
                findings.append(
                    f'Chapter {number}: {environment} count changed from '
                    f'{len(old_envs)} to {len(new_envs)}')
                continue
            for index, (before, after) in enumerate(zip(old_envs, new_envs), start=1):
                if before == after:
                    continue
                reason = KNOWN_ENVIRONMENT_EDITS.get((number, environment, index))
                if reason:
                    print(f'NOTE: Chapter {number} {environment} {index}: {reason}')
                else:
                    findings.append(
                        f'Chapter {number}: changed {environment} environment {index}')
    if not any('changed' in message or 'count changed' in message for message in findings):
        print('PASS: Numbered tables, figures and displayed equations match unabridged source')
    return findings

if __name__ == '__main__':
    problems = check()
    for problem in problems:
        print('FAIL:', problem, file=sys.stderr)
    sys.exit(bool(problems))
