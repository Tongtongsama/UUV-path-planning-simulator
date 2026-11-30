"""Count dissertation prose, excluding tables, figures, equations and appendices.

This is a reproducible approximation of the school's 15,000-word rule. It
includes chapter/section headings and the abstract; citations are excluded.
"""
from pathlib import Path
import re
from pylatexenc.latex2text import LatexNodes2Text

ROOT = Path(__file__).resolve().parent
FILES = [ROOT / 'abstract.tex'] + [next(ROOT.glob(f'chapter{i}_*.tex')) for i in range(1, 8)]
WORD = re.compile(r"\b[A-Za-z]+(?:[-'][A-Za-z]+)*\b")

def prose(path: Path) -> str:
    source = path.read_text(encoding='utf-8')
    source = re.sub(r'(?m)(?<!\\)%.*$', '', source)
    for env in ('table', 'table*', 'longtable', 'figure', 'figure*', 'tabularx', 'tabular',
                'equation', 'equation*', 'align', 'align*', 'gather', 'gather*', 'tikzpicture'):
        source = re.sub(r'\\begin\{' + re.escape(env) + r'\}.*?\\end\{' + re.escape(env) + r'\}',
                        ' ', source, flags=re.S)
    source = re.sub(r'\\(?:citep|citet|cite|ref|eqref|pageref|label)(?:\[[^]]*\])?\{[^}]*\}', ' ', source)
    source = re.sub(r'\\\[.*?\\\]|\$\$.*?\$\$|(?<!\\)\$.*?(?<!\\)\$', ' ', source, flags=re.S)
    return LatexNodes2Text(math_mode='remove').latex_to_text(source)

def main() -> None:
    total = 0
    for path in FILES:
        count = len(WORD.findall(prose(path)))
        total += count
        print(f'{path.name}: {count}')
    print(f'TOTAL: {total}')

if __name__ == '__main__':
    main()
