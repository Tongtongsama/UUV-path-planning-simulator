"""Generate the cited-reference list from the frozen BibTeX source.

The output uses APA 7 ordering and core journal/book/proceedings fields. Review
proper names and uncommon publication types before submission.
"""
from pathlib import Path
import re
import bibtexparser

ROOT = Path(__file__).resolve().parent
lib = bibtexparser.parse_file(ROOT / 'literature_review_sources_20261125.bib')
entries = {entry.key: {f.key: f.value for f in entry.fields} | {'type': entry.entry_type}
           for entry in lib.entries}
source = '\n'.join(p.read_text(encoding='utf-8') for p in ROOT.glob('*.tex') if p.name != 'references_apa7.tex')
keys = {part.strip() for group in re.findall(r'\\cite[pt]?\{([^}]+)\}', source) for part in group.split(',')}
missing = keys - entries.keys()
if missing:
    raise SystemExit(f'Missing BibTeX entries: {sorted(missing)}')

def authors(raw):
    output = []
    for name in re.split(r'\s+and\s+', raw):
        if name.startswith('{') and name.endswith('}'):
            output.append(name[1:-1])
            continue
        surname, given = (piece.strip() for piece in name.split(',', 1))
        initials = []
        for token in given.split():
            if len(token) == 2 and token.endswith('.'):
                initials.append(token)
            elif '-' in token:
                initials.append('-'.join(x[0].upper() + '.' for x in token.split('-') if x))
            else:
                initials.append(token[0] + '.')
        output.append(surname + ', ' + ' '.join(initials))
    return output

def author_list(names):
    if len(names) == 1:
        return names[0]
    return ', '.join(names[:-1]) + ', \\& ' + names[-1]

def plain_latex(value):
    return value.replace('{', '').replace('}', '').replace(' & ', ' \\& ')

def sentence_case(value):
    protected = {}
    def stash(match):
        key = f'PROTECTEDTOKEN{len(protected)}'
        protected[key] = match.group(1)
        return key
    value = re.sub(r'\{([^{}]+)\}', stash, value)
    value = value.lower()
    for key, text in protected.items():
        value = value.replace(key.lower(), text)
    value = value[:1].upper() + value[1:]
    value = re.sub(r'(:\s+)([a-z])', lambda m: m.group(1) + m.group(2).upper(), value)
    for acronym in ('auv', 'uuv', 'pid', 'ros', 'gazebo', 'lotusim', 'ieee', 'ocean'):
        if acronym in ('gazebo', 'lotusim', 'ocean'):
            corrected = {'gazebo': 'Gazebo', 'lotusim': 'LOTUSim', 'ocean': 'OCEAN'}[acronym]
        else:
            corrected = acronym.upper()
        if acronym != 'ocean':
            value = re.sub(r'\b' + acronym + r'\b', corrected, value)
    return plain_latex(value)

def locator(e):
    if e.get('doi'):
        return '\\url{https://doi.org/' + e['doi'] + '}'
    if e.get('url'):
        return '\\url{' + e['url'] + '}'
    if e.get('howpublished', '').startswith('\\url'):
        return e['howpublished']
    return ''

def format_entry(key, e):
    names = authors(e['author'])
    year = e.get('year', 'n.d.')
    short = names[0].split(',')[0] + (' et al.' if len(names) > 2 else
            (' \\& ' + names[1].split(',')[0] if len(names) == 2 else ''))
    title = sentence_case(e['title']).rstrip('.')
    base = author_list(names) + f' ({year}). '
    if e['type'] == 'article':
        journal = plain_latex(e['journal'])
        vol = e.get('volume', '')
        issue = '(' + e['number'] + ')' if e.get('number') else ''
        page_value = e.get('pages', '')
        if page_value and '--' not in page_value and '-' not in page_value:
            pages = ', Article ' + page_value
        else:
            pages = ', ' + page_value if page_value else ''
        body = f'{title}. \\textit{{{journal}, {vol}}}{issue}{pages}.'
    elif e['type'] == 'book':
        edition = ' (' + e['edition'] + 'th ed.)' if e.get('edition') else ''
        body = f'\\textit{{{title}}}{edition}. {plain_latex(e["publisher"])}.'
    elif e['type'] == 'inproceedings':
        body = f'{title}. In \\textit{{{plain_latex(e["booktitle"])}}}.'
    else:
        body = f'\\textit{{{title}}}.'
        if e.get('howpublished') and not e['howpublished'].startswith('\\url'):
            body += ' ' + plain_latex(e['howpublished']) + '.'
    tail = locator(e)
    return f'\\bibitem[{short}({year})]{{{key}}}\n{base}{body}' + (f' {tail}' if tail else '')

def sort_key(key):
    names = authors(entries[key]['author'])
    # APA 7: solo author precedes any coauthored item; coauthored items are
    # ordered by the succeeding author names before year.
    return (names[0].lower(), len(names) > 1,
            tuple(name.lower() for name in names[1:]),
            int(entries[key].get('year', '0')), key)

ordered = sorted(keys, key=sort_key)
lines = ['% Generated from literature_review_sources_20261125.bib by build_references.py.',
         '% Verify spelling, page ranges and publication types against publisher records.',
         '\\renewcommand{\\bibname}{References}',
         '\\begin{thebibliography}{99}', '\\addcontentsline{toc}{chapter}{References}',
         '\\setlength{\\bibsep}{0.5\\baselineskip}']
lines += [format_entry(key, entries[key]) for key in ordered]
lines.append('\\end{thebibliography}')
(ROOT / 'references_apa7.tex').write_text('\n\n'.join(lines) + '\n', encoding='utf-8')
print(f'Wrote {len(ordered)} cited references')
