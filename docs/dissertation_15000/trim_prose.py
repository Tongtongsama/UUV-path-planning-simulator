"""Remove prose that repeats tables, adjacent paragraphs, or chapter conclusions.

Applied only to the 15,000-word edition. The unabridged edition remains in
../dissertation. Every match is exact at the beginning of a paragraph so an
upstream revision cannot silently change what is removed.
"""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
TRIMS = {
    3: [
        'This chapter fixes the object of study.',
        'The task is a point-to-point transit',
        'The inputs of a run are therefore',
        'Two modelling decisions are stated here',
        'The two frames are connected by fixed transformations',
        'Three model layers coexist in the system',
        'The table is a projection.',
        'The system is assembled from four kinds of component',
        'These checks exist because each of them protects',
        'The gate is the component that turns these checks',
        'Two consequences of this design are worth stating.',
    ],
    4: [
        'This chapter describes how a known map',
        'Throughout, an implementation is named',
        'The formal closed loop has six stages.',
        'The two checks answer different questions.',
        'Two consequences are stated rather than hidden.',
        'A third construction is implemented but not used',
        'The window \\texttt{W}',
        'Two outputs are deliberately neutral.',
        'G12 is a separate implementation',
        'Two controller interfaces exist.',
    ],
    5: [
        'This chapter defines how the artefact is evaluated.',
        'The two backends answer different questions',
        'Table~\\ref{tab:ch5-1} states the claim',
        'Earlier development trials motivated',
        'The current is an experimental factor here',
        'Two rules govern the campaign.',
        'The rule matters for the time-varying demonstration.',
        'Table~\\ref{tab:ch5-3} gives the reporting template',
        'The input schedule for M5 and M6 is fixed:',
        'Three details matter for interpretation.',
        'R2 is a determinism check',
        'S4 is analysed descriptively.',
        'The design therefore compares outer-guidance systems',
        'The rule is what makes "opt-in" informative.',
        'The launch checks are three probes',
        'Two properties of this design deserve emphasis.',
        'Three reporting rules follow.',
        'A rejection is neither a pass nor a failure',
        'The last status carries a rule of its own.',
        'Two controls establish that a campaign was not retuned.',
        'The campaign supports verification claims:',
        'The current experiments deserve a specific boundary.',
        'The final limit is structural.',
        'The measures are fixed before the runs',
    ],
    6: [
        'The chapter is organised around four questions.',
        'The questions are ordered by cost.',
        'Before any navigation record can be interpreted',
        'Repeatability is a separate question from success',
        'The comparison with the Python tier is equally instructive',
        'The first is \\textbf{what an accepted record contains}',
        'One further reading of Table~\\ref{tab:ch6-2}',
        'The S4 ablation holds the vehicle',
        'The ablation above compares three treatments',
        'All five passed every acceptance check',
        'Table~\\ref{tab:ch6-6} puts the two records side by side.',
        'That is stronger than "it worked once"',
        'The methodological point is the one worth carrying forward.',
        'The counts are a distribution over a designed suite',
        'The sampled terminal approach is cleaner in structure',
        'Neither comparison needs an external baseline',
        'The second reading is the correct one.',
        'This is a mismatch between the schedule',
        'Two rows deserve emphasis.',
        'What remains outside the claim is equally clear.',
    ],
    7: [
        'This dissertation developed and evaluated a simulator',
        'The evidence also has limits within simulation.',
        'The study shows that a known-map UUV navigation task',
    ],
}

for chapter, starts in TRIMS.items():
    path = next(ROOT.glob(f'chapter{chapter}_*.tex'))
    text = path.read_text(encoding='utf-8')
    parts = re.split(r'(\n\s*\n)', text)
    removed = []
    kept = []
    for part in parts:
        stripped = part.strip()
        match = next((s for s in starts if stripped.startswith(s)), None)
        if match:
            removed.append(match)
        else:
            kept.append(part)
    if set(removed) != set(starts):
        raise SystemExit(f'{path.name}: unmatched starts {set(starts)-set(removed)}')
    path.write_text(''.join(kept), encoding='utf-8')
    print(f'{path.name}: removed {len(removed)} repeated paragraphs')
