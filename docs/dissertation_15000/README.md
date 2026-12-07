# NTU dissertation: 15,000-word edition

The unabridged manuscript remains at `../dissertation/`. This directory is a separate, self-contained edition. Its `main.tex` compiles with the Codex desktop LaTeX compiler.

## Word count

Run `python word_count.py` here or from the repository root. The same script gives 19,727 words for the original Abstract and Chapters 1–7 and 14,651 for this edition (7 December 2026 revision). It includes the Abstract and headings, and excludes figure/table contents and captions, displayed equations, appendices, bibliography, front matter and citations. The 15,000-word rule in the WKWSCI Dissertation Guide excludes tables, figures and appendices. Because the guide does not provide a counting program, the result is a reproducible TeX-aware count, not a school-issued certificate. The 349-word margin is retained for minor edits or counting differences; a Word-style count that also counts numerals is roughly 14,939, so further prose additions should be offset by cuts. `word_count.py` requires `pylatexenc`.

The compact edition removes repeated chapter roadmaps, table restatements and duplicated interpretation, while keeping the numerical acceptance tables, figures, model equations, planning and control formulas, all 54 nominal records in Appendix B, and the limitations of each evidence tier. `trim_prose.py` records the paragraph-level cuts from the unabridged edition; it is an editorial record, not a script to rerun on this already-trimmed copy. `audit.py` compares numbered environments with `../dissertation/`; it skips that comparison when the unabridged directory is absent and records the intentional table/equation corrections in `KNOWN_ENVIRONMENT_EDITS`.

## References

`references_apa7.tex` contains the 32 sources cited in the body. It was generated from the 48-entry BibTeX source by `build_references.py`, formatted for APA 7 author lists, ordering, year, sentence-case titles, journal/volume/issue, book/publisher and DOI URL. The manuscript uses `natbib` author-year citations and a manual bibliography because the desktop compiler has no Biber executable for `biblatex-apa`. Before submission, check the spelling, proceedings details and article numbers against publisher records. Rerun `python build_references.py` after changes to the citations or `.bib` file.

## Front matter to complete

- The cover uses the supplied MSc in Computer Control & Automation, matriculation number G2507017C and 2026. Confirm the year again if final submission moves.
- `declaration_statements_20261130.pdf` is embedded as three original PDF pages, preserving the student signatures and AI-use disclosure. **Page 2 (Supervisor Declaration) currently has no visible supervisor signature or date**; replace this PDF with the completed version before submission. The supplied form should also be checked against EEE instructions.
- Check the wording of Acknowledgements. The current one-sentence draft mentions only the named supervisor.
- Review the compiled title page, table of contents, figure/table lists, wide tables and bibliography in the editor's PDF preview.

The bibliography precedes the appendices. Page numbers are printed in the footer (`plain` style); no running header is used. Confirm this layout against EEE guidance.

**School-specific caution:** The earlier 15,000-word and front-matter checklist was drawn from WKWSCI materials, but this candidate is in NTU's School of Electrical and Electronic Engineering. The 14,651-word edition meets that conservative target; WKWSCI's detailed formatting and submission procedures should not be treated as EEE rules without checking EEE's own instructions.
