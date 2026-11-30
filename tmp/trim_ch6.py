import re

P = "docs/dissertation/chapter6_results_and_discussion.md"
s = open(P, encoding="utf-8").read()

# --- 1) Table 6.1 -> compact summary, full table to Appendix B.3 -------------
a = s.index("**Table 6.1.**")
b = s.index("Three readings of that table")
new1 = """**Table 6.1.** Implementation checks, summarised.

| Group | Rules | Outcome | Key measurement |
|---|---|---|---|
| Model | M1--M7 | met | pairing 7.5e-11 m; step refinement 2.7e-10 m; finite-step deviations 0.4% and 0.8% |
| Control | C1--C3 | met | speed settling 2.7 s; fault zeroing 0.05--0.30 s |
| Pose | R1 | met | coverage 1.00 across all 54 records |
| Repetition | R2 | met | maximum difference 5.1e-4 m; arrival difference zero |

The rule-by-rule table, with every criterion and its measured value, is in Appendix B.3.

"""
s = s[:a] + new1 + s[b:]

# --- 2) repeatability paragraph + Table 6.3 -> one sentence, detail to B.2 ---
a = s.index("Repeatability is a separate question from success")
b = s.index("Two features of that table matter")
new2 = """Repeatability is a separate question from success, and the real backend answers it more sharply than the Python tier does: the nine repetitions matched their reference runs step for step, with a maximum position difference of 5.1e-4 m and an arrival-time difference of zero in every group. The per-group detail, including matched step counts, is in Appendix B.2.

"""
s = s[:a] + new2 + s[b:]
s = s.replace("Two features of that table matter more than its value",
              "Two features of the nominal result matter more than its value")

# --- 3) Table 6.5 (D pilots) -> prose, records to Appendix B.4.2 -------------
a = s.index("Five of these conditions were later run on the real backend as pilots.")
b = s.index("Two boundaries must travel with that table.")
new3 = """Five of these conditions were later run on the real backend as pilots -- F0/P0, F1/P0 and F2/P0, P2 and P4 -- and all five passed every acceptance check, including goal hold, state envelope, pose mirror, navigation coverage, zero-input termination and clean shutdown. The tightest maximum-error margin is 0.069 m at F2/P2, and the smallest clearance is 1.473 m at F1/P0; all five also agree with their Python counterparts to within 0.05 s of arrival, 0.02 m of clearance and 0.002 m of RMS. The five records are listed in Appendix B.4.2.

"""
s = s[:a] + new3 + s[b:]
s = s.replace("Two boundaries must travel with that table.",
              "Two boundaries must travel with those five records.")

# --- 4) renumber remaining table captions sequentially -----------------------
counter = {"n": 0}


def repl(m):
    counter["n"] += 1
    return f"**Table 6.{counter['n']}.**"


s = re.sub(r"\*\*Table 6\.\d+\.\*\*", repl, s)
print("captions renumbered:", counter["n"])

# --- 5) fix in-text references after renumbering -----------------------------
s = s.replace("Table 6.6 puts the two records side by side",
              "Table 6.4 puts the two records side by side")

open(P, "w", encoding="utf-8").write(s)
print("rewritten")
