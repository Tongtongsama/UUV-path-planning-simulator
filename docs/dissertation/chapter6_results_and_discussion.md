# 6 Results and Discussion

This chapter presents the experimental results and discusses their implications within each evidence tier. Interpretation follows the evaluation rules of Chapter 5, the fixed-configuration comparisons, and the distinct scopes of the two backends. No comparison with an external algorithm was designed or conducted.

The chapter is organised around four questions. §6.1 states them. §6.2 reports the implementation checks that must hold before any navigation result can be read. §6.3 answers the first question with the nominal matrix; §6.4 answers the second with the S4 path ablation; §6.5 answers the third with the single failure and its reproduction. §6.6 reports the two guidance comparisons, which sit outside the nominal matrix. §6.7 and §6.8 answer the fourth question from its two sides — the strong-current boundary and the measured-current demonstration. §6.9 collects the threats to validity and §6.10 states what the chapter establishes.

## 6.1 Four questions

| # | Question | Tier that answers it | What would falsify the answer |
|---|---|---|---|
| Q1 | What does the closed chain achieve within its stated scope? | 54-record nominal matrix, real backend | a failure localised to the controller or the model rather than the transport |
| Q2 | Why does a geometrically better path execute worse? | S4 A/B/C ablation, one run per variant | C improving tracking with the speed law unchanged |
| Q3 | At which layer did the single failure occur? | S1/F1/P4 record and an independent reproduction | an established initiating cause in dynamics or tracking |
| Q4 | Which current claims are not supported by the exposure actually delivered? | boundary cases and the joint tier | a measured dose equal to the nominal level over the mission window |

The questions are ordered by cost. Q1 needs the whole campaign, Q2 needs three runs, Q3 needs one record and one replication, and Q4 needs only a recomputation from records that already exist. They are also ordered by declining certainty: Q1 is a count, Q2 is a mechanism sketch, Q3 is a localisation without a first cause, and Q4 is a negative result about the design of two experiments rather than about the vehicle.

## 6.2 Implementation checks

Before any navigation record can be interpreted, the implementation must be shown to be the model that was specified. Table 6.1 reports the rules of §5.3 to §5.6 and their outcome. The measured values are regenerated from the archived acceptance records by the Chapter 6 table script; the rule labels follow Chapter 5.

**Table 6.1.** Implementation checks, summarised.

| Group | Rules | Outcome | Key measurement |
|---|---|---|---|
| Model | M1--M7 | met | pairing 7.5e-11 m; step refinement 2.7e-10 m; finite-step deviations 0.4% and 0.8% |
| Control | C1--C3 | met | speed settling 2.7 s; fault zeroing 0.05--0.30 s |
| Pose | R1 | met | coverage 1.00 across all 54 records |
| Repetition | R2 | met | maximum difference 5.1e-4 m; arrival difference zero |

The rule-by-rule table, with every criterion and its measured value, is in Appendix B.3.

Three readings of that table have to be resisted.

**The checks establish implementation, not physical truth.** M1, M3 and M7 check structure and algebra; M2 and M4 check behaviour against stated bounds; M5 and M6 compare two numerical realisations of the same equations. None of them compares the model against a vehicle. A reader who sees seven "met" entries has learned that the simulator computes what its specification says, and nothing more.

**M3 is a finite-step estimate, not an instantaneous derivative.** The reported accelerations are obtained from the change over a 0.05 s step, and the 1% tolerance is set accordingly. The deviations of 0.399% and 0.771% are consistent with finite-step approximation error; this check does not independently identify the solver's instantaneous derivative.

**M6 supports comparison between backends.** A Python matrix can screen a real-backend matrix only if the implementations agree over the tested model and input schedule. The observed F1 and F2 position differences, approximately 7.5e-11 m and 9.0e-11 m over 20 s, are very small. They support numerical pairing for those tested conditions; they do not prove equivalence for every trajectory or disturbance. Differences in later closed-loop results must therefore be examined against both transport and the limits of this pairing test.

The control rules come from separate no-current, obstacle-free benches rather than from the navigation records. C1 commands a speed step, C2 directly commands positive and negative pitch-reference steps to the allocated inner controller, and C3 injects three interruption types after the closed loop is active. The separate depth-step runs test the outer loop and do not replace C2. This separation avoids confounding controller step response with obstacle geometry, but it also means that a bench pass does not establish mission performance.

The archived inner-PID bench contains separate positive and negative 20° pitch-reference steps, so the literal C2 of §5.4 was executed. Both settle within the ±3° band in 2.1 s, have a final-five-second mean absolute pitch error of 0.229°, and overshoot by 0.997°; all are within the stated limits. These tests command the inner pitch reference directly, which is appropriate for a controller bench even though the navigation mission normally generates that reference from the depth and guidance layers. A separate ±2 m depth-step bench also exists, but it exercises the outer loop and is not substituted for C2.

## 6.3 The nominal matrix (Q1)

The real-backend matrix returned 53 accepted records out of 54: 44 of 45 distinct nominal entries and all nine repetitions. Eight of the nine scene–flow groups completed all five initial states; S1/F1 completed four. Every group still satisfied its group criterion, because that criterion required four of five initial states, a successful undisturbed case and no safety violation — it never required the whole group to pass. The record-by-record list, including the truncated values of the failed record, is in Appendix B.1.

**Figure 6.1.** Nominal real-backend outcomes by scene and current level. Cells count successful distinct initial states P0–P4, not the nine repeat runs; the 4/5 cell retains the original S1/F1/P4 failure.

**Table 6.2.** Nominal groups, successful entries and worst-case margins.

| Scene | Flow | Passed | Arrival (s) | Min clearance (m) | Largest RMS (m) | Largest max error (m) |
|---|---|---|---|---|---|---|
| S1 | F0 | 5/5 | 76.15–76.50 | 1.716 | 0.221 | 0.453 |
| S1 | F1 | 4/5 | 74.65–75.00 | 1.619 | 0.243 | 0.427 |
| S1 | F2 | 5/5 | 71.75–72.40 | 1.618 | 0.176 | 0.413 |
| S2 | F0 | 5/5 | 122.10–122.35 | 1.149 | 0.273 | 0.644 |
| S2 | F1 | 5/5 | 116.80–118.75 | 1.144 | 0.315 | 0.670 |
| S2 | F2 | 5/5 | 111.65–113.40 | 1.201 | 0.313 | 0.664 |
| S3 | F0 | 5/5 | 136.05–137.05 | 1.120 | 0.284 | 0.684 |
| S3 | F1 | 5/5 | 134.55–135.05 | 1.098 | 0.277 | 0.679 |
| S3 | F2 | 5/5 | 129.05–129.75 | 0.916 | 0.331 | 0.726 |

Ranges exclude the truncated S1/F1/P4 entry. Clearance is the minimum across the successful entries of the group; RMS and maximum error are the largest.

Repeatability is a separate question from success, and the real backend answers it more sharply than the Python tier does: the nine repetitions matched their reference runs step for step, with a maximum position difference of 5.1e-4 m and an arrival-time difference of zero in every group. The per-group detail, including matched step counts, is in Appendix B.2.

Two features of the nominal result matter more than its value, and they point in opposite directions.

The first is **what an accepted record contains**. A record passes only if the solver state stream is contiguous, the applied commands are reproducible by re-running the allocator, the pose stream mirrors the solver within 0.01 m and 1°, the watchdog never fired spuriously, the final commands are zero, and the processes exited without a native crash. The verdict is therefore a property of the chain, not of the trajectory. A mission that flies well but cannot prove its own transport is not a pass. That is why the present work can make a chain-level claim at all, and it is also why one transport fault removes a record whose recorded motion was entirely safe.

The second is **where the margin sits**. The worst successful clearance in the matrix is 0.916 m at S3/F2 against a 0.90 m threshold: only 0.016 m. Reporting "53 of 54" without that number would suggest a comfort the matrix does not contain. The nominal result is best read as *the frozen configuration completes this specified matrix, with one corner of it close to the safety boundary* — not as an estimate of reliability over unknown missions. The 54 records are a census of a fixed design and carry no sampling error; they admit no confidence interval and no significance test.

The comparison with the Python tier is equally instructive and is easy to misread. Python passed 54 of 54. The same controller, guide, planner and thresholds produced one fewer pass when the state arrived through a gateway and the motion was integrated by an external solver. The recorded failure is associated with feedback staleness and unsuccessful cleanup, rather than with a demonstrated tracking or collision violation. Chapter 5 anticipated that transport and shutdown would enter the real-backend verdict; the original matrix contains one such unsuccessful record.

One further reading of Table 6.2 deserves a sentence. Arrival time falls monotonically from F0 to F2 in every scene (S1: 76.15 → 71.75 s; S2: 122.10 → 111.65 s; S3: 136.05 → 129.05 s), and clearance falls with scene difficulty rather than with current. Both patterns are consistent with the current acting as a *disturbance the guide compensates for* rather than as an obstacle; they are not evidence of current tolerance, because the levels are small (§6.8).

## 6.4 Path processing is not execution (Q2)

The S4 ablation holds the vehicle, the guide, the controller, the allocator, the sampling and the thresholds fixed, and changes only the path processing. The three planned geometries are shown in Figure 5.4. The variants are the raw A* polyline (A), the same search followed by safe shortcutting and collinear removal (B), and B followed by quadratic corner rounding (C). All three passed their original checks; their executed behaviour differed by more than a factor of two in completion time.

**Table 6.3.** S4 planned geometry against executed behaviour.

| Variant | Planned length (m) | Largest discrete turn (°) | Planned clearance (m) | Arrival (s) | Executed clearance (m) | RMS (m) | Max error (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A raw A* | 18.485 | 45.000 | 1.803 | 132.90 | 1.630 | 0.195 | 0.533 |
| B safe shortcut | 17.207 | 40.299 | 1.526 | 52.45 | 1.565 | 0.084 | 0.222 |
| C B + rounding | 17.073 | 1.402 | 1.526 | 59.10 | 1.199 | 0.172 | 0.454 |

**Figure 6.2.** Target speed, bend preview and path error for the three S4 variants on a shared simulation-time axis. Dotted vertical lines mark each variant's arrival; the dashed 0.35 rad line is the guide's slowdown scale and the dashed 0.80 m line is the tracking limit.

The first contrast, A against B, is not about length. B is 6.9% shorter but arrives 60% sooner. Figure 6.2 shows why: A spends nearly the whole mission at the 0.12 m/s turn-speed floor of the frozen speed law, because its bend preview stays above the 0.35 rad slowdown scale for most of the run. Its mean target speed is 0.126 m/s against 0.330 m/s for B. A grid path with seventeen 45° turns does not merely add distance; it keeps the guide permanently in its slow regime. Shortcutting removes turns, and removing turns is what raises the speed.

The second contrast, C against B, is the more interesting one because it runs against the intuition that smoother is better. C is 0.78% shorter, its largest discrete turn falls from 40.3° to 1.4°, and its planned clearance is identical to B's. Yet it arrives 6.65 s later, its RMS error doubles (0.084 to 0.172 m), its maximum error doubles (0.222 to 0.454 m), and its executed clearance drops by 0.37 m.

The traces suggest where to look without proving it. The guide's speed request is a function of the bend over the next 2 m. Rounding a corner changes the geometry on which the bend is measured, so it changes the speed request, so it changes when the vehicle reaches the next corner and how much of that corner is still ahead when the slowdown begins. In Figure 6.2 the speed and bend traces of B and C differ precisely around the two turns, and C's error peak occurs in the central-obstacle region where its rounding is largest. The mechanism is consistent with the data; it is not a decomposition.

What the case can and cannot support must be stated precisely. It supports a methodological claim: **a geometric improvement is not a performance improvement when the guide's behaviour depends on the geometry it is given.** Any change to path processing must be evaluated with the downstream speed law in the loop, because path length and maximum turn are not proxies for the closed-loop outcome. It does not support a claim that rounding is harmful in general: there is one run per variant, no repetition, and no decomposition separating the effect of rounding from the effect of guide sampling and controller response on a slightly different reference. The honest statement is that C's rounding was not beneficial *in this case*, and that the traces identify the candidate mechanism for a controlled study that has not been run.

A third observation from the same table is worth keeping. C's executed clearance (1.199 m) is the smallest of the three, although its planned clearance equals B's (1.526 m). Execution delivered 0.37 m less than planned for C and 0.04 m more than planned for B. Planning clearance is a property of the polyline; executed clearance is a property of the trajectory the guide and controller actually produce. The gap between them is exactly what the acceptance rules measure, and it is why a planned value cannot be substituted for an executed one in any safety statement.

### 6.4.1 A fourth candidate: the 4 m terminal segment

The ablation above compares three treatments of the same A* result. A fourth candidate (D) changes the end of the path instead: after the safe shortcut, the final 4 m are replaced by a horizontal segment along +x, so the vehicle approaches the goal on a fixed axis rather than at whatever angle the search produced. The motive is the terminal phase — a fixed approach axis makes the braking geometry predictable and gives the capture policy a defined direction to settle along.

D was evaluated in two tiers. In Python, 18 records — three flows, five initial states and one repetition per flow — all passed their original checks, with arrivals of 60.75–61.25 s at F0, 60.40–61.10 s at F1 and 56.75–57.45 s at F2; clearances of 1.441–1.656 m; RMS of 0.131–0.278 m; and maximum error of 0.380–0.731 m. The repetition was exact: 1217, 1212 and 1135 matched steps for F0, F1 and F2, zero position, arrival-time and terminal-time differences, and byte-identical state files. Margins against the thresholds are 0.73–0.76 m of clearance, 0.07–0.10 m of RMS and 0.069 m of maximum error; actual pitch reached 72.4° against the 75° guard, with the reference still limited to 70°.

Five of these conditions were later run on the real backend as pilots -- F0/P0, F1/P0 and F2/P0, P2 and P4 -- and all five passed every acceptance check, including goal hold, state envelope, pose mirror, navigation coverage, zero-input termination and clean shutdown. The tightest maximum-error margin is 0.069 m at F2/P2, and the smallest clearance is 1.473 m at F1/P0; all five also agree with their Python counterparts to within 0.05 s of arrival, 0.02 m of clearance and 0.002 m of RMS. The five records are listed in Appendix B.4.2.

Two boundaries must travel with those five records. The five pilots are not an 18-case real matrix: they were chosen to cover the three flows and the tightest attitude and error cases, and they say nothing about the real-backend behaviour of the other thirteen Python records. And D's `F2` is not the `F2` of §6.8 — the pilots used the constant upward 0.05 m/s current, whereas the joint tier uses the v10 measured schedule, which is why the two F2 groups report arrivals of 56.80–57.50 s and 60.80–61.35 s for what looks like the same label. A reader comparing the tables without that sentence would conclude that the joint tier is slower for an unexplained reason; the reason is that the two tiers labelled the same flow differently.

D is therefore a planning candidate with 18 Python records and five real pilots. It is not part of the nominal matrix, its real evidence is a bounded pilot rather than a matrix, and it does not alter the 53/54 nominal result.

## 6.5 Localising the single failure (Q3)

One record failed, and it is worth more to the argument than its single count, because it is the only case in which the layers can be separated by their own evidence.

The record is S1/F1/P4: the single-baffle scene, the constant westward current, and the initial state offset by 0.10 m with +3° of pitch. It accumulated 270 valid solver transactions and stopped at 13.50 s of simulation time, when no new state arrived for more than 0.25 s of wall-clock time (Figure 6.3). The trial then reset the controller, attempted a zero-thrust command, and tore down the processes. The acceptance file records incomplete execution, failed cleanup, unconfirmed final zero thrust, and a native crash detected in the Gazebo log.

**Figure 6.3.** The original S1/F1/P4 record and its independent reproduction. The vertical line marks the last valid state at 13.50 s of simulation time; the watchdog interval that ended the run is measured in wall-clock time and cannot be drawn to scale on this axis.

Taking the layers in order:

- **Model and dynamics.** All 270 transactions are valid, the state envelope is respected throughout, and the solver's step is contiguous to 0.05 s. Nothing in the recorded motion suggests a numerical or dynamic failure.
- **Tracking and allocation.** At termination the clearance is 1.853 m, the RMS path error 0.045 m and the saturation fraction zero. The allocation, watchdog and pose-mirror checks pass. The layers that would indicate a control problem are the ones that passed.
- **Transport and shutdown.** These are the layers that failed: the state stream went stale, the process cleanup could not reach the multi-agent service, and the native crash appears in the Gazebo log.

The native crash deserves a note because it is easy to over-read. Its stack runs from `ruby_stop` through `exit` into the destructor of a websocket connection inside the physics-interface plugin, and it occurs *after* the plugin has logged a successful shutdown. It is a shutdown-time destructor fault, not a mid-mission solver crash, and it is downstream of the abort rather than its cause. The acceptance rule treats it as a failure regardless — correctly, because a record that cannot shut down cleanly cannot be audited — but it must not be read as evidence about the physics.

That leaves the initiating cause unidentified, and the record does not contain what would identify it. Two candidates remain. A host-level stall could have exceeded a wall-clock criterion with little headroom: at the measured real-time factor of about 0.75, the 0.25 s criterion corresponds to under four control steps, so a single scheduling or disk-flush interruption on a GUI-loaded host is sufficient to trip it. A transport defect could equally have stopped the stream. **Neither is established by the surviving files**, and the chapter does not choose between them.

**Table 6.4.** The failed record against its reproduction.

| Quantity | Original matrix record | Independent reproduction |
|---|---|---|
| Outcome | failed | passed |
| Arrival (s) | — | 74.85 |
| Valid control steps | 270 | 1496 of 1501 |
| Min clearance (m) | 1.853 at termination | 1.629 |
| RMS (m) | 0.045 at termination | 0.242 |
| Max error (m) | 0.071 at termination | 0.417 |
| Saturation fraction | 0.00 | 0.00 |
| Recorded cause | stale feedback > 0.25 s wall | — |

Table 6.4 puts the two records side by side. The reproduction narrows the question without answering it. The same condition was later run under the frozen configuration and reached the goal at 74.85 s with 1.629 m minimum clearance and 0.242 m RMS error, passing the full acceptance suite. Two facts about that number matter. It shows the condition is completable by the same configuration, which weakens any claim of intrinsic geometric or dynamic infeasibility. And it lands *inside* the arrival band of the four successful S1/F1 entries in the nominal matrix (74.65–75.00 s), with a clearance consistent with the group minimum of 1.619 m. The reproduction does not look like a marginal case rescued by luck; it looks like an ordinary member of the group.

That is stronger than "it worked once" and still not a diagnosis. The reproduction is a separately registered record; it does not replace the original, does not turn 53/54 into 54/54, and does not identify which component opened the failure chain. The correct reporting is a failure with a confirmed layer and an unconfirmed first cause, plus a replication showing that the layer is not always fatal.

The methodological point is the one worth carrying forward. A chain-level acceptance rule is expensive: it converts a transport or shutdown defect into a lost mission record. The cost is visible here as one record in fifty-four. The benefit is that no record in the campaign claims more than its files can prove.

## 6.6 Guidance and terminal strategies

Two comparisons sit outside the nominal matrix. Both were designed as paired arms on fixed suites, and both are reported in terms of what they can carry rather than what they appear to show.

The matched sixteen-scenario comparison changes the outer-guidance system and holds everything else fixed: the same inner loop, physics, current, thresholds, startup configuration and terminal-capture policy, and one shared A* and post-processing result per scenario, verified by a shared-input hash. The timed arm retains the position and depth outer loops and follows the sampled timed reference; the LOS arm replaces the outer loop with body-guidance commands from the frozen projection and lookahead configuration. Each arm was run twice.

**Table 6.5.** Matched sixteen-scenario guidance comparison, both arms, two repeats each.

| Terminal outcome | LOS arm | Timed arm |
|---|---:|---:|
| Success | 10 | 9 |
| Collision | 1 | 3 |
| Out of bounds | 2 | 2 |
| Capture failed | 2 | 1 |
| Startup failed | 1 | 1 |
| Timeout | 0 | 0 |
| Rate-envelope flag (diagnostic, not additive) | 4 | 3 |

The counts are a distribution over a designed suite, not an estimate of relative success probability, and the comparison does not isolate the presence of a time stamp. Because the LOS arm bypasses the outer loops while the timed arm does not, the difference between the arms is a difference between two guidance systems; a result in this table cannot be attributed to "a clock against no clock". What it can support is narrower and still useful: the LOS formulation, with the same inner loop and the same terminal policy, produced one more success and two fewer collisions on this suite, while also producing one more capture failure and one more rate-envelope flag. The suite is too small and too fixed to rank the two systems.

The sampled terminal approach is cleaner in structure because it is a single optional component switched on and off inside one guidance system. It moved the zero-current twelve-scenario suite from seven to ten successes by converting two capture failures and one timeout, with the two collisions unchanged.

**Table 6.6.** Terminal approach on the zero-current twelve-scenario suite. (a) Terminal outcomes. (b) Cost where both arms succeed.

**(a)**

| Outcome | Approach off | Approach on |
|---|---:|---:|
| Success | 7 | 10 |
| Capture failed | 2 | 0 |
| Timeout | 1 | 0 |
| Collision | 2 | 2 |
| Out of bounds | 0 | 0 |

**(b)**

| Case | Verdict, off → on | Arrival, off / on (s) |
|---|---|---:|
| Horizontal | success → success | 42.65 / 48.00 |
| Ascending | capture failed → success | 45.60 / 59.60 |
| Descending | capture failed → success | 45.60 / 59.60 |
| Initial pitch | success → success | 48.70 / 54.05 |

The unchanged collisions are the important part of the report: the candidate is credited with what it changed and not with what it did not. The second half of the table is equally important and is often omitted from such reports — where both arms succeed, the approach is slower, because the roll-out prediction delays the final descent and the braking phase adds time. A reader who saw only "7 to 10" would conclude that the candidate is free. It is not; it trades completion time for terminal feasibility, and on this suite the trade is favourable because three missions that previously failed now complete.

Neither comparison needs an external baseline to be meaningful, because each answers a question about this thesis's own design: whether the LOS formulation transfers to the closed loop, and whether a bounded predictive handoff helps at the terminal phase. Both were evaluated with the disabled arm required to reproduce the frozen baseline, which is what makes the attribution possible at all.

## 6.7 The strong-current boundary (Q4, first side)

Three upward currents stronger than F2 were run in Python at S2/P0: 0.10, 0.15 and 0.20 m/s. None passed. Because the Python cases failed, the gate refused to start the real backend for all three, so the boundary tier contains Python outcomes and gate decisions, and no real-backend strong-current result.

**Table 6.7.** Boundary cases: Python outcomes, real-backend status, and the two damping perturbations.

| Case | Python outcome | Real backend | RMS (m) | Max error (m) | Min clearance (m) | Saturation |
|---|---|---|---:|---:|---:|---:|
| U10, +0.10 m/s | arrived 116.60 s, failed RMS and max | refused by gate | 0.419 | 0.962 | above threshold | 0.00 |
| U15, +0.15 m/s | failed before arrival | refused by gate | prefix only | — | 0.898 | 0.00 |
| U20, +0.20 m/s | failed before arrival | refused by gate | prefix only | — | 0.892 | 0.00 |
| D80, damping ×0.8 | passed | passed, arrival 122.15 s | 0.237 | — | — | 0.00 |
| D120, damping ×1.2 | passed | passed, arrival 117.75 s | 0.344 | — | — | 0.00 |

**Figure 6.4.** Python boundary results: RMS path error and minimum swept clearance against their limits for the three strong-current cases and the two damping-scaled cases. RMS for U15 and U20 is computed on their truncated prefixes only.

Two readings of this table must be resisted. It does not show that more thrust would fix the problem: the saturation fraction is zero in all three strong-current cases, so the failures are tracking and clearance failures within the available control authority, not authority failures. A vehicle that never commands its limit but still misses the path is limited by the guide and the controller, not by the actuators. And the table does not show a real-backend strong-current outcome at all: the gate's refusal is the correct behaviour — a case that fails the reference model is not sent to a more expensive backend — but it means the plot is a statement about the Python model and about the gate, not about the external solver under strong current.

The two damping cases cut the other way and are worth reading against the same thresholds. Scaling every damping coefficient by 0.8 and by 1.2 both passed in Python and in the real backend, which is the only parameter-perturbation result in the campaign that reaches the real backend. But the ×1.2 case's real-backend RMS is 0.344 m against a 0.35 m limit — a margin of 0.006 m. That is a pass in the narrow sense and should be reported as such: the nominal result survived both perturbations, and one of them survived by a margin far smaller than the perturbation itself. Two points do not define a robustness envelope, and the boundary tier contains five samples, three of which never reached the real backend.

## 6.8 The S4 joint tier and factor dose (Q4, second side)

The joint tier contains three flows and 15 records per flow, with three runs per initial state P0–P4. The first collection had six runs per flow (P0–P4 plus one P0 repetition), and 27 subsequent records brought the total to 45. All 45 passed. The 18 matrix records are listed in Appendix B.5 and their doses in Appendix B.6.

**Table 6.8.** Joint tier by flow.

| Flow | Current | Records | Arrival (s) | Min clearance (m) | Largest RMS (m) |
|---|---|---|---|---|---|
| F0 | none | 15 | 60.80–61.30 | 1.518 | 0.153 |
| F1 | constant 0.05 m/s | 15 | 60.45–61.15 | 1.442 | 0.167 |
| F2 | v10 measured schedule | 15 | 60.80–61.35 | 1.518 | 0.153 |

The verdict is unambiguous and the interpretation is not. F0 and F2 are numerically almost identical — minimum clearances of 1.518 and 1.518 m, largest RMS of 0.153 and 0.153 m, arrival ranges overlapping to within 0.05 s — while F1, the constant current, differs by 0.076 m of clearance and 0.014 m of RMS. A reader who trusted the labels would conclude that the controller is insensitive to a measured current; a reader who recomputed the exposure would conclude that the measured current was never applied.

The second reading is the correct one. The v10 schedule is centred at 105 s with a 45 s half-width, while the S4 mission completes at about 61 s. Recomputing the exposure from the schedule gives a maximum of 3.5e-4 m/s inside the mission window: 0.7% of the 0.05 m/s level that F1 applies (Figure 5.3, which shows the prescribed curve against the observed window and is not redrawn here). The factor was configured, recorded, and effectively absent.

**Table 6.9.** Factor dose, one row per representative record.

| Record | Tier | Level (m/s) | Dose (m/s) | Ratio | Label |
|---|---|---|---|---|---|
| nominal/S1/F0/P0 | nominal | 0.000 | 0 | — | control |
| nominal/S1/F2/P0 | nominal | 0.050 | 0.05 | 1.000 | active |
| joint/S4/F1/P0 | joint | 0.050 | 0.05 | 1.000 | active |
| joint/S4/F2/P0 | joint | 0.050 | 0.000355 | 0.007 | inactive |

The consequence is narrow and unavoidable. The joint tier is valid evidence that the chain executes a mission under a recorded time-varying input, and valid evidence of repeatability at that input; the F0/F2 agreement is itself a sensitive demonstration that the chain reproduces a configuration to better than a millimetre. It is **not** evidence that the controller is robust to a measured current at its configured peak, because the configured peak never occurred inside the mission. The only current evidence that exercises a non-trivial flow is the constant-current F1 case of the nominal matrix, and a constant current tests the rejection of a constant bias, not the tracking of a time-varying disturbance.

This is a mismatch between the schedule and the mission duration, rather than evidence of a controller failure. A future, separately registered experiment could move the schedule's onset inside the mission window or lengthen the mission. The existing records are retained with their actual exposure. As formalised in §5.2.1, the interpretation of an environmental factor must follow the dose delivered during execution, rather than its configuration label alone.

## 6.9 Threats to validity

**Table 6.10.** Threats to validity and their mitigation.

| Threat | How it appears here | Mitigation | Residual risk |
|---|---|---|---|
| Construct | The measured quantity is an acceptance verdict, not mission utility | Verdict fixed before the runs and checked from raw records | A pass says nothing about operational value |
| Internal | Host load, shutdown races, wall-clock criteria | Chain-level acceptance; watchdog; raw-record recomputation | One record lost to this layer; first cause unknown |
| External | Three scenes, five initial states, three constant currents, one vehicle | Fixed matrix with explicit denominators | No population inference, no other vehicle, no sea state |
| Statistical | Deterministic runs, census not sample | Descriptive reporting only | Cannot rank variants statistically |
| Parameter | Synthetic, non-identified coefficients | Declared synthetic; two damping perturbations | No statement about a real vehicle |
| Control-scope interpretation | C2 is an inner pitch-reference step, while normal navigation derives pitch from guidance and depth | The archived positive and negative 20° C2 steps are reported separately from the outer-loop depth-step bench | Inner-loop success alone does not establish navigation performance |
| Reproducibility | Single host, single toolchain | Release chain, manifests, runtime inventory | Clean-environment build not verified |

Two rows deserve emphasis. The internal threat is not hypothetical: it removed one record, and §6.5 shows that the surviving files cannot distinguish a host stall from a transport defect. The control-scope row prevents the direct C2 pitch command from being mistaken for a full navigation test; Table 6.1 reports its measured settling, error and overshoot rather than only a verdict.

## 6.10 What the chapter establishes

**Table 6.11.** The four questions and their answers.

| # | Answer | Strength |
|---|---|---|
| Q1 | The frozen chain completes 44 of 45 distinct nominal conditions and all nine repetitions through the real backend, with one corner of the matrix inside 0.016 m of the safety threshold. | Count over a fixed design; no reliability estimate |
| Q2 | Path processing changes the closed loop through the guide's speed law, not only through geometry: B arrives 60% sooner than A at 6.9% shorter length, and C is shorter and smoother than B yet later and less accurate. | Mechanism supported by traces; one run per variant |
| Q3 | The single failure manifested as stale feedback and unsuccessful shutdown, without a recorded dynamic or tracking violation; its first cause is not established, and an independent reproduction reaches the goal inside the sibling arrival band. | Observed layer localised; cause open |
| Q4 | The strong-current boundary is a Python tracking and clearance result with real launches refused, and the measured-current demonstration was dosed at 0.7% of its nominal level. | Negative results about the design of two tests |

The contribution supported here is an evaluated planning–guidance–control–solver–observation chain using an external six-degree-of-freedom solver, with record admission conditioned on provenance, timing, allocation and shutdown checks. Each conclusion is limited to the tier that produced its evidence. The S4 path comparison and the measured-current dose analysis demonstrate why geometry and configuration labels alone are insufficient for closed-loop performance claims.

What remains outside the claim is equally clear. The parameters are synthetic and unidentified; the state is ground truth with no sensor, estimator or delay; the environment has simplified prescribed currents but no waves or shear; the vehicle is one model; and the transport layer has at least one open failure whose initiating cause is unknown. Within those boundaries the chapter can say what the chain does and where it stops. Further physical and transport claims require new evidence.

## Figure and table sources (production note, remove before submission)

The four figures called out in this chapter exist as paired PDF/PNG files and are regenerated by `scripts/dissertation_ch6_figures.py` from archived records. Figure numbers follow first appearance; the scene and current-definition figures of Chapter 5 are referenced rather than repeated.

| Item | File | Answers |
|---|---|---|
| Figure 6.1 | `figures/ch6_nominal_matrix.pdf` | Q1: where successes concentrate, and which cell holds the failure |
| Figure 6.2 | `figures/ch6_s4_guidance_comparison.pdf` | Q2: why the shorter, smoother path is slower |
| Figure 6.3 | `figures/ch6_s1f1p4_failure_reproduction.pdf` | Q3: where in the chain the run stopped |
| Figure 6.4 | `figures/ch6_boundary_python.pdf` | Q4: which failures are tracking-limited and which tests never delivered the current |
| Figure 5.3 | `figures/ch5_measured_current_window.pdf` | Q4: prescribed schedule against the observed window |
| Figure 5.4 | `figures/ch5_s4_path_variants.pdf` | Q2: the three planned S4 geometries |

Two caveats belong in captions rather than text. In Figure 6.3 the abscissa is simulation time, so the 0.25 s watchdog interval that ended the run cannot be drawn to scale. In Figure 6.4 the RMS bars for U15 and U20 describe truncated prefixes only.

Tables 6.1, 6.2, 6.3, 6.5, 6.10 and 6.11 are regenerated by `scripts/dissertation_ch6_tables.py` from per-trial acceptance files, archived audits and, for repeatability and dose, stepwise JSONL records; `chapter6_table_provenance.json` records the script and input hashes. Before submission, audit the remaining tables and prose against the same archive, review captions and figure placement, and remove this production note. The D candidate remains table-only in this draft.
