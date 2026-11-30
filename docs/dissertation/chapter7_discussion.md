> **Superseded.** This standalone draft was merged into
> [`chapter6_results_and_discussion.md`](chapter6_results_and_discussion.md), where the
> Discussion sections are interleaved with the corresponding Results sections. Keep this
> file only as a record of the separate chapter-7 layout; do not edit both.

# 7 Discussion

This chapter interprets the results of Chapter 6 and introduces no new runs. Its argument is deliberately internal: it is built from the pre-registered acceptance rules of Chapter 5, from paired comparisons that hold the configuration fixed, from the records of failure, and from the stated boundary between the two backends. No external algorithm is used as a reference point, because none of the comparisons in this campaign was designed as a race against another method; each was designed to isolate one factor inside a frozen chain.

The chapter is organised around four questions, stated in §7.1. Each is answered by one figure and one line of evidence, and each answer is qualified by what its evidence tier cannot support. §7.2 to §7.5 take the questions in turn, §7.6 collects the threats to validity, and §7.7 states what the dissertation claims and what it does not.

## 7.1 Four questions, and the evidence that can answer them

The results of Chapter 6 support four questions and no more.

| # | Question | Evidence tier | What would falsify the answer |
|---|---|---|---|
| Q1 | What does the closed chain achieve within its stated scope? | 54-record nominal matrix, real backend | a failure that localises to the controller or the model rather than the transport |
| Q2 | Why does a geometrically better path execute worse? | S4 A/B/C ablation, one run per variant | C improving tracking while leaving the speed law unchanged |
| Q3 | At which layer did the single failure occur? | S1/F1/P4 record plus an independent reproduction | an established initiating cause in dynamics or tracking |
| Q4 | Which current claims are not supported by the exposure actually delivered? | boundary cases and the joint tier | a measured dose equal to the nominal level over the mission window |

The questions are ordered by how much they cost to answer. Q1 needs the whole campaign; Q2 needs three runs; Q3 needs one record and one replication; Q4 needs a recomputation from records that already exist. That ordering is also the order in which the answers become less certain: Q1 is a count, Q2 is a mechanism sketch, Q3 is a localisation without a first cause, and Q4 is a negative result about the design of an experiment rather than about the vehicle.

## 7.2 What the chain establishes, and what the count is not (Q1)

The real-backend matrix returned 53 accepted records out of 54: 44 of 45 distinct nominal entries and all nine repetitions (Figure 7.1). Eight of the nine scene–flow groups completed all five initial states; S1/F1 completed four. Every group still satisfied the group criterion, because that criterion required four of five initial states, a successful undisturbed case and no safety violation — it never required the whole group to pass.

**Figure 7.1.** Nominal real-backend outcomes by scene and current level. Cells count successful distinct initial states P0–P4, not the nine repeat runs; the 4/5 cell retains the original S1/F1/P4 failure.

Two features of that count matter more than its value.

The first is what a record contains. A record is accepted only if the solver state stream is contiguous, the applied commands are reproducible by re-running the allocator, the pose stream mirrors the solver within 0.01 m and 1°, the watchdog never fired spuriously, the final commands are zero, and the processes exited without a native crash. The acceptance verdict is therefore a property of the **chain**, not of the trajectory. A mission that flies well but cannot prove its own transport is not a pass. This is the reason the present work can make a chain-level claim at all, and it is also the reason a single transport fault removes a record whose recorded motion was entirely safe.

The second is where the margin sits. The worst successful clearance in the matrix is 0.916 m at S3/F2, against a 0.90 m threshold: a margin of 0.016 m, smaller than the discretisation of the underlying trajectory. Reporting "53 of 54" without that number would suggest a comfort that the matrix does not contain. The nominal result should be read as *the frozen configuration completes this specified matrix, with one corner of it close to the safety boundary*, and not as an estimate of reliability over unknown missions. The 54 records are a census of a fixed design; they carry no sampling error and therefore no confidence interval.

The comparison with the Python matrix is equally instructive. Python passed 54 of 54. The same controller, guide, planner and thresholds produced one fewer pass when the state arrived through a gateway and the motion was integrated by an external solver. The difference between the two matrices is therefore not a difference in control quality; it is the cost of the transport and shutdown layer becoming part of the acceptance verdict. Chapter 5 anticipated exactly this in Table 5.1, and the campaign confirms it in the only way that matters: by losing one record to that layer.

## 7.3 Geometry is not execution (Q2)

The S4 ablation holds the vehicle, the guide, the controller, the allocator, the sampling and the thresholds fixed, and changes only the path processing. The three planned geometries are shown in Figure 5.4. The variants are the raw A* polyline (A), the same search followed by safe shortcutting and collinear removal (B), and B followed by quadratic corner rounding (C). All three passed their original checks. Their executed behaviour differed by more than a factor of two in completion time.

| Variant | Planned length (m) | Largest discrete turn (°) | Arrival (s) | Executed clearance (m) | RMS (m) | Max error (m) |
|---|---:|---:|---:|---:|---:|---:|
| A raw A* | 18.485 | 45.000 | 132.90 | 1.630 | 0.195 | 0.533 |
| B safe shortcut | 17.207 | 40.299 | 52.45 | 1.565 | 0.084 | 0.222 |
| C B + rounding | 17.073 | 1.402 | 59.10 | 1.199 | 0.172 | 0.454 |

**Figure 7.2.** Target speed, bend preview and path error for the three S4 variants on a shared simulation-time axis. Dotted vertical lines mark each variant's arrival; the dashed 0.35 rad line is the guide's slowdown scale and the dashed 0.80 m line is the tracking limit.

The first contrast, A against B, is not about length at all. B is 6.9% shorter, but it arrives 60% sooner. Figure 7.2 shows why: A spends nearly the whole mission at the 0.12 m/s turn-speed floor of the frozen speed law, because its bend preview stays above the 0.35 rad slowdown scale for most of the run. Its mean target speed is 0.126 m/s, against 0.330 m/s for B. A grid path with seventeen 45° turns does not merely add distance; it keeps the guide permanently in its slow regime. Shortcutting removes turns, and removing turns is what raises the speed.

The second contrast, C against B, is the more interesting one because it runs against the intuition that smoother is better. C is shorter by 0.78%, its largest discrete turn falls from 40.3° to 1.4°, and its planned clearance is identical. Yet it arrives 6.65 s later, its RMS error doubles (0.084 to 0.172 m), its maximum error doubles (0.222 to 0.454 m), and its executed clearance drops by 0.37 m.

The traces suggest where to look, without proving it. The guide's speed request is a function of the bend over the next 2 m. Rounding a corner changes the geometry that the bend is measured on, so it changes the speed request, so it changes when the vehicle arrives at the next corner and how much of the corner is still ahead when the slowdown begins. In Figure 7.2 the speed and bend traces of B and C differ precisely around the two turns, and C's error peak occurs in the central-obstacle region where its rounding is largest. The mechanism is therefore consistent with the data: rounding altered the speed plan as well as the path.

What this case can and cannot support has to be stated carefully. It supports a methodological claim: **a geometric improvement is not a performance improvement when the guide's behaviour depends on the geometry it is given.** Any change to path processing must be evaluated with the downstream speed law in the loop, because path length and maximum turn are not proxies for the closed-loop outcome. It does not support a claim that rounding is harmful in general: there is one run per variant, no repetition, and no decomposition that separates the effect of rounding from the effect of guide sampling and controller response on a slightly different reference. The honest statement is that C's rounding was not beneficial *in this case*, and that the traces identify the candidate mechanism for a future controlled study.

A third observation from the same table is worth keeping. C's executed clearance (1.199 m) is the smallest of the three, even though its planned clearance equals B's. The plan certified 1.526 m for both; execution delivered 0.37 m less for C. Planning clearance is a property of the polyline; executed clearance is a property of the trajectory that the guide and controller actually produce. The gap between the two is what the acceptance rules of Chapter 5 measure, and it is why the planned value cannot be substituted for the executed one in any safety statement.

## 7.4 Localising the failure (Q3)

One record failed, and it is worth more to the argument than its single count suggests, because it is the only case in the campaign where the layers can be separated by their own evidence.

The record is S1/F1/P4: the single-baffle scene, the constant westward current, and the initial state offset by 0.10 m with +3° of pitch. It accumulated 270 valid solver transactions and then stopped at 13.50 s of simulation time, when no new state arrived for more than 0.25 s of wall-clock time (Figure 7.3). The trial then reset the controller, attempted a zero-thrust command, and tore down the processes. The acceptance file records incomplete execution, a failed cleanup, an unconfirmed final zero thrust, and a native crash detected in the Gazebo log.

**Figure 7.3.** The original S1/F1/P4 record and its independent reproduction. The vertical line marks the last valid state at 13.50 s of simulation time; the watchdog interval that ended the run is measured in wall-clock time and cannot be drawn to scale on this axis.

Taking the layers in order:

- **Model and dynamics.** All 270 transactions are valid, the state envelope is respected throughout, and the solver's step is contiguous to 0.05 s. Nothing in the recorded motion suggests a numerical or dynamic failure.
- **Tracking and allocation.** At termination the clearance is 1.853 m, the RMS path error 0.045 m and the saturation fraction zero. The allocation and watchdog checks pass. The layers that would indicate a control problem are the ones that passed.
- **Transport and shutdown.** These are the layers that failed: the state stream went stale, the process cleanup could not reach the multi-agent service, and the native crash appears in the Gazebo log.

The native crash deserves a note because it is easy to over-read. Its stack runs from `ruby_stop` through `exit` into the destructor of a websocket connection inside the physics-interface plugin, and it occurs *after* the plugin has logged a successful shutdown. It is a shutdown-time destructor fault, not a mid-mission solver crash, and it is downstream of the abort rather than its cause. The acceptance rule treats it as a failure regardless — correctly, because a record that cannot shut down cleanly cannot be audited — but it should not be read as evidence about the physics.

That leaves the initiating cause unidentified, and the record does not contain what would identify it. The candidate explanations are a host-level stall that exceeded a wall-clock criterion with little headroom, and a transport defect that stopped the stream. The first is quantitatively plausible: at the measured real-time factor of about 0.75, the 0.25 s criterion corresponds to under four control steps, so a single scheduling or disk-flush interruption on a GUI-loaded host is sufficient to trip it. The second is equally consistent with the surviving files. **Neither is established by the record**, and the dissertation does not choose between them.

The independent reproduction narrows the question without answering it. The same condition was later run under the frozen configuration and reached the goal at 74.85 s with 1.629 m minimum clearance, 0.242 m RMS error and zero saturation, passing the full acceptance suite. Two facts about that number matter. It shows that the condition is completable by the same configuration, which weakens any claim of intrinsic geometric or dynamic infeasibility. And it lands *inside* the arrival band of the four successful S1/F1 entries in the nominal matrix (74.65–75.00 s), with a clearance consistent with the group minimum. The reproduction does not look like a marginal case rescued by luck; it looks like an ordinary member of the group.

That is a stronger statement than "it worked once", and still not a diagnosis. The reproduction is a separate, separately registered record; it does not replace the original, does not turn 53/54 into 54/54, and does not identify which component opened the failure chain. The correct reporting is a failure record with a confirmed layer and an unconfirmed first cause, plus a replication that shows the layer is not always fatal.

The methodological point is the one worth carrying forward. A chain-level acceptance rule is expensive: it converts a transport or shutdown defect into a lost mission record, and it removes the temptation to report a trajectory whose provenance cannot be checked. The cost is visible here as one record in fifty-four. The benefit is that no record in the campaign claims more than its files can prove.

## 7.5 What the current experiments can and cannot support (Q4)

The current results are the place where the campaign's own design, rather than the vehicle, limits the conclusion. Two separate issues appear: a boundary that was tested but refused at the real backend, and a demonstration whose factor was nominally present but practically absent.

**Boundary tests.** Three upward currents stronger than F2 were run in Python: 0.10, 0.15 and 0.20 m/s. None passed. At 0.10 m/s the vehicle arrived at 116.60 s but its RMS error (0.419 m) and maximum error (0.962 m) exceeded their limits. At 0.15 and 0.20 m/s the minimum swept clearance fell to 0.898 and 0.892 m before arrival. The saturation fraction was zero in all three cases (Figure 7.4).

**Figure 7.4.** Python boundary results: RMS path error and minimum swept clearance against their limits for the three strong-current cases and the two damping-scaled cases. RMS for U15 and U20 is computed on their truncated prefixes only.

Two readings of that figure must be resisted. It does not show that more thrust would fix the problem: the allocator was never saturating, so the failures are tracking and clearance failures within the available control authority, not authority failures. And it does not show a real-backend strong-current outcome at all: because the Python cases failed, the gate refused to start the real backend for all three, and the rejection is recorded as a gate decision. The plot is therefore a statement about the Python reference model and about the gate's behaviour, not about the external solver under strong current.

The two damping cases cut the other way. Scaling all damping coefficients by 0.8 and by 1.2 both passed in Python and in the real backend, with arrivals of 122.15 s and 117.75 s. But the 1.2 case's real-backend RMS was 0.344 m against a 0.35 m limit — a margin of 0.006 m. That is a pass in the narrow sense, and it should be reported as such: the nominal result survived those two parameter perturbations, and one of them survived by a margin far smaller than the perturbation itself. Two points do not define a robustness envelope.

**Factor dose.** The second issue is more consequential because it affects the largest record set in the campaign. The joint S4 tier reports 45 of 45 records passing, with 18 nominal entries and 27 repetitions. F0 is no current, F1 is a constant current, and F2 is the v10 measured schedule. But the v10 schedule is centred at 105 s with a 45 s half-width, while the S4 mission completes at about 61 s. Recomputing the exposure from the schedule gives a maximum of 3.5e-4 m/s inside the mission window: 0.7% of the 0.05 m/s level that F1 applies (Figure 5.3, which shows the prescribed curve against the observed window and is not redrawn here).

The consequence is narrow and unavoidable. The joint tier is valid evidence that the chain executes a mission under a recorded time-varying input, and it is valid evidence of repeatability at that input. It is **not** evidence that the controller is robust to a measured current at its configured peak, because the configured peak never occurred inside the mission. The only current evidence that exercises a non-trivial flow is the constant-current F1 case in the nominal matrix, and a constant current tests the rejection of a constant bias, not the tracking of a time-varying disturbance.

This is a design error in the experiment, not in the implementation, and its correction is cheap: move the schedule's onset inside the mission window, or lengthen the mission past the onset. It is reported as a limitation rather than repaired, because repairing it would mean replacing records. The general lesson is the one now formalised in §5.2.1: a factor must be reported by the dose it delivered, not by the label of its configuration.

## 7.6 Guidance and terminal strategies: what the comparisons can carry

Two further comparisons sit outside the nominal matrix, and both are worth stating in terms of what they can carry rather than what they appear to show.

The matched sixteen-scenario comparison returned 10 successes for the LOS arm against 9 for the timed arm, with collision counts of 1 and 3, capture failures of 2 and 1, and equal startup and out-of-bounds counts. The two arms share the inner loop, the physics, the current, the thresholds and the terminal-capture policy, but they do not share the outer structure: the timed arm retains the position and depth loops, while the LOS arm replaces them with body-guidance commands. The comparison is therefore between two outer-guidance systems, and the difference cannot be attributed to the presence of a time stamp. With sixteen fixed scenarios and two arms, the result is a distribution of outcomes over a designed suite, not an estimate of relative success probability.

The sampled terminal-approach comparison is cleaner in structure and narrower in scope. It moved a zero-current twelve-scenario suite from 7 to 10 successes by converting two capture failures and one timeout, with two collisions unchanged, and several successful cases taking longer. The unchanged collisions are the important part of the report: the candidate is credited with what it changed and not with what it did not.

Neither comparison needs an external baseline to be meaningful, because each answers a question about the thesis's own design: whether the LOS formulation transfers to the closed loop, and whether a bounded predictive handoff helps at the terminal phase. Both were evaluated as paired arms on fixed suites with the disabled arm required to reproduce the frozen baseline, which is what makes the attribution possible at all.

## 7.7 Threats to validity

| Threat | How it appears here | Mitigation in this work | Residual risk |
|---|---|---|---|
| Construct | The measured quantity is an acceptance verdict, not a mission utility | Verdict defined before the runs and checked from raw records | A pass is not a statement about operational value |
| Internal | Host load, shutdown races, wall-clock criteria | Chain-level acceptance; watchdog; raw-record recomputation | One record was lost to this layer; the initiating cause is unknown |
| External | Three scenes, five initial states, three constant currents, one vehicle | Fixed matrix with explicit denominators | No population inference, no other vehicle, no sea state |
| Statistical | Deterministic runs, census not sample | Descriptive reporting only; no p-values | Cannot rank variants statistically |
| Parameter | Synthetic, non-identified coefficients | Declared synthetic throughout; two damping perturbations | No statement about a real vehicle |
| Reproducibility | Single host, single toolchain, clean build not verified | Release chain, manifests, runtime inventory | Portability remains open |

Two rows deserve emphasis. The *internal* threat is not hypothetical: it removed one record, and the analysis in §7.4 shows that the surviving files cannot distinguish a host stall from a transport defect. The *external* threat is structural rather than incidental: the campaign was designed to compare configurations inside one vehicle model, and every result in Chapter 6 inherits that boundary. Neither threat is a defect of execution; both are limits of what a simulator-only campaign can establish, and both are stated in Chapter 5 before the results are read.

## 7.8 What the dissertation claims

The four questions of §7.1 can now be answered in one place, with the strength of each answer made explicit.

| # | Answer | Strength |
|---|---|---|
| Q1 | The frozen chain completes 44 of 45 distinct nominal conditions and all nine repetitions through the real backend, with one corner of the matrix inside 0.016 m of the safety threshold. | Count over a fixed design; no reliability estimate |
| Q2 | Path processing changes the closed loop through the guide's speed law, not only through geometry: B arrives 60% sooner than A at 6.9% shorter length, and C is shorter and smoother than B yet later and less accurate. | Mechanism supported by traces; single run per variant |
| Q3 | The single failure is a transport and shutdown failure, not a dynamic or tracking failure; its first cause is not established, and an independent reproduction reaches the goal inside the sibling arrival band. | Layer localised; cause open |
| Q4 | The strong-current boundary is a Python tracking and clearance result with real launches refused, and the measured-current demonstration was dosed at 0.7% of its nominal level. | Negative results about the design of the tests |

The contribution this supports is not a better planner or a better controller than some published alternative; the campaign was never designed as such a comparison. It is a demonstrated chain with three properties that are hard to obtain together: it closes a planning–guidance–control–solver–observation loop through an external six-degree-of-freedom solver; it admits a record only when the record can prove its own provenance, timing, allocation and shutdown; and it bounds each claim to the tier that produced it. The two negative results — a smoother path that executes worse, and a measured-current run that delivered almost no current — are part of that contribution rather than embarrassments to it, because they are the cases in which the discipline of the design prevented an unsupported claim.

What remains outside the claim is equally clear. The parameters are synthetic and unidentified; the state is ground truth with no sensor, estimator or delay; the environment is flat, still and free of shear; the vehicle is one model; and the transport layer has at least one open defect whose initiating cause is unknown. Within those boundaries the dissertation can say what the chain does, where it stops, and why; beyond them it cannot, and Chapter 8 states what would be required to move each boundary outward.

## Figure sources (production note, remove before submission)

The four figures called out in this chapter exist as paired PDF/PNG files and are regenerated by `scripts/dissertation_ch6_figures.py` from archived records. Numbers follow the order of first appearance in this chapter; no figure is drawn twice, and the scene and current-definition figures of Chapter 5 are referenced rather than repeated.

| Figure | File | Answers |
|---|---|---|
| 7.1 | `figures/ch6_nominal_matrix.pdf` | Q1: where the successes are concentrated, and which cell holds the one failure |
| 7.2 | `figures/ch6_s4_guidance_comparison.pdf` | Q2: why the shorter, smoother path is slower |
| 7.3 | `figures/ch6_s1f1p4_failure_reproduction.pdf` | Q3: where in the chain the run stopped |
| 7.4 | `figures/ch6_boundary_python.pdf` | Q4: which failures are tracking-limited and which tests never delivered the current |

Two figure-level caveats belong in the captions rather than the text. In Figure 7.3 the abscissa is simulation time, so the 0.25 s watchdog interval that ended the run cannot be drawn to scale. In Figure 7.4 the RMS bars for U15 and U20 describe truncated prefixes only, because those missions did not arrive.

