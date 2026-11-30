# 5 Evaluation Methodology

This chapter defines how the artefact is evaluated. It states the research design and what each backend can establish (§5.1), the frozen nominal matrix (§5.2), the model, control, navigation and repeatability rules (§5.3–§5.6), the comparison protocols — the planning ablation, the matched guidance comparison, the optional-candidate arms and the joint tier (§5.7) — the boundary cases and their preregistration (§5.8), the provenance and gate that admit a run to the record (§5.9), the measures and analysis rules (§5.10), and the boundary between verification and physical validation (§5.11). Results belong to Chapter 6; this chapter fixes only what would count as a result.

## 5.1 Research design and the two backends

The evaluation uses two backends of the same synthetic model. The Python backend integrates the longitudinal reference equations of §3.3 with a fixed-step RK4 at 0.05 s and runs the whole chain in one process. The real backend runs the same mission against LOTUSim, Gazebo and xdyn, with the six-degree-of-freedom model of Appendix A and the transport of §3.6; the controller and allocator are the same code, but the state arrives through the gateway and the motion is integrated by the external solver.

The two backends answer different questions, and neither substitutes for the other. The Python matrix establishes that the method, as specified, works under the reference model, deterministically and without transport effects. It is the precondition for the real matrix: a case that fails in Python cannot be attributed to the transport or to the solver, and is not run on the real backend. The real matrix establishes that the same method closes through the actual solver, the real attitude, the gateway and the applied-command path. It does not establish physical validity: the parameters are synthetic, the state is ground truth, and the world contains no waves, no wind and no measured current.

Table 5.1 states the claim that each backend can and cannot support. The distinction is used throughout Chapter 6: a result from the Python matrix is never presented as a real-backend result, and a real-backend result is never presented as evidence about a physical vehicle.

**Table 5.1.** What each backend can establish.

| Backend | Integrates | Supports | Does not support |
|---|---|---|---|
| Python reference | 3-DOF reference equations, RK4, 0.05 s | Method validity under the reference model; determinism; fast pre-screening | Six-degree-of-freedom behaviour; transport; GUI |
| Real (LOTUSim + Gazebo + xdyn) | 6-DOF model, external solver, gateway | Closed loop through the actual solver and transport; applied-command evidence | Physical validation; sea-trial behaviour; arbitrary currents |

The design is a fixed campaign, not an adaptive experiment. The matrix, the thresholds and the analysis rules are frozen before the real runs start; the source, configuration, runtime and evidence index are sealed into one release hash; and the real backend is not allowed to start unless the gate of §5.9 admits the launch. A case that fails is retained and reported; it is never replaced by a rerun, and a failure is never reclassified as a difficult case after the fact.

## 5.2 The frozen nominal matrix

The nominal matrix is three scenes × three current levels × five initial states, plus one repetition of the undisturbed initial state in every group. That is 45 nominal cases and 9 repetitions, 54 records in total. The scenes are S1 (single baffle), S2 and S3 (the two double-baffle geometries), all inside the boundary `[0, 20] × [−20, 0]`, with start `(2, −10)` and goal `(18, −10)`. The current levels are F0 (0, 0), F1 (−0.05, 0) and F2 (0, +0.05) m/s. The initial states are P0 (no perturbation), P1 (z +0.10 m, pitch +3°), P2 (z −0.10 m, pitch −3°), P3 (x +0.10 m, pitch −3°) and P4 (x −0.10 m, pitch +3°).

The three scenes are all part of the formal design. S1 contains one rectangular baffle extending upward from the lower boundary. S2 has two alternating baffles, forcing a change from an upper passage to a lower passage. S3 retains the alternating layout but extends the first baffle higher and the second lower, increasing the required vertical transition. The obstacle extents are S1: `[9,10,−20,−8]`; S2: `[6,7,−20,−7]` and `[13,14,−13,0]`; S3: `[6,7,−20,−5.5]` and `[13,14,−14.5,0]`, in metres as `[x_min,x_max,z_min,z_max]`. This progression supplies three distinct geometric demands under one nominal controller configuration. It is not a claim that S3 alone measures overall performance, or that difficulty rises monotonically for every initial state and current. Chapter 6 reports each scene × current group separately before giving aggregate counts.

![Frozen S1–S3 scene geometries](figures/ch5_nominal_scenes.png)

Earlier development trials motivated the frozen configuration but are not members of this matrix. They may explain why G12 was selected, provided their outcomes are labelled as screening evidence and are not combined with the formal 54-record denominator. The S4 A/B/C path comparison and boundary tests are also separate evidence tiers.

The current is an experimental factor here, not a new force model: Chapter 3 defines its entry through relative-water velocity. F0 is the zero-current control; F1 is a westward horizontal current; F2 is an upward vertical current. Each scene and initial state is paired across the three levels with the same path-construction rule, G12 parameters, controller gains, actuator limits and acceptance thresholds. No flow-specific retuning is permitted. This design isolates the effect of the prescribed flow level within the synthetic model; it does not represent a varying ocean current field.

![Nominal F0, F1 and F2 current vectors](figures/ch5_nominal_currents.png)

The matrix is frozen in a preregistration record that lists, in order, the 54 entries; the configuration; the source hash; the scenes, currents and initial states; the thresholds; the repeat limits; and the campaign provenance, including that every run is fresh, no prior trial is reused, and the maximum number of trials is 54. The record is checked against the live configuration before the gate admits a launch, and against the saved matrix after the runs.

Table 5.2 states the structure. The repetition is not a robustness sample: it is a determinism check, and it is analysed as a repeatability pair, not as an extra case.

**Table 5.2.** Nominal matrix.

| Factor | Levels | Count |
|---|---|---|
| Scene | S1, S2, S3 | 3 |
| Current | F0, F1, F2 | 3 |
| Initial state | P0–P4 | 5 |
| Nominal cases | 3 × 3 × 5 | 45 |
| Repetitions | P0 repeated once per scene × current | 9 |
| Records | 45 + 9 | 54 |

Two rules govern the campaign. First, the same controller, guidance and planning configuration is used in every cell; the current is the only environmental variable, and the three levels are not tuned separately. Second, when the initial state changes, the route is regenerated by the same deterministic construction from the new start; a route is never transplanted from P0, and a repeat must reproduce the route of its own case, not merely the verdict.

### 5.2.1 Factor efficacy and dose reporting

An environmental factor must be reported by the magnitude it actually delivered while the closed loop was running, not by the label of its configuration. For a current level the dose of record *k* is

```
d_k = max_{t in [t_start,k, t_end,k]} || c(t) ||
```

evaluated over that record's own execution window, and it is reported next to the level the case is meant to test. Here `dose` means the maximum attained current magnitude, not its time integral or duration of exposure. In the nominal matrix the current is constant, so F1 and F2 deliver `d = 0.05 m/s` for the whole record and the label and the dose agree by construction.

The rule matters for the time-varying demonstration. There the schedule can be implemented correctly and still not act within the mission, because the schedule and the mission have independent time scales. In the v10 measured series the smooth gate is centred at 105 s with a half-width of 45 s, while the S4 mission completes at about 61 s; the maximum current inside the window is `3.5e-4 m/s`, which is 0.7% of the 0.05 m/s level that F1 applies. The configuration is the intended one and the record is valid as evidence about planning, control and transport; the factor itself is not exercised.

![Prescribed v10 current and observed S4 execution window](figures/ch5_measured_current_window.png)

A record whose dose is small relative to the level it is meant to test is labelled **factor inactive** in the analysis. It is retained, it keeps its verdict, and it is not counted toward any claim of robustness to that factor. Reporting the label alone would convert "the controller tolerates almost no current" into "the controller tolerates a measured current", which is a claim the record does not support.

Table 5.3 gives the reporting template: one row per record, four required columns, with the first two columns identifying the record. The execution window is the record's own first-to-last closed-loop step, not the nominal horizon, so a record that terminates early is measured over the window it actually had. The four rows shown are this campaign's; a campaign adds one row per record and reports the resulting labels with the verdicts.

**Table 5.3.** Dose report template, one row per record, shown with this campaign's rows.

| Record | Tier | Level `L` (m/s) | Dose `d_k` (m/s) | Ratio `d_k/L` | Label |
|---|---|---|---|---|---|
| nominal/S1/F0/P0 | nominal | 0.000 | 0 | — | control |
| nominal/S1/F2/P0 | nominal | 0.050 | 0.050 | 1.000 | active |
| joint/S4/F1/P0 | joint | 0.050 | 0.050 | 1.000 | active |
| joint/S4/F2/P0 | joint | 0.050 | 3.5e-4 | 0.007 | **inactive** |

The second and fourth rows are the reason the template exists: the same label, `F2`, appears at two tiers with two different doses, and only the nominal row exercises the intended current level. A row with `L = 0` is a control and carries no ratio.

For transparent interpretation, this dissertation labels a record `inactive` when its observed dose ratio is below 0.10. This classification does not change any original run verdict or acceptance threshold. Unless an earlier dated registration of the 0.10 rule is supplied, it is reported as a retrospective exposure classification rather than a preregistered decision rule. A record below it keeps its verdict and is excluded only from claims about exposure to that factor. The nominal matrix reports one row per record in an appendix table and a per-tier minimum and maximum in the body, since 54 rows do not belong in the chapter; the time-varying tier reports every row, because there the label and the dose can disagree.

This is the dose counterpart of the provenance rules of §5.9: provenance establishes that the run happened, dose establishes that the condition was present.

## 5.3 Model acceptance (M1–M7)

The model rules check that the implementation is the model that was specified, not that the model is physically true. M1, M3 and M7 check structure and algebra; M2 and M4 check behaviour against stated bounds; M5 and M6 compare two numerical realisations of the same equations.

**Table 5.4.** Model acceptance rules.

| ID | Test | Pass condition |
|---|---|---|
| M1 | Allocation and underactuation | Rank 2; actual heave input zero; single-thruster limit within 1e−9 N; X and M reconstruction within 1e−9 of their units |
| M2 | Zero input, no current, level, 30 s | Position drift ≤ 1e−4 m; attitude drift ≤ 1e−4 rad |
| M3 | Zero-state instantaneous response | With T_u = T_l = 1 N, `u̇ = 0.08 m/s²`; with T_u = −1, T_l = 1 N, `q̇ = 0.05 rad/s²`; relative error ≤ 1%; absolute heave acceleration ≤ 1e−6 m/s² at that instant |
| M4 | Input removed, no current | Total mechanical energy, including restoring potential, does not increase by more than 1% from release to 10 s later |
| M5 | Step refinement, fixed 20 s input schedule | Terminal difference between 0.05 s and 0.025 s ≤ 0.02 m, 0.5°, 0.01 m/s; halving again does not increase the error beyond floating-point noise |
| M6 | Python–xdyn pairing, 20 s | Same initial state, input and current: position ≤ 0.05 m, pitch ≤ 1°, u and w ≤ 0.02 m/s at every matched time; checked at F0, F1 and F2 |
| M7 | Coordinate round-trip and time | Position round-trip ≤ 1e−9 m; rotation matrix element ≤ 1e−9; time step error ≤ 1e−6 s, no reversal, reset or NaN; quaternion norm error ≤ 1e−3 |

Three details matter for interpretation. M3 is evaluated at 0.05 s, so the reported acceleration is a finite-step estimate, not the solver's instantaneous derivative; the tolerance of 1% is set accordingly, and the test is not presented as a derivative read-out. M4 uses the restoring potential `6(1 − cos θ)` J for the longitudinal model, and no current, because a current can do work on the vehicle and the energy test would no longer be a statement about the model. M6 compares two implementations of the same equations; it is not a validation against a vehicle, and the pairing of the F1 and F2 cases is limited to the fixed 20 s schedule of M5.

The input schedule for M5 and M6 is fixed: zero from 0 to 2 s, T_u = T_l = 2 N from 2 to 7 s, T_u = −1, T_l = 1 N from 7 to 12 s, and zero from 12 to 20 s, with the step changes aligned exactly at the sample times. The schedule is part of the rule, not a free choice, so that the comparison is reproducible.

## 5.4 Control acceptance (C1–C3)

The control rules are step and interruption tests in a wide, obstacle-free space. They check the controller's response and its behaviour when feedback stops, not the navigation performance.

**Table 5.5.** Control acceptance rules.

| ID | Test | Pass condition |
|---|---|---|
| C1 | Speed step 0 → 0.4 m/s, 30 s | Within ±0.04 m/s by 15 s and held; mean absolute error over the last 5 s ≤ 0.02 m/s; overshoot ≤ 20% |
| C2 | Pitch step 0 → ±20°, 30 s each | Within ±3° by 15 s and held; mean absolute error over the last 5 s ≤ 2°; overshoot ≤ 5° |
| C3 | Feedback or command interruption | Zero thrust no later than one integration step after the watchdog deadline; no stale non-zero command is sent; the navigation case is terminated and recorded |

C1 and C2 are separate no-current, obstacle-free step tests of the allocated inner PID and two-thruster path described in §4.4–§4.5; they do not use the baseline controller's position/depth outer loop and are not part of the 54-case navigation matrix. The additional allocation-recovery case deliberately exercises saturation and back-calculation. C3 tests the command/feedback interruption and zero-thrust response; a failure of that safety mechanism also invalidates a navigation record.

## 5.5 Navigation acceptance (N1–N6)

The navigation rules are applied to every record of the 54-case matrix. They are properties of the executed trajectory and of the record, not of the reference path.

**Table 5.6.** Navigation acceptance rules.

| ID | Test | Pass condition |
|---|---|---|
| N1 | Arrival | Executed position within 0.50 m of the goal for 2 s continuously; no requirement on final heading, final speed or long-term hovering |
| N2 | Mission time | 300 s of simulation time from the start of the closed loop; timeout is a failure |
| N3 | Safety | Centre-to-obstacle and centre-to-boundary clearance ≥ 0.90 m for the whole run, with a numerical tolerance of 1e−6 m; any violation fails |
| N4 | Tracking | RMS distance to the reference polyline ≤ 0.35 m and maximum ≤ 0.80 m over the complete record; safety is independent and takes precedence |
| N5 | Saturation | Fraction of control steps with allocation scale α < 0.999 ≤ 20%; reported separately from the hardware-limit compliance |
| N6 | Nominal success | At least 4 of 5 initial states pass in every scene × current group; the undisturbed P0 case must pass; no safety violation in any of the 45 nominal cases |

N4 is computed against the reference polyline, not against a time-parametrised trajectory, because the task is path following. The complete record is used: a truncated failure is not scored on its prefix, and difficult segments are not removed from the RMS. N5 is a diagnostic of how often the request exceeds the feasible set; it is not a hardware limit, which is enforced by the allocator and recorded separately. N6 is a group rule, and it is deliberately weaker than "all 45 pass": it allows one failure per group but requires the undisturbed case to pass and requires that no failure be a safety violation. A group that passes N6 is not the same as a matrix that passes everywhere, and Chapter 6 reports both counts.

## 5.6 Repeatability and pose evidence (R1–R2)

The repetition rules check that a record is reproducible and that the visualisation is a rendering of the solver state rather than a separate motion source.

**Table 5.7.** Repeatability and pose rules.

| ID | Test | Pass condition |
|---|---|---|
| R1 | Pose write-back | After time alignment, LOTUSim position differs from the solver by ≤ 0.01 m and attitude by ≤ 1°; the true transaction is saved at every step; pose coverage ≥ 95%, with a match within one time step |
| R2 | Repetition | Same configuration and seed repeated once: maximum position difference at equal simulation times ≤ 0.02 m, arrival-time difference ≤ 0.10 s, and the same success or failure verdict |

R2 is a determinism check on a deterministic system, so it is not a statistical test. It is reported per group, and a group whose repeat fails is a failed group even if its five nominal cases pass. R1 is the only rule that binds the Gazebo observation to the solver state; without it, the visualisation could not be used as evidence at all.

## 5.7 Comparison protocols

The campaign has four comparison designs in addition to the nominal matrix, and they answer different questions. They are separated here because their records have different designs, different denominators and different evidential weight; none of them is merged into the 54-case count.

### 5.7.1 The S4 planning ablation

S4 is a separate comparison, not part of the 54-case matrix. Its purpose is to isolate what path processing changes when the vehicle, the guide, the controller, the allocator and the acceptance rules are held fixed. The scene is a five-obstacle wide-channel map with the same boundary, start and goal; the planning clearance is 1.5 m; the A* grid is 0.5 m with eight-connected moves.

Three variants are run once each at S4/F0/P0: A, the raw A* polyline; B, the same search followed by the safe shortcut and collinear removal; and C, B followed by quadratic Bézier rounding. The geometry of each variant is saved before any dynamic run, and a variant whose geometry is invalid is recorded as a rejection rather than replaced. C is built with a trim of at most 1.5 m and at most 40% of the adjacent edges, tried at factors 1, 1/2, 1/4 and 1/8, with every segment validated; if no attempt is valid, the original corner is kept and the rejection is logged.

![S4 path variants A, B and C](figures/ch6_s4_path_variants.png)

**Table 5.8.** S4 comparison protocol.

| Item | Rule |
|---|---|
| Variants | A raw A*; B safe shortcut; C B plus quadratic rounding |
| Cases | One run per variant at S4/F0/P0 |
| Shared | Model, G12 guide, controller, allocator, sampling, thresholds |
| Geometry metrics | Length, non-zero turns, total turn, maximum discrete turn, minimum clearance, expanded nodes, search and post-processing time |
| Closed-loop metrics | Arrival, RMS, maximum error, swept clearance, saturation, attitude |
| Extension rule | Only if C passes all original checks and improves tracking or arrival relative to A and B; otherwise report the limitation before any new study |

A second, independent S4 candidate adds a 4 m horizontal terminal approach after the safe shortcut (variant D). It is evaluated on the three currents and five initial states in Python, with a small bounded set of GUI runs, and it is reported as a separate evidence tier. The six-candidate sampled terminal approach is an optional implementation and is not part of either tier unless its own experiment is reported.

S4 is analysed descriptively. With one run per variant in the ablation, no significance test is meaningful, and none is performed; the comparison is reported as a set of geometry and closed-loop values, with the difference interpreted against the fixed acceptance rules. Variant D's 18 Python cases are a small matrix, and their group results are reported with the same N6-style counting as the nominal matrix, but they do not enter the nominal denominator.

### 5.7.2 The matched guidance comparison

The guidance tier compares two outer-guidance systems on a fixed suite of 16 scenarios, each run under both arms and repeated twice: 64 closed-loop runs. Both arms share one A* search and one post-processing result per scenario, verified by a shared-input hash, and they share the inner PID, the limits and anti-windup, the physics, the current, the 120 s horizon, the goal and safety tolerances, the post-freeze startup configuration (70° reference, 75° actual guard) and the terminal-capture policy. The timed arm keeps the position and depth outer loops and follows the sampled timed reference; the LOS arm replaces the outer loop with body-guidance commands from the frozen projection and lookahead configuration.

The design therefore compares outer-guidance systems, not "a clock against no clock". Because the LOS arm bypasses the outer loops while the timed arm does not, a difference between the arms cannot be attributed to the presence of a time stamp alone, and the report says so. Outcomes are 10 of 16 and 9 of 16 successes, with the collision, capture-failure, startup-failure and out-of-bounds counts reported separately, and a rate-envelope diagnostic flagged 4 and 3 times as an independent item that is not added to the outcome counts. The result is a fixed-suite comparison and is not evidence of general superiority or of robust safety.

Both repeats of each arm must reproduce their own history, and the comparison is only reported for a suite whose shared inputs hash identically across both arms.

### 5.7.3 Optional candidates and the paired-arm rule

Four components are optional: terminal capture, controlled startup, the sampled terminal approach, and the restoring-moment feedforward. They are evaluated under one rule, applied identically:

1. two arms, enabled and disabled, on the same scenario set with the same thresholds;
2. the disabled arm must reproduce the frozen baseline record of that scenario, not approximate it — histories equal to `1e-12` where exact reproduction is not available, and bit-identical wherever the implementation permits;
3. both arms are reported, including the cases the candidate makes worse or slower;
4. two candidates are not combined unless the combination has its own experiment and its own record.

The rule is what makes "opt-in" informative. A candidate that is enabled by default cannot be attributed, because its effect is inside the baseline. An example from this campaign: the sampled terminal approach moves the zero-current P1 suite from 7 of 12 to 10 of 12 by removing two capture failures and one timeout, while the two collisions are unchanged. The unchanged collisions are reported as unchanged, not as resolved, and the candidate is not credited with them.

### 5.7.4 The S4 joint tier

The joint tier runs S4 with variant D under three flows — F0 no current, F1 constant current, F2 the v10 measured schedule — with six runs per flow (P0 to P4 plus one repetition of P0): 18 nominal records, extended by 27 further repetitions to three runs per initial state, 45 records in total. F0 and F1 are controls; only F2 uses the measured schedule. It is simulator-only, single-scene and single-path, and it has its own denominator. It is never merged into the 54-case rate, and its records are not described as a real-backend matrix even though they are produced by the real backend, because the matrix design, not the backend, is what a "matrix" denotes.

Table 5.9 summarises the tiers and their denominators. The point of the table is negative: no two rows may be added together.

**Table 5.9.** Evidence tiers and their denominators.

| Tier | Design | Records | Backend | Reported as |
|---|---|---|---|---|
| Nominal matrix (§5.2) | 3 scenes × 3 currents × 5 states, plus 9 repeats | 54 | Python, then real | the 54-case rate |
| Matched guidance (§5.7.2) | 16 scenarios × 2 arms × 2 repeats | 64 | Python | separate comparison |
| Planning ablation (§5.7.1) | A/B/C once at S4/F0/P0; D over 3 currents × 5 states | 3 + 18 (+5 GUI) | Python, plus bounded GUI for D | separate tiers |
| Joint tier (§5.7.4) | 3 flows × 6 runs, plus 27 repeats | 45 | real, simulator-only | own denominator |
| Boundary (§5.8) | 3 current points; 2 damping points | 5 | Python, real only if Python passes | own denominator |

## 5.8 Boundary cases and preregistration

Two boundary families are defined, both outside the nominal matrix and both preregistered before running.

The first is a current sweep at S2/P0 with an upward current of 0.10, 0.15 and 0.20 m/s. These are stronger than F2 and are intended to locate a failure boundary, not to extend the nominal range. Each case is run in Python first; if the Python case fails, the real backend is not started, and the rejection is recorded as a gate decision rather than as a real collision. The three points are samples, not a continuous critical value, and no interpolation between them is claimed.

The second is a damping perturbation at S2/P0/F0, with all damping coefficients multiplied by 0.8 and by 1.2 in two independent configurations. The controller is not retuned. The purpose is to test whether the nominal result survives a plausible parameter error, not to estimate a robustness margin, because two points cannot.

Both families are recorded with their own denominators and are never merged into the 54-case success rate. A boundary rejection, a Python failure and a real run failure are three different outcomes and are tabulated separately.

## 5.9 Provenance, gate and raw-record analysis

A run is admitted to the record only if it can be tied to a frozen release, and a record is accepted only if it can be audited from its raw files. The gate implements four operations, summarised in Table 5.10.

**Table 5.10.** Gate operations.

| Operation | When | What it does |
|---|---|---|
| Seal | Once per release | Hashes source files, configuration, runtime inventory and the evidence index into one release hash; a child release records its parent's hash |
| Evaluate and guard | Before each launch | Rechecks the whole release chain, the Python evidence, the adapter equivalence and the read-only runtime; refuses an optimized interpreter; accepts only an in-process proof object, never a cached JSON report |
| Bind | After a run | Ties the trial directory to the release and to the source snapshot it actually used |
| Analyse | After a run | Re-reads the raw record and re-checks every invariant; any failure rejects the record |

The release chain inherits hashes: the base release is embedded in the next revision, and that revision in the following one, so a one-byte change in any layer invalidates the chain. The runtime check is read-only by design: it inspects the platform, the executables and their hashes, the Gazebo closure, the Python imports, the ROS type support, the pinned Nix lock and the two ports, and it starts no solver, node or scene. Starting a node to test it would leave discovery state or a socket in `TIME_WAIT` and could block the next run.

The launch checks are three probes, not one. The normal probe shows that the chain closes; the repeat probe shows that it closes again and is fresh at launch, with an age limit of 600 s; the abort probe shows that an injected exception at a fixed step leaves a clean shutdown, zero applied thrust and no orphan process. A launch requires all three, and the repeat probe must be the fresh one.

After the run, the analysis re-reads the record. It requires a complete manifest of raw files — probe, runtime, action, termination, transactions, states, received states, commands, sent commands, poses, model, plan, world, release, the three logs, the graph and diagnostics, and the exception and retry records — and re-hashes every one. It then checks that the state sequence is contiguous and that the state log equals the payloads received; that every command in the record is reproducible by re-running the allocator on the requested wrench; that the command and state delivery delays stay within one control step; that the watchdog never fired in a step where it should not have; that the pose stream is of the declared type and covers at least 95% of the steps within one time step; that the last four applied commands are zero; that the action completed and the termination is clean; that three worker processes and the collector have four distinct PIDs and that the workers exited with 0 or −15; and that the logs contain no native crash. The record is accepted only if all of these hold.

Two properties of this design deserve emphasis. The gate does not prove that the controller is good; it proves that the record is the record of the run that was admitted. And the analysis recomputes the allocation and the guidance rather than trusting the stored diagnostics, so a record whose stored fields disagree with its own raw inputs is rejected even if its verdict was "pass".

## 5.10 Measures and analysis rules

The measures are fixed before the runs. They are the arrival time and verdict, the RMS and maximum distance to the reference polyline, the swept clearance to the obstacle and boundary sets, the fraction of steps with α < 0.999, the pitch and rate envelopes, the pose coverage, and a control-cost proxy defined as the integral of the squared generalized force. The proxy is not energy: it has no efficiency model and no propulsion losses, and it is reported only as a relative measure between cases with the same configuration.

The analysis is descriptive. The runs are deterministic, so no confidence interval or significance test is attached to a single case, and no p-value is computed for a difference between variants. The 54 records are a census of a fixed matrix rather than a sample drawn from a population of missions: a proportion over them is a count of that matrix, and a count carries no sampling error to estimate. That is why a 10-of-16 and a 9-of-16 are reported as two counts and not as evidence of a difference between guidance systems. Group results are reported with explicit denominators: the number of cases run, the number passed, the number rejected before running, and the number failed. The worst case in each group is reported with its margin to the threshold, because a group that passes 4 of 5 can still contain a case at the edge of the envelope.

Three reporting rules follow. A failed run is reported with its truncated prefix labelled as such; its RMS is not presented as a completed-task metric. A gate rejection is reported as a rejection, not as a collision or a dynamic failure. And a result is attributed to the backend that produced it: a Python record is never merged into the real count, and a real record is never described as a physical experiment.

### 5.10.1 Failure taxonomy and record status

Every attempted case receives exactly one status, and the statuses are counted in separate columns rather than folded into a pass rate.

**Table 5.11.** Record statuses.

| Status | Meaning | In the pass rate | Reported as |
|---|---|---|---|
| Pass | every applicable rule holds | numerator | success |
| Executed failure | backend started and ran; a rule failed | denominator | collision, timeout, out of bounds, capture or startup failure |
| Pre-filter rejection | a prerequisite failed, so the real backend was not started | denominator, not numerator | rejection |
| Gate rejection | launch conditions were not met | denominator, not numerator | rejection |
| Record rejection | the raw record is incomplete or internally inconsistent; the verdict is void | excluded, with a replacement registered | void, with the reason |
| Tool failure | capture, rendering or plotting failed; control unaffected | excluded | tool failure |
| Unattributed | the run failed and the cause was not established | denominator | failure, labelled unattributed |

A rejection is neither a pass nor a failure and must not be counted as either. This matters because a rejection is often the more informative outcome: three strong-current cases failed in Python, the gate then refused to start the real backend, and the record shows `real_started = false`. Reporting that as "three real failures" would overstate what was run; reporting it as "three passes" would understate what was attempted. The two are tabulated separately.

The last status carries a rule of its own. A failure whose cause is not established is reported as unattributed and is not reclassified as infeasible. One nominal case failed at S1/F1/P4 with a stalled feedback stream, a failed cleanup and a native crash at shutdown; the initiating cause was not established, and the record therefore does not support a statement that the case is dynamically infeasible.

Record rejection is the only status that permits replacement, and only under a new registration with a new directory. A record is never edited, truncated or re-verdicted to make it acceptable.

### 5.10.2 Threshold provenance and the retuning control

Thresholds are fixed before the runs and are traceable to the vehicle envelope rather than to the observed results.

**Table 5.12.** Threshold provenance.
| Threshold | Value | Provenance |
|---|---|---|
| Safety clearance | 0.90 m | 0.70 m footprint radius + 0.20 m margin |
| Planning clearance | 1.50 m | 0.70 m radius + 0.80 m design margin |
| Arrival | 0.50 m for 2 s | frozen navigation baseline |
| Mission horizon | 300 s | frozen navigation baseline |
| RMS, maximum tracking error | 0.35 m, 0.80 m | frozen navigation baseline, carried over unchanged |
| Saturation fraction | 20% | frozen navigation baseline |

No threshold was changed after a run, and a run that would have passed under a looser threshold is reported as a failure. The distinction between the 0.90 m safety value and the 1.50 m planning value is deliberate: the former is the lowest admissible clearance, the latter is the design margin that the tracker is allowed to consume.

Two controls establish that a campaign was not retuned. First, the full controller parameter set is written into every trial record, and a campaign whose parameter set differs between current levels cannot be reported as a single configuration. Second, the parameter set is hashed as a sorted dictionary and the hash is carried in the campaign record, so that a comparison across records is a comparison of two hashes rather than of two prose descriptions. The nominal matrix requires one hash across all 54 records.

Figures are regenerated by script from the raw records, and the script and its inputs are hashed with the record. A figure that cannot be regenerated from an accepted record is not used as evidence.

## 5.11 Verification, validation and the limits of inference

The campaign supports verification claims: that the model is implemented as specified (M1–M7), that the controller meets its step and interruption rules (C1–C3), that the closed loop meets its navigation and repeatability rules under the stated conditions (N1–N6, R1–R2), and that a record is reproducible and bound to its release (R2, §5.9). It does not support a validation claim about a vehicle. The parameters are synthetic and not identified; the state is ground truth, with no sensor, estimator or delay; the environment has no waves, no wind and no measured current field; and no sea trial was run.

The current experiments deserve a specific boundary. A constant current tests the rejection of a constant bias, under the assumptions of §3.5. The measured, time-varying series used in the separate demonstration is a short record from a single near-surface station, and it anchors the magnitude of a disturbance rather than representing a field. Neither experiment supports a statement about arbitrary currents, and the boundary cases of §5.8 are samples, not a robustness envelope.

The final limit is structural. The record is written by the same process that makes the decisions, so it is evidence of what happened, not independent evidence of correctness; the gate makes its provenance checkable, and the recomputation in §5.9 makes its internal consistency checkable, but neither makes the controller correct. The conclusions drawn from the results of Chapter 6 are therefore stated as conditional on the model, the transport and the acceptance rules fixed here.
