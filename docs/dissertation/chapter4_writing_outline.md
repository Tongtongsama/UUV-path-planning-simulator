# Chapter 4 writing outline — Planning, Guidance and Control Implementation

**Chapter purpose.** Explain how a known static map and a vehicle state are converted into a checked geometric route, a guidance target, a bounded generalized-force request and actual two-thruster commands. This is the *implementation methodology* of the artefact. The following chapter should specify the *evaluation methodology*: cases, baselines, thresholds, evidence gates, and analysis rules.

**Version rule.** Name the implementation and experiment whenever a formula or number is given. S1–S3 formal routes are scene-geometry constructions with rounded corners; S4 is the separate A* path-processing comparison. The generic `guidance/` projection and LOS module, the frozen G12 guide, the baseline cascaded controller, and the allocated real-backend controller have related but different interfaces and constants. Do not describe them as one function or one configuration.

## 4.1 End-to-end method and contracts (short)

- One figure: known map and start/goal → geometric route → progress/LOS target → inner controller → `(X,M)` → joint thruster allocation → dynamics → state feedback.
- One contract table: stage, inputs, outputs, unit/frame, failure condition. Cross-reference Chapter 3 for model, frames and transports. Cross-reference Chapter 5 for acceptance thresholds.
- State the distinction between reference path, time-stamped reference trajectory, commanded wrench, allocated wrench and executed trajectory.

## 4.2 Route construction and geometric safety

### 4.2.1 Route provenance and comparison design

- Begin with a table: formal S1–S3 geometry-derived route; S4 A = raw A* path, B = safe shortcut, C = B plus circular fillet (and any terminal variant, if evaluated). Specify which runs use each route.
- A* is a baseline search, not the dissertation's novel algorithm. Describe grid spacing, admissible heuristic and termination budget only for the tested configuration. Limit optimality to that discrete search problem, under its edge costs and search conditions.

### 4.2.2 Continuous safety contract

- Define required clearance `ρ` and show node and continuous segment checks. A returned route is accepted only if every vertex and every edge passes.
- Distinguish: continuous edge checks establish clearance of returned geometry; grid resolution, start/goal connection and expansion budgets affect whether a path can be found. Neither establishes safety of the executed UUV trajectory.

### 4.2.3 Deduplication, greedy safe shortcut and candidate ranking

- State the actual order in `generate_trajectory`: validate input → remove exact consecutive duplicates → choose the farthest later vertex with a valid direct segment → revalidate → equal-distance subdivision → time stamps.
- For a current vertex `p_i`, define `j* = max{j>i : segment_valid(p_i,p_j,ρ)}` over tested later vertices. Explain order preservation, checked replacement edges, potential homotopy change and lack of global length optimality.
- Candidate scoring belongs in a short paragraph/table: path length + weighted turn, sampled clearance, spacing and turn-count penalties. It ranks a finite set of up to five buffered geometric candidates; it neither changes A* search state nor predicts closed-loop success. Give weights only with the precise configuration; call the sum an empirical score, not a dimensionless physical cost.

### 4.2.4 Circular fillet and clearance certificate (main geometric subsection)

- Explain the fixed-radius tangent construction: `t_i = R tan(|α_i|/2)`; for the tested fillet configuration `R = 1 m`. Show entry, exit and centre geometrically in a labelled figure.
- Reject reversal `|α_i|≥π−10⁻⁹`, overlap of adjacent trims, point-budget exhaustion, lookahead too long for the sampled arc, unsafe connectors, unsafe arc capsules, or invalid final path. Return `UNSMOOTHABLE`, never a partially rounded route.
- Select angular sampling step from the sagitta and chord limits. For `n` chords, show `σ=R[1−cos(|α|/(2n))]` and chord length `c=2R sin(|α|/(2n))`.
- Main argument: each circular subarc is contained in the `σ`-neighbourhood of its chord. Thus validating every chord at clearance `ρ+σ` (plus the implementation's small numerical margin) conservatively certifies at least `ρ` clearance of the underlying arc. State the geometric assumptions of the segment checker.
- Explain `lookahead ≤ 0.8 × sampled_arc_length` as an explicit planner–guide compatibility check, not a proof that LOS execution follows the arc. The underlying line–arc construction is tangent continuous; the returned sampled polyline has corner changes and is not a curvature-continuous executable motion.

### 4.2.5 Time parametrisation and its limit

- Use arc length `s_k=Σ_{i<k} L_i`, `t_k=t_0+s_k/v_nom`, outgoing-segment heading `atan2(Δz,Δx)`, and zero terminal twist.
- `sample_reference()` interpolates position linearly and holds outgoing-segment attitude until the next knot. Internal corner headings may jump; this construction is reproducible but has no acceleration, pitch-rate, or thruster-feasibility guarantee.

## 4.3 Guidance: finite progress and lookahead

### 4.3.1 Generic finite-segment projection

- Define tangent `t_i`, raw projection `λ_i`, clipped fraction `μ_i`, projected point `q_i`, projected arc length `s_i`, and along/cross errors. Use the exact ENU x–z signs from `guidance/progress_projection.py`.
- Explain sequential segment admission: distance-to-endpoint or passed-endpoint/cross-track gate, local radius `min(r_cfg,0.45L_i,0.45L_{i+1})`, forward window and max switches per call. The preceding segment is available for diagnostics only.
- Candidate tie-break is lexicographic `(distance, projected_arc, segment_index)`.
- Committed progress is `min(max(s_prev,s_projected), s_prev+W, s_prev+||P−P_prev||+ε)`. Show the short invariant proof `0≤s_prev≤s_commit≤L`; the active index never retreats. The displacement bound limits reported progress; it is not a general physical reachability proof.
- Keep `W`, `ε`, max-switch count and terminal distance symbolic here; give a configuration-specific table after verifying which experiment actually uses this module.

### 4.3.2 Generic fixed-lookahead LOS

- `s_target=min(s_commit+Δ,L)` and `θ_LOS=atan2(z_target−z,x_target−x)`. If displacement is zero, state the previous-pitch/final-tangent fallback.
- Contrast finite-polyline lookahead with infinite-line LOS only briefly. The lookahead line may cut a corner and has no intrinsic obstacle check. Executed swept clearance is checked elsewhere.
- The generic LOS output sets `q_ref=0`; do not call it the derivative of the pitch target. `terminal_ready` indicates handoff eligibility, not arrival, and does not itself reduce speed.

### 4.3.3 Frozen G12 guide used in the formal matrix

- Treat G12 as a separate implementation of progress/preview guidance, not as a call to the generic `project_progress()` function. State its frozen configuration and source revision before introducing numbers.
- Explain local projection window, fixed lookahead, preview of 12 future tangents, bend-dependent cruise-to-turn speed, measured transverse-motion/current correction, pitch envelope, pitch-reference and speed slew limits, and launch alignment/dwell.
- A small table of configuration values should be sourced from the frozen G12 release. Explain that bend-dependent slowing is geometric preview, not tracking-error-based slowing. Do not infer robustness from the parameter-screening history.

### 4.3.4 Terminal phase ownership (keep concise)

- Separate `terminal_ready` from actual arrival. State the phase owner that takes over and the goal region/dwell check.
- Controlled startup and terminal capture may be summarised as state diagrams/tables. Distinguish optional zero-current sampled terminal approach from the frozen formal G12 chain; details of its six candidates, 30 s rollouts and 1e−6 state guard belong in an optional implementation subsection or appendix if its experiment is reported.
- Prediction agreement on checked steps is a numerical/implementation check, not a general reachability theorem. Exhausted finite candidates mean `UNKNOWN`, not globally infeasible.

## 4.4 Underactuated surge/pitch control

### 4.4.1 Control objective and two interfaces

- Explain the physical mechanism from Chapter 3: no direct heave thrust, so depth changes indirectly through pitch and surge; `u sinθ` contributes to vertical motion, while `−w cosθ` also matters. Avoid claiming pitch alone determines depth.
- Baseline trajectory-reference interface: `e_forward=cosθ(x_d−x)+sinθ(z_d−z)`, `u_c=clip(u_d+k_x e_forward)`, direction sign `s_u`, `Δθ=clip(s_u k_z(z_d−z))`, `θ_c=θ_d+Δθ`. State that `s_u` changes the correction sign for reverse motion.
- Formal allocated controller: LOS/G12 supplies `BodyGuidance3DOF(u_c,θ_c,q_c)` directly. Its position/depth outer-loop gains are zero. Do not present baseline outer-loop gains as active in formal S1–S3 trials.

### 4.4.2 Inner loop, rate feedback and restoring feedforward

- Define `e_u=u_c−u`, `e_θ=wrap(θ_c−θ)`, `e_q=q_c−q`.
- `X_raw=K_p,u e_u+K_i,u I_u`; `M_raw=K_p,θ e_θ+K_i,θ I_θ+K_q e_q+k_ff sinθ`.
- Describe `q_c−q` as measured angular-rate tracking rather than a numerical derivative of wrapped angle error. Avoid claiming measured-noise improvement was validated: formal feedback is simulator truth.
- Identify the feedforward as cancellation of the synthetic `−6 sinθ` term. It is model-dependent; performance attribution needs a comparison, not a claim by construction.
- Put baseline and formal allocated gain sets in separate rows of a configuration table, with source paths.

## 4.5 Saturation, integral update and allocation

- Effective controller limits are `min(controller limit, navigation limit)` per channel where that interface is used. State whether a given formal run instead sets large internal limits and delegates physical saturation to the joint allocator.
- Conditional integration: form `I_cand=clip(I_prev+e h,±I_max)`; accept if candidate raw output is within the effective limit or if the error drives a saturated output back toward the feasible interval; otherwise retain `I_prev`. Include proportional, rate and restoring feedforward terms in the pitch candidate raw output.
- Joint actuator allocation: invert the two-thruster map from Chapter 3, then scale both thrusts by one `α`. Report requested versus allocated wrench. The feasible region is coupled, so independent generalized-force limits alone cannot represent it.
- The formal `AllocatedPID` additionally back-calculates integral memory from `allocated−raw` using a 1 s tracking time. It returns the raw wrench; the gateway independently repeats allocation, and the transaction records actual applied thrust. Distinguish controller-side predicted allocation from the recorded applied command, especially on watchdog-zero steps.
- Bounded integral memory is a code invariant; lack of overshoot or zero terminal bias is an empirical outcome, not a theorem of conditional integration.

## 4.6 Execution state and implementation summary

- Summarise startup, path following, terminal handling, arrival and failure/zero-thrust behaviour as a state transition table.
- Explain exactly when the next state feedback is consumed and how a stale or invalid feedback stops control. Refer back to Chapter 3 architecture; move file-by-file audit and release gating to Chapter 5.
- End with a traceability table: RQ2 method component → equation/algorithm → recorded diagnostic → Chapter 5 test.

## Proposed Chapter 5 — Evaluation Methodology

This is the remaining methodology after Chapter 4. It should contain: (1) research design and what each backend can establish; (2) the frozen 3 scenes × 3 currents × 5 initial states plus 9 repeats matrix; (3) M1–M7, C1–C3, N1–N6, R1–R2 acceptance rules and their numeric thresholds; (4) S4 A/B/C comparison protocol; (5) boundary-current/damping cases and preregistration; (6) source/configuration hashes, readiness gate, normal/repeat/abort probes, record binding and raw-log analysis; (7) measures and statistical/descriptive analysis; (8) verification versus physical validation limits. Results and interpretation belong in later chapters.
