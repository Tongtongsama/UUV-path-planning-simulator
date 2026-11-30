# 4 Planning, Guidance and Control Implementation

This chapter describes how a known map and a vehicle state are turned into a checked geometric route, a guidance target, a bounded generalized-force request and two thruster commands. It is the implementation methodology of the artefact, not its evaluation: the cases, baselines, thresholds, gates and analysis rules belong to Chapter 5. Section 4.1 states the chain and its contracts; §4.2 the route construction and its geometric guarantees; §4.3 the guidance law in its generic and frozen forms; §4.4 the surge–pitch controller; §4.5 saturation, integral update and allocation; §4.6 the execution states and the traceability of the method to the evidence.

Throughout, an implementation is named whenever a formula or a number is used. The frozen S1–S3 routes are scene-geometry constructions with rounded corners; S4 is a separate A* path-processing comparison; the generic projection and line-of-sight module, the frozen G12 guide, the baseline cascaded controller and the allocated controller used with the real backend have related but different interfaces and constants. They are not one function and not one configuration.

> **[Placeholder — Figure 4.1: end-to-end chain from map and state to executed trajectory. To be inserted here.]**

## 4.1 End-to-end method and contracts

The formal closed loop has six stages. A route constructor turns the map, the start and the goal into a polyline whose clearance has been checked. The G12 guide projects the measured state onto that route and produces a lookahead pitch, pitch-rate and speed target. A controller converts the target and measured state into a surge-force and pitch-moment request. An allocator maps that request to two thruster forces and rescales both when the request falls outside the feasible set. The dynamics integrate the applied forces, and the resulting state is fed back to guidance and control. The generic trajectory generator also provides a separate, time-stamped reference interface; its constant-speed timestamps do not drive the frozen G12 loop.

Five objects must be kept distinct, because most over-claims in this kind of system come from conflating them.

- The **reference path** is the polyline after construction and post-processing. It is a geometric object; it has a length and a clearance, but no time.
- The **reference trajectory** is a generic sampled, time-stamped representation of a path. It has a time base, but no acceleration or actuator guarantee; the frozen G12 loop uses route progress rather than these timestamps.
- The **commanded wrench** is the pair (X, M) requested by the controller before any actuator limit is applied.
- The **allocated wrench** is the wrench predicted by joint scaling of a fresh request. The **applied wrench** is reconstructed from the thrusts sent to the solver; a watchdog step applies zero thrust even if the last allocation record is nonzero.
- The **executed trajectory** is the sequence of states produced by the dynamics. Only this object is judged by the acceptance criteria.

Table 4.1 states the contract of each stage. Chapter 3 defines the model, the frames and the transports; Chapter 5 fixes the thresholds and the acceptance rules.

**Table 4.1.** Stage contracts.

| Stage | Input | Output | Unit / frame | Failure condition |
|---|---|---|---|---|
| Route construction | Map, start, goal, required clearance | Checked polyline | m, ENU x–z | No route, or a segment below clearance |
| Post-processing | Polyline, clearance | Shortened and/or rounded polyline | m | Invalid geometry after the stage |
| Generic time parametrisation | Polyline, nominal speed | Sampled states with times | m, s | Non-representable spacing or duration; not on the frozen G12 feedback path |
| Guidance | State, path, progress state | Pitch, speed, rate target | rad, m/s | Empty path, or invalid feedback |
| Control | Guidance target, state, limits | Commanded (X, M) | N, N·m | Non-finite request, or state outside the envelope |
| Allocation | Requested (X, M) | Two thrusts, scale factor, allocated wrench | N, N·m | Request not finite, or a channel other than X and M |
| Transport | Records, state | Applied command, next state | N, m | Stale, discontinuous or malformed data |

## 4.2 Route construction and geometric safety

### 4.2.1 Route provenance and comparison design

Four route sources exist in the implementation, and each is attached to a different experiment. Table 4.2 states which one is used where.

**Table 4.2.** Route sources and the experiments that use them.

| Route | Construction | Used by |
|---|---|---|
| Scene-geometry route | Anchors derived from the baffle geometry (single-baffle adaptation for S1, six-anchor construction for S2 and S3), quadratic Bézier corners, 1.5 m planning clearance | Frozen S1–S3 formal matrix |
| A | Raw A* polyline, no post-processing | S4 comparison, variant A |
| B | A* followed by safe shortcut and collinear removal | S4 comparison, variant B |
| C | B followed by quadratic Bézier rounding | S4 comparison, variant C |
| D | B followed by a 4 m horizontal terminal approach | S4 terminal variant |

The A* search used for A, B and C is the generic grid planner with 0.5 m cells, eight-connected moves, Euclidean edge costs and a heuristic equal to the distance to the goal region minus its tolerance. It terminates when the goal is reached, the grid-size or expansion budget is exhausted, or no node remains. Conditional on completing that finite graph search, its shortest-path claim is limited to the constructed graph, valid exact start and goal connectors, and the stated edge costs; it is not a claim about the continuous plane. A* is a baseline search here, not the contribution of the dissertation.

### 4.2.2 Continuous safety contract

Let `ρ` be the required clearance. In the frozen routing, `ρ = 1.5 m`; the executed trajectory is judged separately against a 0.9 m threshold in Chapter 5. The two numbers are not interchangeable.

The space exposes two predicates. `is_pose_valid(p, ρ)` checks the circular footprint at a point, and is used for grid cells. `is_segment_valid(p, q, ρ)` checks the entire swept footprint of the straight segment from `p` to `q`, not a set of sampled points, and is used for every edge that the route keeps. A returned polyline is accepted only if every vertex passes the point check and every edge passes the segment check; the validator re-runs both on the complete path after each post-processing stage.

The two checks answer different questions. The segment checks establish that the returned geometry keeps its clearance, under the footprint model and the static obstacle map. The grid resolution, the start and goal connectors and the search budgets determine only whether a route can be found at all. Neither establishes the safety of the executed trajectory, which depends on tracking, on the current and on the controller; that is why the executed swept clearance is measured separately and independently of the planning clearance.

### 4.2.3 Deduplication, greedy safe shortcut and candidate ranking

The post-processing entry point is `generate_trajectory`. Its order is fixed: validate the input path; remove exact consecutive position duplicates; choose, from each vertex, the farthest later vertex with a valid direct segment; revalidate the shortened path; subdivide each segment at the sample spacing while keeping every original vertex; and stamp times at the nominal speed. No stage is skipped when its output is used.

For a current vertex `p_i`, the shortcut selects `j* = max{j > i : segment_valid(p_i, p_j, ρ)}` over the later vertices tested, starting from the last and decreasing until a valid segment is found. The replacement edge is checked, so the shortcut never introduces an unchecked segment, and the order of the remaining vertices is preserved. Three properties follow and should be stated together. The shortcut can change the homotopy class of the path, because a straight line between distant vertices may pass through a different gap than the original detour. It is not globally length-optimal, because the greedy choice of the farthest visible vertex can skip a better intermediate vertex. And it does not preserve clearance automatically: a straight segment can pass closer to an obstacle than the polyline it replaces, which is why the clearance of the replaced segment is checked and why the planning clearance is re-verified on the result.

Candidate ranking is a separate, bounded capability; the S4 A/B/C comparison does not use its selected candidate as the common A* source. It runs A* with five safety buffers (0, 0.15, 0.3, 0.5 and 0.75 m added to the safety margin), simplifies each result, validates it against the original constraints, discards duplicates and scores the survivors. The score is

`J = Σ L_i + 1.0·Σ|Δχ_i| + 2.0·∫ max(0, 0.75 − min(o, m)) ds + 2.0·Σ max(0, 4.0 − L_i) + 0.25·N_turn`,

where `L_i` are segment lengths, `Δχ_i` are wrapped heading changes, `o` is obstacle clearance and `m` is boundary clearance, sampled every 0.1 m, and `N_turn` is the number of corners. The weights are empirical and mix metres with radians; the sum is a ranking score for a finite set of at most five candidates, not a dimensionless physical cost. The ranking does not alter the A* search state, and it says nothing about closed-loop success.

### 4.2.4 Bézier corner rounding and clearance checking

Two corner constructions are used in the reported experiments, and both are sampled quadratic Bézier curves. The frozen S1–S3 builder places anchors around the rectangular baffles and rounds each interior corner at a fixed trim; S4/C applies the same construction after the safe shortcut, with a bounded sequence of trim factors. The two differ in the fallback policy, not in the geometry.

For a corner at $B$ with neighbours $A$ and $C$, define $d_0=\min(1.5\,\mathrm{m},\,0.4\|A-B\|,\,0.4\|C-B\|)$ and $d=s d_0$, where $s$ is a scale factor. The entry and leave points, and the curve, are

$$
E=B+\frac{d}{\|A-B\|}(A-B),\qquad
F=B+\frac{d}{\|C-B\|}(C-B),\qquad
Q(t)=(1-t)^2E+2(1-t)tB+t^2F,\quad 0\leq t\leq1.
$$

The builder evaluates $Q$ at $t_j=j/30$ for $j=0,\ldots,30$, producing 31 points including $E$ and $F$. The accompanying figure shows the incoming leg, control polygon and sampled curve. Because $Q'(0)=2(B-E)$ and $Q'(1)=2(F-B)$, its joins with the straight legs are tangent continuous. The construction does not make curvature continuous: curvature changes at the line–curve joins.

The frozen builder uses $s=1$ and rejects the candidate if the rounded path fails the clearance check. S4/C uses $s\in\{1,\tfrac12,\tfrac14,\tfrac18\}$, tried in that order, so a corner that cannot be rounded at full trim is rounded less, and a corner that cannot be rounded at all is kept sharp.

The checking is local first and global afterwards. For each corner the candidate window is the previous emitted point, the 31 curve samples and the next vertex $C$. The window is validated at the planning clearance with the same vertex-and-segment predicate as the rest of the route, so the connector from the previous corner, every chord of the curve and the connector to $C$ are checked as continuous swept segments. If the window is valid, the curve replaces the corner and its last point seeds the next corner; otherwise the next scale factor is tried. After the last corner the complete path is validated again, and a failure there rejects the candidate instead of returning a partially rounded route. Every attempt is recorded with its trim length and verdict, so a rejected corner can be audited.

The guarantee is on the **accepted reference polyline**, not on the analytic curve or the UUV's executed trajectory. The Bézier generates 31 sample points per corner; for S4/C, the accepted polyline is then subdivided at no more than 0.05 m while preserving the checked corner samples. Its straight connectors and chords are checked continuously. These checks do not bound the deviation between the analytic curve and its chords and do not certify the curve between samples. The executed vehicle trajectory requires its own swept-clearance check.

**Figure (LaTeX auto-numbered).** Corner construction, local validation window and S4/C trim retries; LaTeX source: `figures/bezier_corner_rounding.tex`.

### 4.2.5 A circular-fillet alternative

A third construction is implemented but not used in the reported runs. `trajectory/circular_fillet.py` replaces each corner with a tangent circular arc of radius $R=1$ m, sampled so that the sagitta $\sigma=R[1-\cos(|\alpha|/2n)]$ is at most 1 mm and the chord at most 0.1 m, and it validates every chord with the footprint enlarged by $\sigma$. Because every point of an arc lies within $\sigma$ of its chord, that check certifies the arc itself, not only its samples. The construction rejects a corner it cannot certify — a reversal, overlapping trims, an exhausted point budget, a lookahead longer than the arc, an unsafe connector or capsule, or an invalid output — and returns no partially rounded route. It is exercised only by its unit tests, and it is not used to justify the safety of the Bézier routes reported here.

### 4.2.6 Time parametrisation and its limit

The generic trajectory generator, distinct from the frozen G12 guide, stamps its sampled polyline as follows. The arc length is `s_k = Σ_{i<k} L_i`, the time is `t_k = t_0 + s_k/v_nom`, the attitude at each knot is the heading of the outgoing segment, `atan2(Δz, Δx)`, and the terminal twist is zero. `sample_reference()` interpolates position linearly between knots and holds the outgoing-segment attitude until the next knot.

Two consequences are stated rather than hidden. At an internal corner the reference attitude jumps, because the outgoing heading changes discontinuously; the sampler does not smooth it. And the construction has no acceleration, pitch-rate or thruster-feasibility guarantee: it is a reproducible time base for a geometric path, not a dynamically feasible trajectory. The frozen runs do not execute this trajectory open-loop; they execute the closed loop of §4.3–§4.5, and the time stamp is used only for records and diagnostics.

## 4.3 Guidance: finite progress and lookahead

### 4.3.1 Generic finite-segment projection

The generic module `guidance/progress_projection.py` works on the ENU x–z plane only. For the active segment from `p_i` to `p_{i+1}` with length `L_i` and unit tangent `t_i`, the raw projection of the measured position `P` is `λ_i = ((P − p_i)·t_i)/L_i`, the clipped fraction is `μ_i = clip(λ_i, 0, 1)`, the projection point is `q_i = p_i + μ_i L_i t_i`, and the projected arc is `s_i = S_i + μ_i L_i`, where `S_i` is the cumulative length at `p_i`. The along-track and cross-track residuals are `(P − q_i)·t_i` and `−(P − q_i)_x t_{i,z} + (P − q_i)_z t_{i,x}`.

Segments are admitted sequentially, not searched globally. Starting from the active segment, a segment is admitted while it is not the last one, its end lies within the forward window `[s_prev, s_prev + W]`, and either the distance from `P` to its end is at most the local radius `r_i = min(r_cfg, 0.45 L_i, 0.45 L_{i+1})` or the projection has passed the end (`λ_i ≥ 1`) with `|cross| ≤ r_i`. At most a fixed number of switches is admitted per call. The preceding segment is kept for diagnostics only; it cannot become active again. Among the admitted segments plus that diagnostic one, the candidate with the smallest distance to the projection point wins, with ties broken by smaller projected arc and then smaller index.

Progress is committed, not reported raw:

`s_commit = min( max(s_prev, s_proj), s_prev + W, s_prev + |P − P_prev| + ε )`.

The first term prevents retreat, the second limits how far the window can be jumped, and the third limits progress to the displacement actually travelled plus a slack. The invariant `0 ≤ s_prev ≤ s_commit ≤ L` holds by construction, and the active index never decreases. The displacement bound limits what the module reports; it is not a proof of physical reachability, because a vehicle can be displaced by a current without travelling along the path.

The window `W`, the slack `ε`, the switch radius, the maximum number of switches and the terminal distance are configuration values of this module. No run in the formal matrix or in S4 uses it; the frozen runs use the separate G12 guide of §4.3.3. The values are therefore kept symbolic here, and a configuration table is given only in the phase-A tests that exercise this module.

### 4.3.2 Generic fixed-lookahead LOS

The generic line-of-sight stage takes the committed arc and looks ahead a fixed distance: `s_target = min(s_commit + Δ, L)`, then points at the interpolated target, `θ_LOS = atan2(z_target − z, x_target − x)`. If the target coincides with the current position, the stage holds the caller's previous pitch reference; if there is none, it uses the final tangent; for a singleton path it uses the measured pitch.

This is a finite-polyline lookahead, not the classical infinite-line LOS. The difference matters at corners: the lookahead line cuts the corner, and the law has no intrinsic obstacle check. The executed swept clearance is therefore measured separately, on the trajectory, and never inferred from the guidance geometry.

Two outputs are deliberately neutral. The pitch-rate reference is zero; it is a baseline, not the derivative of the pitch target. And `terminal_ready` indicates only that a handoff is eligible; it is not arrival, and it does not reduce the speed. The caller must hand over to a terminal phase.

### 4.3.3 Frozen G12 guide used in the formal matrix

G12 is a separate implementation, not a call to `project_progress()`. It keeps its own projection window, its own lookahead and its own speed and pitch laws. Its configuration is the G12 entry of the guidance-group table in the transient study, frozen on 7 November 2026; it is not the feasible_v2 default, and it is the only guidance configuration used by the formal matrix. Table 4.3 lists the values that matter for interpreting the results.

**Table 4.3.** Frozen G12 configuration.

| Parameter | Value | Effect |
|---|---|---|
| Cruise speed | 0.48 m/s | Reference speed on straight sections |
| Turn speed | 0.10 m/s | Lower bound of the bend-dependent speed |
| Lookahead | 2.3 m | Distance from committed progress to the target |
| Preview length | 2.0 m | Window over which the bend is measured |
| Bend threshold | 0.35 rad | Bend at which the speed reaches the turn value |
| Pitch limit | 70° | Reference pitch envelope |
| Pitch-rate limit | 0.20 rad/s | Slew limit on the pitch reference |
| Speed-rate limit | 0.02 m/s² | Slew limit on the speed reference |
| Launch tolerance | 5°, 0.05 rad/s, 0.5 s | Alignment gate before the run starts |
| Arrival hold | 0.5 m, 2 s | Goal region and dwell |

The guide projects the measured position onto the segments whose arc lies in `[s_progress − 0.2, s_progress + 3.0]`, takes the nearest, and advances `s_progress` monotonically. The target is the point at `s_progress + 2.3 m`. The speed is set by a geometric preview rather than by a tracking error: twelve tangents are sampled over the next 2 m, the bend is the difference between the largest and smallest heading, and the speed falls from cruise to turn as the bend grows, reaching the turn speed at 0.35 rad. This is a preview of the route's curvature, not a response to the error that the vehicle is making.

The pitch command combines the geometric course with the measured transverse motion. The course to the target is `χ = atan2(z_target − z, x_target − x)`. The command adds the measured flight-path correction, `θ_cmd = χ + atan2(w, max(0.08, u))`, so that the nose is raised by the angle between the body axis and the actual direction of travel. The guide also computes the body-frame component of the current, `w_c = v_x sinθ − v_z cosθ`, and records it separately from `w − w_c`, the residual transverse motion; the two are diagnostic, and the sum used in the command is the measured `w`. The command is then clipped to ±70°, and the applied reference is slewed at 0.20 rad/s. Within 1.5 m of the goal the speed is further limited by `max(0.08, 0.25·d)`, and below 0.3 m the speed and the pitch are set to zero.

The launch logic is a state, not a check. Until `t = 2 s` the reference is zero; after that the guide waits for the pitch error to stay within 5° and the pitch rate within 0.05 rad/s for 0.5 s, and only then releases the speed. A run that never satisfies the alignment condition never starts, which is recorded rather than retried.

The group was selected by a uniform screen of four cruise speeds and three lookaheads, each combination applied unchanged to the three current levels. That screen is a selection procedure, not a robustness study, and no robustness claim is attached to it.

### 4.3.4 Terminal phase ownership

`terminal_ready` and arrival are different events. Arrival in the frozen chain is a property of the executed state: the vehicle must be within 0.5 m of the goal and stay there for 2 s. The guide's own hold timer implements the dwell; the acceptance check recomputes it from the record.

Two terminal constructions exist. The frozen S1–S3 chain uses G12's hold: the reference goes to zero inside 0.3 m and the dwell is timed on the measured distance. The S4 terminal variant adds a 4 m horizontal approach before the goal, so that the last segment is a straight line rather than a corner, and the separate sampled terminal approach explores a finite set of candidate terminal manoeuvres with short rollouts and a state-agreement guard. The latter is an optional implementation; its candidates, rollout horizon and guard are reported with that experiment and are not part of the frozen matrix. Agreement between a rollout prediction and the executed step is a numerical check, not a reachability theorem, and an exhausted candidate set is reported as `UNKNOWN`, not as global infeasibility.

## 4.4 Underactuated surge/pitch control

### 4.4.1 Control objective and two interfaces

The vehicle has no direct heave force. A depth change is produced indirectly: a pitch change tilts the thrust vector, and the vertical velocity component `u sinθ` then moves the vehicle up or down. The heave velocity also contributes, through `−w cosθ`, and it is not negligible during transients; a statement that pitch alone determines depth would be wrong.

Two controller interfaces exist. The baseline interface consumes a time-stamped trajectory reference. It forms the forward error `e_f = cosθ(x_d − x) + sinθ(z_d − z)`, the surge reference `u_c = clip(u_d + k_x e_f, ±u_max)`, the direction `s_u = +1` if `u_c ≥ 0` and `−1` otherwise, the pitch correction `Δθ = clip(s_u k_z (z_d − z), ±Δθ_max)` and the pitch reference `θ_c = θ_d + Δθ`. Here $z$ is height, positive upward. A target above the vehicle gives a positive $z_d-z$: the correction is nose-up while moving forward and nose-down while reversing. A target below reverses those signs.

The formal allocated controller does not use this outer loop. The frozen G12 guide supplies `BodyGuidance3DOF(u_c, θ_c, q_c)` directly, and the position-to-surge and depth-to-pitch gains are set to zero in the allocated configuration. The baseline gains are therefore not active in the formal S1–S3 trials, and presenting them as if they were would misdescribe the runs.

### 4.4.2 Inner loop, rate feedback and restoring feedforward

With the target in hand, the controller forms three errors: `e_u = u_c − u`, `e_θ = wrap(θ_c − θ)` and `e_q = q_c − q`. The raw requests are

`X_raw = K_{p,u} e_u + K_{i,u} I_u`

and

`M_raw = K_{p,θ} e_θ + K_{i,θ} I_θ + K_q e_q + k_ff sinθ`.

The rate term uses the measured pitch rate directly. It is not a numerical derivative of the wrapped angle error, which would differentiate a discontinuous signal at every wrap and amplify the discretisation of the feedback. The formal loop uses simulator ground truth, so this choice is about correctness of the signal, not about noise performance; a claim of noise improvement is not supported by these runs.

The feedforward term cancels the synthetic restoring moment of Chapter 3. It is model-dependent by construction: it uses the same coefficient that the model applies, and its benefit can only be attributed by a comparison with the term disabled. The controller does not add a current feedforward; the current is handled in the guidance stage, through the measured transverse motion of §4.3.3, not by a controller term.

Table 4.4 lists the two gain sets. They are different configurations, not two tunings of one controller.

**Table 4.4.** Controller configurations.

| Quantity | Baseline (`cascaded_pid_3dof_baseline`) | Allocated (formal) |
|---|---|---|
| Position-to-surge gain | 0.35 | 0 |
| Depth-to-pitch gain | 0.20 | 0 |
| Surge proportional | 15.0 | 25 |
| Surge integral | 1.5 | 3 |
| Pitch proportional | 12.0 | 20 |
| Pitch integral | 0.5 | 1 |
| Pitch-rate gain | 6.0 | 22 |
| Restoring feedforward | 0 | 6 |
| Wrench limits | 20 N, 8 N·m | 10⁶ (delegated) |
| Integral limits | 4, 1 | 4, 1 |

## 4.5 Saturation, integral update and allocation

Two saturations exist and they must not be confused. The controller's effective limit is `min(controller limit, navigation limit)` on each channel when the navigation layer supplies one. The formal allocated configuration instead sets the controller limits to 10⁶ and delegates physical saturation entirely to the joint allocator, so that the requested wrench recorded by the controller is the unclipped request and the allocated wrench is the scaled one.

Integration is conditional. At each step the controller forms `I_cand = clip(I_prev + e·h, ±I_max)` and the corresponding raw output, using the proportional, rate and feedforward terms as well. The candidate is accepted if the raw output is inside the effective limit; it is also accepted when the output is saturated but the error drives it back toward the feasible interval, that is, when the raw output exceeds the limit and the error is negative, or when it is below the negative limit and the error is positive. Otherwise the previous integral is retained. The rule prevents the integral from growing while the output is saturated in the direction that saturation already imposes; it does not guarantee the absence of overshoot or a zero terminal error, which are empirical outcomes.

The joint allocator inverts the two-thruster map and scales both thrusts by one factor:

`T_u = (X − 4M)/2`, `T_l = (X + 4M)/2`, `α = min(1, 15/max(|T_u|, |T_l|))`.

The scale is applied to both thrusts, so the allocated wrench is `α·(X, M)`: the direction is preserved and only the magnitude is reduced. The feasible region is the coupled diamond `|X| + 4|M| ≤ 30` of Chapter 3. Independent limits on X and M cannot represent it, because a request can satisfy both scalar limits and still lie outside the diamond.

The allocated controller adds a second mechanism. After the allocation it back-calculates the integral memory from the difference between the allocated and the raw wrench, `ΔI = h·(allocated − raw)/(K_i·T_track)` with `T_track = 1 s`, and clips the result to the integral limit. The controller still returns the **raw** wrench, not the allocated one; the gateway independently repeats the allocation, and the transaction records the thrusts that were actually applied. Three quantities therefore appear in the record and must be reported separately: the requested wrench, the controller's predicted allocated wrench, and the applied command. They differ on saturated steps and on watchdog steps, where the applied thrust is forced to zero.

Bounded integral memory is a code invariant: the stored value is clipped at every update and the back-calculation cannot exceed the limit. It is not a stability theorem, and it does not imply that the closed loop is free of overshoot.

## 4.6 Execution state and implementation summary

The run moves through a small number of states, listed in Table 4.5. The transition conditions are stated in terms of the measured state and of the accepted feedback, not of the reference.

**Table 4.5.** Execution states.

| State | Entry | Exit |
|---|---|---|
| Idle | Controller reset | Valid feedback and a target |
| Arming | Reference zero until 2 s; alignment gate | Pitch error ≤ 5° and rate ≤ 0.05 rad/s for 0.5 s |
| Tracking | Launch released | Terminal region entered, or a failure |
| Terminal | Within 1.5 m of the goal, speed tapered | 0.5 m held for 2 s |
| Arrived | Dwell satisfied | End of run |
| Zero-thrust on fault | Stale or invalid feedback | Trial shutdown; a new run requires a fresh valid start |
| Failed | Rejected request, exception or timeout | End of run, record retained |

Control consumes exactly one accepted state per step. The next feedback is read only after the previous transaction has been accepted and written; a stale command, a discontinuous state or a malformed reply stops control and forces zero thrust rather than extrapolating. The transport-level details are those of §3.6 and are not repeated here.

> **[Placeholder — Figure 4.3: execution state diagram. To be inserted here.]**

The method-to-evidence mapping is summarised in Table 4.6. It is the bridge to Chapter 5: each component that the evaluation exercises has a recorded diagnostic and a test that exercises it.

**Table 4.6.** Traceability from method to evidence.

| RQ2 component | Method | Recorded diagnostic | Test |
|---|---|---|---|
| Route construction | A* / scene geometry / post-processing | Path, clearance, rejection reason | Geometry checks (Chapter 5) |
| Progress and lookahead | G12 projection and target | Progress, target, path error | Tracking and arrival checks |
| Control | Cascaded PID with feedforward | Requested wrench, integrals, pitch error | Step and tracking checks |
| Allocation | Joint inversion and scaling | Allocated wrench, α, applied thrust | Allocation and saturation checks |
| Execution | State machine and watchdog | State transitions, zero-thrust steps | Transport and abort probes |
