# 3 System Model and Architecture

This chapter fixes the object of study. It defines the mission and its success criteria (§3.1), the frames, state and assumptions the rest of the thesis relies on (§3.2), the longitudinal model and its numerical treatment (§3.3), the actuator configuration and the meaning of underactuation (§3.4), the representation of the current (§3.5), and the software architecture that carries commands and state between the components (§3.6). Equations are numbered; the kinematic and dynamic equations are typeset in the final version, and the complete six-degree-of-freedom configuration file is reproduced in Appendix A. The parameters are given here rather than in the appendix because they determine whether any result in later chapters can be interpreted or reproduced.

## 3.1 System scope and requirements

The task is a point-to-point transit of a single unmanned underwater vehicle in the longitudinal plane. The vehicle starts at a given position and attitude, must reach a goal region without touching the obstacles of a map that is known before the run, and must remain within the attitude envelope of the vehicle while doing so. The map consists of rectangular obstacles with fixed extents; the start and the goal are given as points in the planning plane; the state used by the controller is the simulation ground truth. Nothing in the mission requires the vehicle to discover the map, to estimate its own state, or to react to anything that was not known at launch.

The inputs of a run are therefore the map, the start and goal, the initial state, and one current level. The outputs are the executed trajectory, the sequence of commands and applied actuator values, and the records that make the run auditable: the transaction log, the state log, the command log, the pose log and a verdict produced by the acceptance checks. The distinction between the reference path and the executed trajectory is maintained throughout: the path is an input to guidance, the trajectory is what the dynamics produce, and only the latter is judged.

Five requirements follow, and each is stated so that it can fail.

- **Safety.** The swept clearance between the vehicle and the inflated obstacle set must remain above a fixed threshold for the whole run, not only at the sampled path vertices.
- **Arrival.** The vehicle must enter the goal region and stay within it for a dwell time, within a fixed mission time. Arrival is judged on the executed trajectory, not on the reference.
- **Attitude envelope.** The pitch reference is limited, and the measured pitch must stay inside a wider acceptance limit; exceeding it fails the run even if the vehicle arrives.
- **Tracking.** The path-relative error must stay below an RMS bound and a maximum bound over the complete record.
- **Auditability.** Every run must leave a complete record from which the inputs, the commands, the applied thrusts and the resulting motion can be reconstructed, and failed runs must be retained rather than replaced.

The numerical values of these thresholds belong to the validation protocol and are fixed in Chapter 5. What matters here is that the requirements are properties of the executed trajectory and of the record, not of the planner's output.

The scope is narrow by construction. Table 3.1 states what is inside it and what is not; the exclusions are not incidental, because each of them would change the model, the controller or the evidence standard.

**Table 3.1.** Scope of the study.

| Element | Inside the scope | Outside the scope |
|---|---|---|
| Map | Static rectangular obstacles, known a priori | Dynamic obstacles, unknown terrain, online mapping |
| Vehicle | One synthetic underactuated UUV | Multiple vehicles, identified hull, real vehicle |
| Motion | Longitudinal x–z transit | Three-dimensional planning, roll and yaw manoeuvres |
| Disturbance | None, or a uniform constant current | Waves, wind, shear, stratification, time-varying fields |
| State | Simulation ground truth | Sensing, estimation, communication delay |
| Evidence | Simulation records | Sea trials, sim-to-real transfer |

## 3.2 Frames, states and model assumptions

The planning plane is a world frame in the ENU convention: the horizontal axis points forward (east) and the vertical axis points up, in metres. The vehicle frame is FRD: the x axis forward, the y axis to the right and the z axis down. Pitch is positive nose-up in both frames, and the pitch rate is positive in the same sense. The longitudinal state is the six-tuple (x, z, θ, u, w, q): horizontal and vertical position, pitch, surge and heave velocities in the body frame, and pitch rate. Heave is kept as a dynamic variable rather than eliminated, because the vehicle has no direct heave actuator and the heave motion is what the pitch–surge coupling produces.

The two frames are connected by fixed transformations, collected in Table 3.2. The vertical offset of twenty metres is a constant translation that places the planning plane inside the Gazebo world; it carries no dynamics. Depth is measured downward from the Gazebo origin and equals twenty minus the planning height, so a planning height of −10 m corresponds to 30 m of depth. The current is defined in the inertial frame and is rotated into the body frame at every step, so its body-frame components change with pitch even when the inertial vector is constant; treating those components as constants is an error that the implementation explicitly avoids.

**Table 3.2.** Frames and unit conventions at the interfaces.

| Quantity | Planning frame | Gazebo ENU | Solver NED / body FRD | Conversion |
|---|---|---|---|---|
| Horizontal position | x_p [m], east | Gazebo x = x_p | solver E = y = x_p; solver N = x = 0 in the longitudinal plane | axis mapping |
| Vertical position | z_p [m], up | z = z_p − 20 | D = 20 − z_p | fixed 20 m offset |
| Depth | — | −z | D | d = 20 − z_p |
| Pitch | θ [rad], nose-up + | θ | θ, nose-up + | same sign |
| Pitch rate | q [rad/s] | q | q | same sign |
| Current | (v_x, v_z) [m/s], z up | — | (v_N, v_E, v_D) = (0, v_x, −v_z) | east and down components |
| Body current | — | — | u_c, w_c | rotation by pitch |
| Relative velocity | — | — | u_r, w_r | body velocity minus body current |

Two modelling decisions are stated here because they recur in every later chapter. First, the state is the true state of the simulator: no estimator, no sensor model and no delay sit between the solver and the controller. This is a deliberate simplification, and it means that a failure in a run can be attributed to planning, guidance, control or actuation, but not to estimation. Second, the model is a six-degree-of-freedom model: the longitudinal equations used for design and analysis are a projection of that model, not a replacement for it, and the solver integrates all six degrees of freedom throughout.

The assumptions under which the results hold are the following.

1. The map is static, known in advance, and made of rectangular obstacles; no dynamic obstacle appears during a run.
2. The current is spatially uniform and constant in time; there are no waves, no wind, no shear and no vertical stratification.
3. The state feedback is the simulation ground truth; there is no perception, estimation or communication delay.
4. The pitch reference is limited, and a measured pitch beyond the acceptance limit is treated as an envelope failure.
5. The thrusters are ideal force sources: no rotor dynamics, no deadband and no lag, with a hard limit of ±15 N per thruster.

Three model layers coexist in the system, and confusing them is the most likely source of over-claiming. Table 3.3 states what each layer is for. The six-degree-of-freedom model integrated by the solver produces the motion that is accepted; the longitudinal reference implementation exists to design and to interpret, and to provide an independent check of the same longitudinal block; the Python backend exists so that the full case matrix can be run deterministically before the real backend is allowed to start. The three share the same mass, inertia, added mass, damping, restoring coefficient, thrust limits and time step; what differs is the numerical environment, not the parameters.

**Table 3.3.** Model layers and their roles.

| Layer | Implementation | Role | Evidence |
|---|---|---|---|
| Six-degree-of-freedom model | xdyn, through LOTUSim | Integrates the motion used for acceptance | Real-backend matrix |
| Longitudinal reference | Python, independent implementation | Design, interpretation, independent check | Cross-checks against the solver |
| Python three-degree-of-freedom backend | Python, RK4 | Fast deterministic reference runs | Python reference matrix |

## 3.3 UUV dynamics and numerical model

The longitudinal model consists of three force and moment balances and three kinematic relations. The balances do not share a single inertia: the surge balance uses the rigid-body mass plus the surge added mass, the heave balance uses the mass plus the heave added mass, and the pitch balance uses the rigid-body pitch inertia plus the pitch added mass. This distinction matters because the three added masses differ by more than a factor of three in the configuration used here, and a common inertia would misstate both the surge response and the pitch response.

The hydrodynamic terms include linear and quadratic damping and added-mass coupling between surge and heave. The restoring moment is a prescribed synthetic term, not a coefficient identified from a measured centre-of-buoyancy offset. With the values of Table 3.4, the added-mass coupling contributes +3uw to the no-current pitch balance. Omitting it would remove this velocity-coupled moment from the reference model; the thrusters and restoring term can still produce a pitch moment.

Let $\eta=(x,z,\theta)^\mathsf{T}$, $\nu=(u,w,q)^\mathsf{T}$, and $\nu_r=\nu-\nu_c$, with $\nu_c=(u_c,w_c,0)^\mathsf{T}$. In the planning plane the kinematics are

$$
\dot x=u\cos\theta+w\sin\theta,\qquad
\dot z=u\sin\theta-w\cos\theta,\qquad
\dot\theta=q. \tag{3.1}
$$

The longitudinal reference dynamics used by the Python backend can be written without treating current as an independent forcing:

$$
(M_{RB}+M_A)\dot\nu=\tau-C_{RB}(\nu)\nu-C_A(\nu_r)\nu_r-D(\nu_r)\nu_r-g(\theta)+M_A\dot\nu_c. \tag{3.2}
$$

Here $M_{RB}=\operatorname{diag}(m,m,I_y)$, $M_A=\operatorname{diag}(A_u,A_w,A_q)$, $\tau=(X,0,M)^\mathsf{T}$, $g(\theta)=(0,0,k_\theta\sin\theta)^\mathsf{T}$, and $D(\nu_r)\nu_r$ denotes the stated linear and quadratic damping. The reference implementation uses

$$
C_{RB}(\nu)=\begin{bmatrix}0&mq&0\\-mq&0&0\\0&0&0\end{bmatrix},\quad
C_A(\nu_r)=\begin{bmatrix}0&0&A_w w_r\\0&0&-A_u u_r\\-A_w w_r&A_u u_r&0\end{bmatrix}. \tag{3.3}
$$

For zero current, (3.2) expands to

$$
\begin{aligned}
(m+A_u)\dot u&=X-(m+A_w)wq-4u-|u|u,\\
(m+A_w)\dot w&=(m+A_u)uq-6w-1.5|w|w,\\
(I_y+A_q)\dot q&=M+(A_w-A_u)uw-3q-0.5|q|q-k_\theta\sin\theta.
\end{aligned} \tag{3.4}
$$

Thus the effective inertias are 25 kg, 28 kg, and 10 kg m² respectively. In particular, $A_w-A_u=8-5=3$, giving the $+3uw$ term. These scalar equations describe the no-current longitudinal reference; the solver retains its full six-degree-of-freedom state.

Relative to the zero-current equation, the current-dependent increment is

$$
\Delta\tau_c=-C_A(\nu_r)\nu_r+C_A(\nu)\nu-D(\nu_r)\nu_r+D(\nu)\nu+M_A\dot\nu_c. \tag{3.5}
$$

This is an analytical decomposition of the reference equation, not an additional force applied after the hydrodynamic model. It depends on the state, even for an inertially constant current. At F0 it vanishes identically in the equation; agreement of numerical records is checked with stated tolerances rather than assumed to be byte-for-byte equality.

**Table 3.4.** Longitudinal parameters of the synthetic vehicle.

| Quantity | Value | Unit |
|---|---|---|
| Rigid-body inertia | diag(20, 20, 8) | kg, kg, kg·m² |
| Added mass | diag(5, 8, 2) | kg, kg, kg·m² |
| Linear damping | diag(4, 6, 3) | N/(m/s), N/(m/s), Nm/(rad/s) |
| Quadratic damping | diag(1, 1.5, 0.5) | N/(m/s)², N/(m/s)², Nm/(rad/s)² |
| Prescribed pitch restoring moment | −6 sin θ | Nm |
| Integration | RK4, Δt = 0.05 | s |
| Verification steps | 0.025 and 0.0125 | s |

The table is a projection. The configuration loaded by the solver is six-degree-of-freedom, with diagonal rigid-body inertia, added-mass and damping matrices. The remaining diagonal entries and the full actuator geometry belong in Appendix A. The velocity-dependent Coriolis terms provide coupling; they are not off-diagonal entries of the specified mass or damping matrices.

The values are synthetic and chosen to be interpretable, not identified from a hull. In particular, the restoring coefficient is prescribed directly rather than derived from measured hydrostatics. The model supports statements about this configured system; it does not support predictions for a particular physical vehicle.

The equations are integrated with a fixed-step fourth-order Runge–Kutta scheme at 0.05 s, which is also the control period. No variable-step integrator is used, because the sequence of state and command records has to be uniform in time for the replay and continuity checks of §3.6. Two shorter steps, 0.025 s and 0.0125 s, are used only for the step-refinement check described in Chapter 5; they are not used to produce any accepted result. The thrusters are modelled as ideal force sources, so the applied force is the commanded force after allocation, with no first-order lag.

## 3.4 Actuation and underactuation

The vehicle has two reversible axial thrusters at the same longitudinal station, one above and one below the centre line, both pointing along the positive body x axis. Each thruster is limited to ±15 N. Their forces map to the generalized force as follows.

$$
\begin{bmatrix}X\\Z\\M\end{bmatrix}
=\underbrace{\begin{bmatrix}1&1\\0&0\\-0.25&0.25\end{bmatrix}}_{B}
\begin{bmatrix}T_u\\T_l\end{bmatrix},\qquad |T_u|,|T_l|\leq15\,{\rm N}.
$$

The configuration matrix, with rows for surge force, heave force and pitch moment, is `[[1, 1], [0, 0], [−0.25, 0.25]]`. Its rank is two. The image of the matrix spans surge force and pitch moment and contains no heave force, so the vehicle is underactuated in the precise sense that the set of generalized forces it can produce is a two-dimensional subspace of the three-dimensional space of longitudinal forces and moments. The underactuation comes from the absence of a direct heave channel, not from a controller that chooses not to use an available actuator. The distinction is not semantic: a vehicle with a heave thruster that is left unused could use it in an emergency, whereas this vehicle cannot.

Because the map from the two thruster forces to surge force and pitch moment is square and invertible, the allocation is a direct inversion:

$$
T_u=\frac{X-4M}{2},\qquad T_l=\frac{X+4M}{2},\qquad
|X|+4|M|\leq30.
$$

The inequality is the image of the per-thruster limits under this inversion, and it defines the feasible set: a diamond in the force–moment plane whose extreme points are ±30 N of pure surge and ±7.5 N·m of pure moment. The two extremes cannot be attained simultaneously; on the boundary at least one thruster is at its limit, and the other is fixed by the balance between the requested force and the requested moment.

When a request falls outside the diamond, the implementation does not clip the two thrusters independently. It computes the unclipped pair, forms the scale factor `α = min(1, 15 / max(|T_u|, |T_l|))`, and multiplies both by α. Scaling both by the same factor preserves the direction of the requested force–moment vector and only shortens it, which is the behaviour the controller expects; independent clipping would rotate the vector and change the intent. The requested pair, the allocated pair, the applied pair and α are all logged for every control step.

The controller's anti-windup uses the applied generalized force rather than the requested one. This is the point where the allocation and the controller interact: if the controller integrated the request while the vehicle delivered the scaled value, the integral state would grow during saturation and the loop would recover late. Feeding back the applied value closes that gap without changing the nominal controller. The scheme has no redundancy to exploit — with two thrusters and two requests there is nothing to redistribute — so the allocation is deliberately simple. Its interface contract is summarised in Table 3.5, and its use inside the control loop is described in Chapter 4.

**Table 3.5.** Actuator and allocation contract.

| Item | Definition |
|---|---|
| Thrusters | Two reversible axial, at (0, 0, ∓0.25) m, along +x |
| Limits | ±15 N per thruster |
| Mapping | X = T_u + T_l; Z = 0; M = 0.25 (T_l − T_u) |
| Configuration matrix | [[1, 1], [0, 0], [−0.25, 0.25]], rank 2 |
| Feasible set | \|X\| + 4\|M\| ≤ 30 |
| Extremes | 30 N surge, 7.5 N·m moment, not simultaneous |
| Allocation | T_u = (X − 4M)/2; T_l = (X + 4M)/2 |
| Saturation | Uniform scale α = min(1, 15 / max(\|T_u\|, \|T_l\|)) |
| Logged per step | Requested, allocated, applied, α |
| Anti-windup input | Applied generalized force |

## 3.5 Current representation

The current is defined in the inertial frame as a horizontal and a vertical component in metres per second. It enters the model only through the relative velocity between the vehicle and the water, never as a direct displacement of the trajectory. This is the modelling choice that makes the constant-current experiments interpretable: the vehicle is not translated by the current, the hydrodynamic forces are computed from the motion of the water relative to the hull, and a constant current therefore appears as a bias in the force balance rather than as a moving frame.

In the longitudinal reference, the body-frame current follows the same rotation as the velocity transformation:

$$
\begin{bmatrix}u_c\\w_c\end{bmatrix}
=\begin{bmatrix}\cos\theta&\sin\theta\\\sin\theta&-\cos\theta\end{bmatrix}
\begin{bmatrix}v_x\\v_z\end{bmatrix},\qquad
\begin{bmatrix}\dot u_c\\\dot w_c\end{bmatrix}
=\begin{bmatrix}-q w_c\\q u_c\end{bmatrix}. \tag{3.6}
$$

The solver uses the corresponding full-attitude transformation. The body-frame components therefore change as the vehicle pitches, even when the inertial vector is constant.

Three current levels are used, listed in Table 3.6. They are the only environmental variable inside a scene: the same scene, the same initial states and the same controller parameters are used at every level, and the levels are not tuned separately. The zero level is the baseline against which the other two are compared, and the two non-zero levels differ in direction rather than in magnitude, so that a directional effect cannot be confused with a magnitude effect.

**Table 3.6.** Current levels.

| Level | (v_x, v_z) [m/s] | Direction | Role |
|---|---|---|---|
| F0 | (0, 0) | None | Baseline |
| F1 | (−0.05, 0) | Horizontal, against the transit | Horizontal bias |
| F2 | (0, +0.05) | Vertical, upward | Vertical bias |

The prescribed-current model is limited to the assumptions of §3.2: a current that is constant and spatially uniform. A measured, time-varying series violates the first of these, and its use in this thesis is therefore a separate, descriptive demonstration rather than part of the formal matrix. Within the formal matrix, the three levels test whether the loop rejects a constant bias, not whether it survives a realistic current field.

## 3.6 System architecture and data contracts

The system is assembled from four kinds of component: the mission and planning code, the controller and allocator, the dynamics solver, and the simulator that hosts the world. They exchange data over three transports, listed in Table 3.7. The choice of transport is not stylistic. The Python components share a process and a type system, so they exchange objects directly. The Gazebo plugin accepts only ROS messages, so the display path uses ROS 2 topics. The solver exposes only a WebSocket server, so the command and state path goes through a gateway that reads and writes JSON lines; the file in the middle decouples the controller's clock from the solver's clock, which is what allows a run to be replayed.

**Table 3.7.** Transports.

| Transport | Connects | Why it is used |
|---|---|---|
| Python protocol, in process | Mission, planner, controller, physics | No serialisation, statically checkable |
| ROS 2 topics, DDS | Trial process and the LOTUSim/Gazebo plugin | The plugin only accepts ROS messages |
| JSONL files and WebSocket | Trial process, gateway, xdyn | The solver only offers a WebSocket server; the file decouples timing |

**Figure 3.1.** Portrait system architecture and closed-loop data flow; LaTeX source: `figures/system_data_flow.tex`.

### 3.6.1 Data flow

A control step proceeds as follows. The controller computes a surge force and a pitch moment, publishes them on the vehicle command topic for the visualisation path, and appends them to the command file as a record with a sequence number, a timestamp and the two generalized forces. The gateway reads the file incrementally and admits a record only if the sequence number is strictly increasing and the timestamp does not go backwards; a partially written line is not committed, and the read offset is not advanced, so the next attempt sees the same bytes. The simulator's request for the next step carries its current state; the request is accepted only if the step is exactly 0.05 s, there is one vessel, and the time is contiguous with the previous step, and the state itself is checked for continuity against the previous state before it is used.

If the command is fresh, the gateway forwards the allocated thrusts to the solver; if it is not, both thrusters are forced to zero and the step is recorded as one in which no command was applied. The solver's reply is checked for the expected time, for a unit quaternion, and for a depth, speed and angular rate inside the bench envelope. The accepted reply is written to the transaction log in full and to a compact state log, and is passed back to the simulator unchanged, byte for byte, so that the simulator and the record cannot diverge.

### 3.6.2 Interface contracts

The interface invariants are collected in Table 3.8. They are stated as contracts because each of them corresponds to a failure that the architecture is designed to make visible rather than silent.

**Table 3.8.** Interface invariants and the action taken when they are violated.

| Interface | Invariant | Action on violation |
|---|---|---|
| Command file | Sequence strictly increasing; timestamp non-decreasing; complete lines only | Line not committed; offset not advanced |
| Simulator request | Step exactly 0.05 s; one vessel; time contiguous | Request rejected; run fails |
| State feedback | State change within 1e-5; quaternion product with the previous one within tolerance | State rejected as discontinuous |
| Applied command | Command age no more than one step | Both thrusters forced to zero |
| Solver reply | Time equal to start plus one step; quaternion norm within 1e-3 | Reply rejected |
| Bench envelope | Depth 15–45 m; speed at most 1.5 m/s; angular rate at most 0.8 rad/s | Reply rejected |

### 3.6.3 Integrity checks

These checks exist because each of them protects a different claim, and conflating them is how a system ends up with evidence that looks complete but proves nothing. Table 3.9 separates the three concerns. A fresh command protects the vehicle: a stale but syntactically valid command would be executed as if it were current. A continuous state protects the closed loop: a state that has been reset, replaced or replayed would make the recorded trajectory describe a different run from the one that was controlled. An intact record protects the claim: without it, the numbers in a results table can no longer be traced to a run.

**Table 3.9.** Three integrity checks and what each protects.

| Check | Protects | Failure mode it excludes |
|---|---|---|
| Command freshness | The vehicle | Stale-but-valid command |
| State continuity | The closed loop | Reset, replacement or replay of the state |
| Evidence integrity | The claim | Post-hoc editing or incomplete records |

### 3.6.4 Gate placement

The gate is the component that turns these checks into an admission decision, and its place in the architecture is between the frozen artefacts and the real backend. Four operations define it: sealing, which compresses source, configuration, runtime and the evidence index into one release hash; evaluation and guarding, which decide before each launch whether the real backend may start; record binding, which ties a finished record to that release; and analysis, which audits the raw record afterwards. The hash chain, the three probes and the per-file audit are part of the validation protocol and are described in Chapter 5. Chapter 3 states only where the gate sits and what it is for, because the architecture has to be readable without the audit details.

Two consequences of this design are worth stating. The records are written by the process that also makes the decisions, so they are not independent evidence of correctness; they are evidence of what happened, and the gate's job is to make the record's provenance checkable. And the visualisation path is not the motion path: the Gazebo pose is a rendering of the solver state, so a run that looks correct in the scene but fails the record checks is a failed run.

Chapter 4 takes these definitions as given and specifies the guidance, control and allocation computations that produce the commands described here.
