# Appendix B  Record-level results

This appendix holds the completeness evidence that the chapter summarises. Each table is generated from archived acceptance files, audits, reports, and stepwise records by `tools/build_appendix_b.py`; the script and its input hashes are recorded separately. Counts from different tiers are never pooled: B.1 and B.2 belong to the 54-case matrix, B.4 to the S4 D candidate, and B.5 and B.6 to the joint tier.

## B.1 Nominal matrix, record by record

Every record of the 54-case matrix as stored by the final audit. `Arrival` is blank where the record did not complete; the clearance, RMS and maximum-error values for that record describe its truncated prefix.

| # | Scene | Flow | Case | Verdict | Arrival (s) | Clearance (m) | RMS (m) | Max error (m) |
|---|---|---|---|---|---:|---:|---:|---:|
| 1 | S1 | F0 | P0 | pass | 76.30 | 1.731 | 0.219 | 0.449 |
| 2 | S1 | F0 | P1 | pass | 76.15 | 1.716 | 0.217 | 0.444 |
| 3 | S1 | F0 | P2 | pass | 76.50 | 1.732 | 0.221 | 0.453 |
| 4 | S1 | F0 | P3 | pass | 76.30 | 1.742 | 0.221 | 0.451 |
| 5 | S1 | F0 | P4 | pass | 76.45 | 1.717 | 0.217 | 0.444 |
| 6 | S1 | F0 | P0_repeat | pass | 76.30 | 1.731 | 0.219 | 0.449 |
| 7 | S1 | F1 | P0 | pass | 74.80 | 1.645 | 0.241 | 0.424 |
| 8 | S1 | F1 | P1 | pass | 74.65 | 1.627 | 0.238 | 0.422 |
| 9 | S1 | F1 | P2 | pass | 75.00 | 1.631 | 0.243 | 0.427 |
| 10 | S1 | F1 | P3 | pass | 74.70 | 1.619 | 0.242 | 0.421 |
| 11 | S1 | F1 | P4 | **fail** | -- | 1.853 | 0.045 | 0.071 |
| 12 | S1 | F1 | P0_repeat | pass | 74.80 | 1.645 | 0.241 | 0.424 |
| 13 | S1 | F2 | P0 | pass | 72.00 | 1.643 | 0.169 | 0.381 |
| 14 | S1 | F2 | P1 | pass | 71.75 | 1.650 | 0.176 | 0.366 |
| 15 | S1 | F2 | P2 | pass | 72.40 | 1.618 | 0.166 | 0.413 |
| 16 | S1 | F2 | P3 | pass | 71.75 | 1.643 | 0.175 | 0.375 |
| 17 | S1 | F2 | P4 | pass | 72.25 | 1.653 | 0.165 | 0.379 |
| 18 | S1 | F2 | P0_repeat | pass | 72.00 | 1.643 | 0.169 | 0.381 |
| 19 | S2 | F0 | P0 | pass | 122.35 | 1.152 | 0.271 | 0.639 |
| 20 | S2 | F0 | P1 | pass | 122.10 | 1.149 | 0.273 | 0.644 |
| 21 | S2 | F0 | P2 | pass | 122.35 | 1.156 | 0.271 | 0.634 |
| 22 | S2 | F0 | P3 | pass | 122.25 | 1.156 | 0.270 | 0.634 |
| 23 | S2 | F0 | P4 | pass | 122.30 | 1.149 | 0.273 | 0.644 |
| 24 | S2 | F0 | P0_repeat | pass | 122.35 | 1.152 | 0.271 | 0.639 |
| 25 | S2 | F1 | P0 | pass | 117.50 | 1.149 | 0.312 | 0.666 |
| 26 | S2 | F1 | P1 | pass | 116.80 | 1.144 | 0.315 | 0.670 |
| 27 | S2 | F1 | P2 | pass | 117.90 | 1.153 | 0.311 | 0.667 |
| 28 | S2 | F1 | P3 | pass | 118.20 | 1.152 | 0.299 | 0.651 |
| 29 | S2 | F1 | P4 | pass | 118.75 | 1.147 | 0.299 | 0.646 |
| 30 | S2 | F1 | P0_repeat | pass | 117.50 | 1.149 | 0.312 | 0.666 |
| 31 | S2 | F2 | P0 | pass | 112.35 | 1.211 | 0.307 | 0.662 |
| 32 | S2 | F2 | P1 | pass | 111.65 | 1.202 | 0.312 | 0.663 |
| 33 | S2 | F2 | P2 | pass | 113.40 | 1.221 | 0.297 | 0.654 |
| 34 | S2 | F2 | P3 | pass | 113.05 | 1.220 | 0.298 | 0.654 |
| 35 | S2 | F2 | P4 | pass | 111.80 | 1.201 | 0.313 | 0.664 |
| 36 | S2 | F2 | P0_repeat | pass | 112.35 | 1.211 | 0.307 | 0.662 |
| 37 | S3 | F0 | P0 | pass | 136.50 | 1.128 | 0.278 | 0.673 |
| 38 | S3 | F0 | P1 | pass | 136.10 | 1.125 | 0.281 | 0.676 |
| 39 | S3 | F0 | P2 | pass | 136.95 | 1.131 | 0.276 | 0.667 |
| 40 | S3 | F0 | P3 | pass | 137.05 | 1.139 | 0.273 | 0.654 |
| 41 | S3 | F0 | P4 | pass | 136.05 | 1.120 | 0.284 | 0.684 |
| 42 | S3 | F0 | P0_repeat | pass | 136.50 | 1.128 | 0.278 | 0.673 |
| 43 | S3 | F1 | P0 | pass | 134.75 | 1.100 | 0.276 | 0.677 |
| 44 | S3 | F1 | P1 | pass | 134.55 | 1.098 | 0.277 | 0.675 |
| 45 | S3 | F1 | P2 | pass | 135.00 | 1.106 | 0.276 | 0.679 |
| 46 | S3 | F1 | P3 | pass | 135.05 | 1.110 | 0.274 | 0.671 |
| 47 | S3 | F1 | P4 | pass | 134.70 | 1.098 | 0.277 | 0.678 |
| 48 | S3 | F1 | P0_repeat | pass | 134.75 | 1.100 | 0.276 | 0.677 |
| 49 | S3 | F2 | P0 | pass | 129.35 | 0.919 | 0.331 | 0.724 |
| 50 | S3 | F2 | P1 | pass | 129.05 | 0.921 | 0.330 | 0.721 |
| 51 | S3 | F2 | P2 | pass | 129.65 | 0.916 | 0.330 | 0.726 |
| 52 | S3 | F2 | P3 | pass | 129.45 | 0.917 | 0.331 | 0.726 |
| 53 | S3 | F2 | P4 | pass | 129.75 | 0.921 | 0.331 | 0.721 |
| 54 | S3 | F2 | P0_repeat | pass | 129.35 | 0.919 | 0.331 | 0.724 |

## B.2 Repetition against the reference record

Each group repeats its undisturbed P0 case once. `delta p` is the maximum position difference at matched simulation times; `delta terminal` is the difference in the last recorded simulation time. The Python and real columns are separate tiers and are not pooled.

| Group | Python delta p (m) | Real delta p (m) | Real matched steps | Real delta arrival (s) | Real delta terminal (s) |
|---|---:|---:|---:|---:|---:|
| S1/F0 | 0.0e+00 | 0.0e+00 | 1530 | 0.0e+00 | 0.0e+00 |
| S1/F1 | 0.0e+00 | 0.0e+00 | 1500 | 0.0e+00 | 0.0e+00 |
| S1/F2 | 0.0e+00 | 0.0e+00 | 1444 | 0.0e+00 | 0.0e+00 |
| S2/F0 | 0.0e+00 | 0.0e+00 | 2451 | 0.0e+00 | 0.0e+00 |
| S2/F1 | 0.0e+00 | 2.4e-06 | 2354 | 0.0e+00 | 0.0e+00 |
| S2/F2 | 0.0e+00 | 5.1e-04 | 2250 | 0.0e+00 | 5.0e-02 |
| S3/F0 | 0.0e+00 | 0.0e+00 | 2734 | 0.0e+00 | 0.0e+00 |
| S3/F1 | 0.0e+00 | 1.3e-05 | 2699 | 0.0e+00 | 0.0e+00 |
| S3/F2 | 0.0e+00 | 0.0e+00 | 2591 | 0.0e+00 | 0.0e+00 |

## B.3 Implementation checks, rule by rule

The rules are those of Sections 5.3 to 5.6. Values are the recorded measurements; `met` means every criterion of the rule was satisfied.

| Rule | Test | Outcome | Measured value |
|---|---|---|---|
| M1 | Allocation and underactuation | met | Rank 2; heave input identically zero; per-thruster limit within 1e-9 N |
| M2 | Zero input, no current, level, 30 s | met | 600 steps; position drift within 1e-4 m; attitude drift within 1e-4 rad |
| M3 | Zero-state instantaneous response | met | u-dot 0.08 m/s2, q-dot 0.05 rad/s2; finite-step deviations 0.399% and 0.771% |
| M4 | Input removed, no current, 10 s | met | Total mechanical energy including restoring potential did not increase |
| M5 | Step refinement, fixed 20 s schedule | met | Terminal difference 2.73e-10 m between 0.05 s and 0.025 s |
| M6 | Python-xdyn pairing, 20 s | met | F1: 7.5e-11 m and 3.4e-10 deg; F2: 9.0e-11 m and 3.3e-10 deg |
| M7 | Coordinate round-trip and time | met | Position 0 m; rotation 4.5e-16; time step 7.1e-16 s; quaternion norm 2.2e-16 |
| C1 | Speed step 0 to 0.4 m/s, 32 s | met | Settling 2.7 s of 15 s allowed; final-5 s MAE 0.001274 m/s of 0.02; overshoot 0 of 20% |
| C2 | Pitch-reference step, 0 to +/-20 deg, positive and negative | met | Settling 2.1/2.1 s of 15 s; final-5 s MAE 0.229/0.229 deg of 2 deg; overshoot 0.997 deg of 5 deg |
| -- | Depth step, 2 m, outer loop (supplementary, not C2) | met | Depth settling 20.9 s of 40 s; overshoot 0.015 m of 0.20 m; final pitch 0.06 deg of 2 deg |
| C3 | Fault injection, three cases, 12 s | met | Zero thrust 0.05 s (stale state), 0.25 s (state loss), 0.30 s (command loss) after the last delivered command |
| R1 | Pose write-back | met | Coverage 1.00 in all 54 nominal records, against the 0.95 rule |
| R2 | Repetition | met | Maximum position difference 5.1e-4 m; arrival-time difference zero in every group |

C2 is the inner-loop pitch-reference step of Section 5.4 and is reported with its own settling, error and overshoot. The 2 m depth-step bench below it exercises the outer loop and is reported for completeness; it is not a substitute for C2, and the two answer different questions.

## B.4 The S4 D candidate

### B.4.1 Python records (18)

| Case | Verdict | Arrival (s) | Clearance (m) | RMS (m) | Max error (m) | Max pitch (deg) |
|---|---|---:|---:|---:|---:|---:|
| F0/P0 | passed | 60.85 | 1.548 | 0.145 | 0.390 | 53.1 |
| F0/P1 | passed | 61.20 | 1.518 | 0.131 | 0.395 | 48.8 |
| F0/P2 | passed | 61.10 | 1.570 | 0.152 | 0.380 | 55.9 |
| F0/P3 | passed | 60.75 | 1.556 | 0.147 | 0.387 | 53.6 |
| F0/P4 | passed | 61.25 | 1.531 | 0.138 | 0.394 | 50.9 |
| F0/P0_repeat | passed | 60.85 | 1.548 | 0.145 | 0.390 | 53.1 |
| F1/P0 | passed | 60.60 | 1.473 | 0.139 | 0.401 | 41.6 |
| F1/P1 | passed | 61.10 | 1.441 | 0.135 | 0.396 | 48.3 |
| F1/P2 | passed | 60.40 | 1.514 | 0.166 | 0.402 | 45.1 |
| F1/P3 | passed | 60.70 | 1.449 | 0.134 | 0.399 | 45.9 |
| F1/P4 | passed | 60.85 | 1.498 | 0.153 | 0.401 | 43.0 |
| F1/P0_repeat | passed | 60.60 | 1.473 | 0.139 | 0.401 | 41.6 |
| F2/P0 | passed | 56.75 | 1.642 | 0.272 | 0.708 | 72.4 |
| F2/P1 | passed | 57.30 | 1.656 | 0.249 | 0.681 | 72.4 |
| F2/P2 | passed | 57.25 | 1.629 | 0.278 | 0.731 | 72.3 |
| F2/P3 | passed | 56.95 | 1.627 | 0.273 | 0.718 | 72.3 |
| F2/P4 | passed | 57.45 | 1.656 | 0.250 | 0.685 | 72.4 |
| F2/P0_repeat | passed | 56.75 | 1.642 | 0.272 | 0.708 | 72.4 |

Repetition: 1217, 1212 and 1135 matched steps for F0, F1 and F2; zero position, arrival-time and terminal-time differences; state files byte-identical.

### B.4.2 Real-backend pilots (5)

| Trial | Verdict | Arrival (s) | Clearance (m) | RMS (m) | Max error (m) |
|---|---|---:|---:|---:|---:|
| S4/F0/P0 | pass | 60.90 | 1.548 | 0.146 | 0.390 |
| S4/F1/P0 | pass | 60.65 | 1.473 | 0.140 | 0.401 |
| S4/F2/P0 | pass | 56.80 | 1.641 | 0.273 | 0.709 |
| S4/F2/P2 | pass | 57.25 | 1.628 | 0.279 | 0.731 |
| S4/F2/P4 | pass | 57.50 | 1.636 | 0.252 | 0.687 |

The five pilots are not an 18-case real matrix. Their F2 uses the constant upward 0.05 m/s current, not the v10 schedule of the joint tier.

## B.5 Joint tier, matrix records

The 18 initial matrix records of the S4 joint tier. A further 27 repetitions bring each initial state to three runs per flow; they are not reproduced in this table, and their summary is in `artifacts/s4_joint18_20261120_01/joint_matrix_summary.json`.

| Case | Arrival (s) | Clearance (m) | Margin (m) | RMS (m) | Max error (m) | Passed |
|---|---:|---:|---:|---:|---:|---|
| S4/F0/P0 | 60.90 | 1.548 | 0.648 | 0.146 | 0.390 | yes |
| S4/F0/P1 | 61.25 | 1.518 | 0.618 | 0.132 | 0.395 | yes |
| S4/F0/P2 | 61.15 | 1.570 | 0.670 | 0.153 | 0.380 | yes |
| S4/F0/P3 | 60.80 | 1.556 | 0.656 | 0.148 | 0.387 | yes |
| S4/F0/P4 | 61.30 | 1.531 | 0.631 | 0.139 | 0.394 | yes |
| S4/F0/P0_repeat | 60.90 | 1.548 | 0.648 | 0.146 | 0.390 | yes |
| S4/F1/P0 | 60.65 | 1.473 | 0.573 | 0.140 | 0.401 | yes |
| S4/F1/P1 | 61.15 | 1.442 | 0.542 | 0.136 | 0.397 | yes |
| S4/F1/P2 | 60.45 | 1.514 | 0.614 | 0.167 | 0.402 | yes |
| S4/F1/P3 | 60.75 | 1.449 | 0.549 | 0.135 | 0.399 | yes |
| S4/F1/P4 | 60.90 | 1.498 | 0.598 | 0.154 | 0.401 | yes |
| S4/F1/P0_repeat | 60.65 | 1.473 | 0.573 | 0.140 | 0.401 | yes |
| S4/F2/P0 | 60.90 | 1.548 | 0.648 | 0.146 | 0.390 | yes |
| S4/F2/P1 | 61.25 | 1.518 | 0.618 | 0.132 | 0.395 | yes |
| S4/F2/P2 | 61.15 | 1.570 | 0.670 | 0.153 | 0.380 | yes |
| S4/F2/P3 | 60.80 | 1.556 | 0.656 | 0.148 | 0.387 | yes |
| S4/F2/P4 | 61.35 | 1.531 | 0.631 | 0.139 | 0.394 | yes |
| S4/F2/P0_repeat | 60.90 | 1.548 | 0.648 | 0.146 | 0.390 | yes |

## B.6 Factor dose, one row per joint record

All 45 joint-tier records are listed. Dose is the maximum current magnitude recorded in each trial's navigation log over its own execution window. F0 is a control and carries no ratio.

| Record | Level (m/s) | Dose (m/s) | Ratio | Label |
|---|---:|---:|---:|---|
| S4/F0/P0 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P0_repeat | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P0_repeat2 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P1 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P1_repeat | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P1_repeat2 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P2 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P2_repeat | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P2_repeat2 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P3 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P3_repeat | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P3_repeat2 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P4 | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P4_repeat | 0.000 | 0.00e+00 | -- | control |
| S4/F0/P4_repeat2 | 0.000 | 0.00e+00 | -- | control |
| S4/F1/P0 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P0_repeat | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P0_repeat2 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P1 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P1_repeat | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P1_repeat2 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P2 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P2_repeat | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P2_repeat2 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P3 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P3_repeat | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P3_repeat2 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P4 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P4_repeat | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F1/P4_repeat2 | 0.050 | 5.00e-02 | 1.000 | active |
| S4/F2/P0 | 0.050 | 3.55e-04 | 0.007 | **inactive** |
| S4/F2/P0_repeat | 0.050 | 3.55e-04 | 0.007 | **inactive** |
| S4/F2/P0_repeat2 | 0.050 | 3.55e-04 | 0.007 | **inactive** |
| S4/F2/P1 | 0.050 | 3.62e-04 | 0.007 | **inactive** |
| S4/F2/P1_repeat | 0.050 | 3.62e-04 | 0.007 | **inactive** |
| S4/F2/P1_repeat2 | 0.050 | 3.62e-04 | 0.007 | **inactive** |
| S4/F2/P2 | 0.050 | 3.60e-04 | 0.007 | **inactive** |
| S4/F2/P2_repeat | 0.050 | 3.60e-04 | 0.007 | **inactive** |
| S4/F2/P2_repeat2 | 0.050 | 3.60e-04 | 0.007 | **inactive** |
| S4/F2/P3 | 0.050 | 3.53e-04 | 0.007 | **inactive** |
| S4/F2/P3_repeat | 0.050 | 3.53e-04 | 0.007 | **inactive** |
| S4/F2/P3_repeat2 | 0.050 | 3.53e-04 | 0.007 | **inactive** |
| S4/F2/P4 | 0.050 | 3.64e-04 | 0.007 | **inactive** |
| S4/F2/P4_repeat | 0.050 | 3.64e-04 | 0.007 | **inactive** |
| S4/F2/P4_repeat2 | 0.050 | 3.64e-04 | 0.007 | **inactive** |

## B.7 Acceptance checks, per record

Each record is accepted only if all 28 checks hold. The table states what each one establishes, so that a verdict can be read as a set of specific claims rather than as a single number.

| Check | What it establishes |
|---|---|
| `recording_hashes` | Every required raw file is present and hashes to its manifest entry |
| `unchanged_v2_model` | The stored model equals the frozen configuration for this case |
| `fixed_controller_configuration` | The stored controller parameters equal the frozen set |
| `frozen_evidence_binding` | The trial is bound to the release and to its own source snapshot |
| `completed` | The trial reported completion without an error |
| `no_native_crash` | The Gazebo log contains no segmentation fault, core dump or terminate call |
| `clean_shutdown` | No cleanup error and three worker processes exited with 0 or -15 |
| `valid_states` | Every transaction is marked valid |
| `time_contiguous` | Every step is 0.05 s and consecutive steps abut |
| `complete_duration` | The record starts at t = 0 and reaches the arrival time plus 0.1 s |
| `allocation_and_limits` | Re-running the allocator reproduces every applied thrust, within 15 N, with no heave force |
| `watchdog_deadline` | Every stale command was zeroed |
| `no_control_dropouts` | The watchdog never fired while the controller was active |
| `state_envelope` | Position, roll, yaw, pitch, speed and pitch rate stayed inside the envelope |
| `initial_state` | The first state equals the declared initial state |
| `gazebo_pose_mirror` | The pose stream matches the solver within 0.01 m and 1 deg for at least 95% of steps |
| `scene_identity` | Scene, flow and current in the record match the plan |
| `planned_path_valid` | The planned path still passes the geometric checks |
| `navigation_coverage` | The navigation log covers at least all but one step |
| `safety` | Minimum swept clearance at or above 0.90 m |
| `arrived` | The mission's own arrival flag agrees with the recorded arrival time |
| `within_300s` | Arrival at or before 300 s |
| `tracking_rms` | Path RMS at or below 0.35 m |
| `tracking_max` | Maximum path error at or below 0.80 m |
| `controller_state_feedback_evidence` | The controller received a state for every step |
| `post_allocation_aw_reproduced` | The post-allocation anti-windup correction is reproduced |
| `final_zero_applied` | The last four applied commands are exactly zero |
| `saturation_fraction` | Fraction of steps with allocation scale below 0.999 is at most 20% |

## B.8 Provenance of the tables in this appendix

The tables above are emitted by `tools/build_appendix_b.py`. Some implementation-check descriptions and limits in B.3 are fixed in the script; measured C1--C3 values are read from archived acceptance files. The main data sources are listed below.

| Table | Source |
|---|---|
| B.1, B.2 | `artifacts/twin_axial_g12_real_matrix_20261113_01/final_audit_20261114.json`, `artifacts/twin_axial_g12_matrix/python_20261110_01/matrix.json` |
| B.3 | `artifacts/twin_axial_motion/suite_recheck_20261031/*/acceptance.json`, `artifacts/twin_axial_pid/suite_recheck_20261031/*/acceptance.json`, `artifacts/twin_axial_v2_numerics/recheck_20261031/` |
| B.4 | `artifacts/twin_axial_s4_terminal_validation_20261117_01/summary.md`, `artifacts/twin_axial_s4_terminal_real_pilot_20261118_01/summary.md` |
| B.5, B.6 | `artifacts/s4_joint18_20261120_01/joint18_summary.json`, `artifacts/s4_joint18_20261120_01/<record>/navigation.jsonl` |
| B.7 | `ros2/twin_axial_g12_link_v6/acceptance.py` |

The per-case records of the matched sixteen-scenario guidance comparison and of the twelve-scenario terminal-approach suite are not reproduced here; they are complete in their own report directories and are summarised by outcome in Section 6.6.
