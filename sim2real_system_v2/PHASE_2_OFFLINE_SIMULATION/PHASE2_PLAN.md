# Phase 2 plan: from recorded real trials to a calibrated, validated sim (revised 2026-12-01)

**Goal.** The simulated rover behaves like the real rover over every movement it can make
(keyboard and Nav2). Phase 1 records the real behaviour once per surface (the K01-K09
kinematic battery, `real_runs/<surface>_<stamp>/{fit,holdout}`). Phase 2 works from that
dataset alone. It measures the gap, changes only physics parameters that the data can
justify, proves the improvement on unseen trials, and then tests the matched behaviour where
it matters: keyboard driving and SLAM navigation with lidar and with depth.

```
 real dataset (K01-K09, 5+5 per test, telemetry)
   │
 P2-0 intake + QA ── P2-1 enough data? ──(no: another session)
   │
 P2-2 default-sim gap ── P2-3 command-path parity ── P2-4 arc defect (gate)
   │
 P2-5 identifiability ── P2-6 kinematic calibration (the reworked optimiser)
   │
 P2-7 held-out verification ── P2-8 validation in use (keyboard; SLAM nav lidar + depth)
   │
 P2-9 every surface + thesis outputs
```

Conventions: sim-only items run unprompted. Items marked **[rover]** need the rover (ask
first). Code follows the `calibrate_grid_readable.py` style; sources live in
`sim2real_calib/` and are snapshotted to `sim2real_system_v2/`.

---

## P2-0 Intake and quality check of a real dataset

**Status 2026-12-01: built** - `real_trials/intake.py` (gyro alignment with median-lag fallback,
telemetry QA, t_* wheel / IMU descriptors; `--realign` applies). Tested on the partial
light_carpet dataset: camera lag 0.58 s (gyro), the onset rule was ~0.09 s off.

| | |
|---|---|
| Input | `real_runs/<surface>_<stamp>/` (aligned tracks, raw video, `rep<N>_{imu,gyro,wheels,volt,wheel_odom}.csv`, `rep<N>.json`) |
| Exists | `dataset.py rebuild` (features + README), `kinematics.py` (k_* descriptors), `trial_video.py` (videos, made now that the rover is off) |
| To build | **gyro alignment**: re-time each track by cross-correlating the camera yaw rate with `rep<N>_gyro.csv` (±10 ms instead of the ±0.35 s onset rule); **telemetry QA** per trial (missing streams, gaps, voltage range); **wheel-space descriptors** from `rep<N>_wheels.csv`: per-side wheel speed, slip ratio = 1 − body speed / wheel speed, wheel-space ICR (improvement plan B4); **IMU descriptors**: peak forward acceleration and braking deceleration per step |
| Output | `<dataset>/qa/report.md`, re-aligned tracks (originals kept), extended `features.json` |
| Done when | every trial is aligned by gyro (or flagged), every descriptor is recomputed, and the QA table is clean |

## P2-1 Is there enough real data?

`real_trials/sufficiency.py <dataset>` with the pre-registered criteria (precision,
saturation, session effect, fit/holdout equivalence, battery and drift covariates). Stopping
rule: if check 1, 2 or 4 fails, record another **session** **[rover]**, not more repeats in
one session. **To build:** `record_battery.py --add-session` so a finished dataset can take
a third set (`session3`).

## P2-2 The gap before calibration (default sim)

**Status 2026-12-01: report tool built** (`optimize/kinematic_report.py`); Isaac runs at the
light_carpet defaults started (`sim_runs/light_carpet_defaults_K_*`, 4 x 5 in-launch runs).

Sim-only. Run the K battery in Isaac at the default parameters, K = 20 runs as in-launch
repeats (`loop/sim_noise.py --tests K01,...,K09 --in-launch 20`), stored as
`sim_runs/<surface>_defaults_K/`. The report covers:

* per descriptor: mean z, spread z (both directions), Welch z (`dist_score`);
* turning-centre comparison: χ, ICR offsets and sideways slip, real vs sim;
* yaw / speed gain vs curvature and vs speed, real vs sim (the arc defect shows here);
* the sim's own scatter and two-mode features.

**To build:** `optimize/kinematic_report.py <real dataset> <sim dataset>` - the figures and
tables used for both "before" (here) and "after" (P2-7). Thesis RQ1: the size of the gap,
in units of the real rover's own scatter.

## P2-3 Command-path parity (not physics; must precede the fit)

Differences between the two rovers' command paths, which no physics parameter can absorb:

| Difference | Fix |
|---|---|
| keyboard: real `teleop_twist_keyboard` (0.5 / 1.0, latched) vs sim `keyboard_ctrl.py` (0.2 / 0.5, auto-stop) | `ugv_controller_v2/keyboard/keyboard_drive.sh` runs `teleop_twist_keyboard` with the same parameters |
| real driver raises in-place turns 0 < \|w\| < 0.2 to 0.2 (`ugv_driver.py`) | the same rule in the sim's `/cmd_vel` path (a command filter, not body motion) - **decision** |
| the real base holds the last command forever; the sim's twist subscriber holds it too - check | confirm with a stopped-publisher test in Isaac |
| command-to-motion latency (real `k_delay` vs sim) | measured in P2-2; if real latency is clearly longer, a fixed command delay in the sim's command path - **decision** (pipeline, not physics) |

## P2-4 Arc defect (gate for every arc-related parameter)

Known: the sim reaches about 5 % of the commanded yaw rate in arcs (spins about 107 %); no
parameter, solver setting or friction shape fixes it (planar model: friction shape ruled
out). Steps, time-boxed:

1. **Instrument** Isaac: per-wheel joint velocity (target vs actual), contact normal force,
   and longitudinal / lateral friction during K03 / K04 arcs and K02 spins (`run_baked_rover.py`
   sidecar CSV) - drive tracking vs contact.
2. **Minimal repro**: a primitive 4- and 6-wheel skid steer with the rover's dimensions;
   sweep TGS / PGS, position iterations, 240 / 480 / 960 Hz, CPU / GPU, articulation vs
   rigid joints, collider shape, suspension.
3. **Branch**: the repro arcs → asset defect, bisect the USD; the repro fails too → document
   it as a PhysX skid-steer limitation, try physics-only remedies (contact compliance sweep,
   4-wheel + suspension variant; PhysX vehicle "tank" mode as the larger option - **decision**).

Until the gate passes, arc descriptors are reported but kept out of the loss (one
`--features` pattern), so they cannot drag the spin parameters.

## P2-5 Identifiability (which parameters the data can justify)

Sim-only. For each of the 16 searchable parameters: low / mid / high × 5 in-launch runs of
the K battery → the change of every k_* descriptor in units of the sim's own scatter
(Jacobian). The output is a table *parameter → descriptors that move > 3σ*:

* **identifiable** parameters are fitted;
* **degenerate pairs** (wheel vs floor μ) are fitted as one combined value;
* **unidentifiable** ones (expected: `drive_damping`, maybe chassis damping) are frozen at
  documented values.

The stage grouping of P2-6 is taken from this table, not assigned by hand.
**To build:** `optimize/identifiability.py`. Thesis claim: "N of 16 identifiable".

## P2-6 Kinematic calibration (the reworked optimiser)

| | |
|---|---|
| Objective | `dist_score` over the k_* descriptors of the fit set: mean term + one-sided spread term (sim more variable than real), every candidate scored on K = 5 in-launch sim runs |
| Warm start (kinematic, closed form) | from P2-2: `wheel_distance ← D · (real yaw gain / sim yaw gain)` on spins; speed caps from the real saturation plateaus (K01 0.60-0.70 m/s, K02 1.3-1.6 rad/s); ramp limits from IMU peak acceleration and braking |
| Stages (refined by P2-5) | **S1 turn gain**: `wheel_distance` on `k_wgain@rot*`, `k_icr_chi` (+ arcs once P2-4 passes) · **S2 saturation**: `max_linear_speed`, `max_angular_speed` on the K01 / K02 high levels · **S3 transients**: `max_acceleration`, `max_deceleration`, `max_angular_acceleration` on `k_rise`, `k_stop`, `k_ramplag`, `k_pulse`, `k_lag` · **S4 contact**: combined floor μ, `drive_max_force`, middle-wheel μ on gain vs curvature, `k_slip`, `k_walk`, crawl deadband, pulse breakaway · **S5 damping** only if P2-5 shows an effect · **S6** joint refine of every identifiable key, small trust region |
| Search | Nelder-Mead in a trust region per stage (as now). Bayesian optimisation (optuna GP) as an option, with an equal-budget comparison on recorded data (methods result) |
| Exists | `closed_loop.py --real-from` (offline fit loop), `--sim-repeats`, `--spread-weight`, `--spread-sides`, `run_battery_repeats`, `dist_score` |
| To build | `closed_loop.py --features PATTERNS` (stage-specific descriptors); `loop/staged_kinematic.sh` (S1-S6 + warm start); `optimize/kinematic_warmstart.py`; output `surfaces/<surface>_kinematic.yaml` |
| Rule | geometry stays locked, masses measured; the sim body is only moved by PhysX wheel contact |

## P2-7 Held-out verification

`verify_params.py --sim-repeats 20 --real-from <dataset>/holdout` with baseline vs
calibrated, plus session cross-validation (fit on session A and verify on B, then swap). It reports:

* per descriptor: mean / spread / Welch z, before vs after;
* rms per test, and the bootstrap 95 % CI of the change (resampling real trials AND sim runs);
* path errors over every sim × real pair against the real-vs-real floor;
* the turning-centre comparison, before vs after (`kinematic_report.py`);
* `sufficiency.py --sim` (decision stability of the calibrated verdicts).

Claims are stated as equivalence in units of the real scatter (|mean z| ≤ 1), not as percentages.

## P2-8 Validation in use

**a. Keyboard driving.** Scripted key timelines (the real `teleop_twist_keyboard`
semantics: latched commands at 0.5 m/s / 1.0 rad/s, key switches with no stop) driven on
both rovers, never used for fitting. A small **validation battery** `V01..V02` (e.g. a keyed
square and a keyed slalom on the grid) is recorded in Phase 1 like the K tests **[rover]**.
Metrics: endpoint / heading error and mean path deviation, real vs default sim vs calibrated
sim, against the real repeat floor.

**b. SLAM navigation (lidar; lidar + depth).** `navcmp/` (slam_toolbox + Nav2, the same
params file on both rovers) on `courses/grid1x1_square.yaml` (inside the camera view, so
the real rover has overhead ground truth). Conditions: real (n ≥ 5 per stack) **[rover]**,
`sim_default`, `sim_physics` (calibrated; n ≥ 10 each). Metrics per leg:

* success and time;
* path length and deviation from the real mean path;
* goal error and SLAM pose error (real: against the overhead camera; sim: against ground truth).

Hypothesis tested: the real-sim gap shrinks with the calibrated sim (paired by leg,
bootstrap CI). navcmp is built but not yet run on hardware: its first real run is a
shake-down.

## P2-9 Every surface + thesis outputs

Repeat P2-0 to P2-8 per surface (light_carpet, concrete, carpet, padded). Optional hierarchical
fit: rover-level parameters (caps, ramps, drive force) shared across surfaces, and
surface-level ones (combined μ, `wheel_distance`) per surface. This tests which part of the
gap is the rover and which is the floor. Thesis package per surface:

* the sufficiency report;
* the gap before / after;
* the turning-centre figures;
* the identifiability table;
* the held-out verification;
* the keyboard and navigation validation.

Commit the code before each recording so `dataset.json`'s git revision identifies it.

---

## Order and what needs the rover

| # | Item | Needs | Est. |
|---|---|---|---|
| 1 | finish light_carpet K recording (5 + 5) | **[rover]** | 2-5 charges |
| 2 | P2-0 intake + QA tools (gyro alignment, telemetry QA, wheel / IMU descriptors) | sim-only | build now |
| 3 | P2-1 sufficiency on light_carpet → maybe another session | sim-only / **[rover]** | |
| 4 | P2-2 default-sim gap (K battery × 20 runs) + `kinematic_report.py` | Isaac | ~1 h Isaac |
| 5 | P2-3 command-path parity (decisions below) | sim-only | |
| 6 | P2-4 arc instrumentation + minimal repro | Isaac | time-box 1 week |
| 7 | P2-5 identifiability sweep | Isaac | ~3-4 h Isaac |
| 8 | P2-6 kinematic fit (light_carpet) | Isaac | ~4-8 h Isaac |
| 9 | P2-7 held-out verification | Isaac | ~1 h |
| 10 | P2-8 keyboard validation battery (record) + navcmp shake-down and runs | **[rover]** + Isaac | |
| 11 | P2-9 other surfaces | **[rover]** + Isaac | per surface |

Items 2, 4-7 can run while light_carpet recording continues.

## Decisions (user, 2026-12-02)

1. **Keyboard / command bounds (decisions 1, 3, 4).** Keyboard driving is not mimicked.
   It only widens the range of commands the rover can receive. Every test covers the full
   command envelope of the rover's own software. Defaults and bounds come from the fresh
   Waveshare source `ugv_ws-ros2-humble-develop/` wherever it differs from the desktop `ugv_ws`
   (diffed 2026-12-02: the command handling is identical; the only value change is
   `params/teb.yaml`'s rotation shim 0.8 rad/s vs the fresh 1.8):

   | Source (fresh) | Forward speed | Turn rate | Notes |
   |---|---|---|---|
   | `keyboard_ctrl.py` | <= 1.0 m/s | <= 1.0 rad/s | arcs at both limits |
   | `joy_ctrl.py` | <= 0.5 m/s × gear | <= 1.0 rad/s × gear | |
   | Nav2 `param/*.yaml` | controller 0.26 | controller 0.5-1.0; rotation shim 1.8; spin behaviour 0.05-1.0 | smoother 2.5 m/s², 3.2 rad/s² |
   | `ugv_driver.py` | | in place, \|w\| < 0.2 → 0.2 | |

   The K battery (`parallel/kinematic_battery.py`, constants `MAX_LINEAR`, `MAX_ANGULAR`,
   `MAX_ARC`, `MIN_SPIN`, `SMOOTHER_ACCEL`) now spans 0.10-1.0 m/s, 0.05-1.8 rad/s, arcs up to
   (1.0, 1.0), and ramps at 2.5/3.2 and 0.4/1.0. The ugv_driver rule is applied to the sim's
   commands too (`sim_eval.ugv_driver_command`), so both rovers receive the same effective
   command. No validation (keyboard) battery is recorded.
2. **Command latency.** No delay is added to the sim. For the behaviour comparison the delay is
   measured and handled mathematically. The gyro alignment (P2-0) keeps the real rover's
   command-to-motion delay in the tracks; `k_delay` / `k_ramplag` compare it directly, and the
   steady-state descriptors use windows the delay does not reach. It can only be corrected
   after the fact in open loop. In closed-loop navigation (P2-8) a delay changes what Nav2
   does, so it is reported there as a known difference, with a one-condition sensitivity run
   (sim + measured delay) if the navigation gap points at it.
3. **Arc defect.** Treated as a limitation for now. Arc descriptors are reported and kept out
   of the fit loss. P2-4 (instrumentation + minimal repro) stays in the plan as optional
   further testing.
4. **Grids.** Behaviour data: every K trial on the 1 m × 1 m grid. Navigation tests (P2-8):
   a 2 m × 2 m grid with obstacles (`navcmp/courses/grid2x2_box.yaml` is the starting point).
   The overhead camera must cover 2 × 2 m for ground truth (higher mount / `calibrate_grid
   --size 2x2`); if it cannot, SLAM / lidar pose is the reference. Per decision 1, navcmp should
   generate its Nav2 params from the fresh `ugv_nav/param/slam_nav.yaml` (the rover's own
   default) instead of the desktop `params/teb.yaml`.
