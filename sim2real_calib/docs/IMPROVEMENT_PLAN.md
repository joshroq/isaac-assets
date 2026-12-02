# sim2real improvement plan (2026-11-30)

Three workstreams, each split into items we implement **one at a time**. Each item lists
where in the code it lands, why, and when it counts as done. Items marked **[rover]** need
the real rover (ask first). Everything else runs sim-only or on recorded data.

Code style for every item: keep the style of `calibrate_grid_readable.py` (descriptive
locals, a comment above each def) and edit the existing files, not copies.

**Where code lands (v2).** `sim2real_system_v2/` is a copy-snapshot. Edit the sources in
`sim2real_calib/` and refresh with `python3 sim2real_system_v2/make_snapshot.py`. Sim
datasets (draws at fixed parameters) go in `sim2real_calib/sim_runs/`, next to `real_runs/`.

## Status

| Item | State | Where |
|---|---|---|
| A2 repeats in one launch | **done** 2026-11-30 | `sim_batch.run_battery_repeats` (`run_battery` unchanged) |
| A3 distribution score wired in | **done** 2026-11-30 | `optimize/dist_score.py` (finite 5σ missing, per-test, Welch z); `closed_loop.score` uses it when a test has ≥ 2 draws; `closed_loop.py --sim-repeats K --spread-weight w`; `verify_params.py --sim-repeats K` (distribution tables + path errors over all draw × repeat pairs vs the real-vs-real floor) |
| A1 sim noise at fixed parameters | **done** 2026-12-01 | `sim_runs/defaults_20261130_221111/<surface>/report.md`. Concrete defaults: single-draw rms z 3.87–4.34 over 10 launches; in-launch sd ≈ separate-launch sd (median ratio 1.06), so in-launch repeats are valid; sim sd ≈ 1/9 of real (straights ~0), but spins ×2.6 and some R3 arc steps ×8 MORE variable than real (two-cluster); SIM_NOISE_REL ≈ 2.6× too large (median). Default sim spins ~0.42 rad/s and arcs ~0.05 rad/s on EVERY surface; real spins 0.19–0.27 (surface-dependent), real arcs 0.18–0.22. padded (n ≤ 2) and light_carpet (n = 1) real data too thin for spread/σ (light_carpet rms 29 is a σ-floor artifact) |
| A3b one-sided spread penalty | **done** 2026-12-01 (user decision) | `dist_score.score(spread_sides='upper')` default: the loss penalises spread only when the sim varies MORE than the rover; signed spread z still reported both ways. `--spread-sides both` on closed_loop / verify_params restores two-sided. Concrete defaults: 20 of 101 spread terms still penalised (R3 arc-step speeds, R2/T2 spins); loss rms 3.91 → 3.42 |
| Kinematic battery K01-K09 | **done** 2026-12-01 | `parallel/kinematic_battery.py` -> `parallel/sequences/K*.yaml` (labelled steps: regime/group/direction; alignment marker spin first); `--update-config` writes start poses + `k_*` scoring + battery limits into loop_config and rig profiles; `real_trials/dataset.py` BATTERY full = K tests (old = legacy) |
| Kinematic descriptors + ICR fit (B1-B3 extractor) | **done** 2026-12-01 | `optimize/kinematics.py` (Savitzky-Golay velocities; gains, asymmetries, delay/rise/stop, transition/ramp lag, pulse ratio, Mandow ICR fit); called from `features.extract`; tests `optimize/test_kinematics.py`. Sim/real reference point verified identical (base_footprint = middle-hub midpoint) |
| Recorder capture (A7 + sensors) | **done** 2026-12-01, hardware untested | rover_agent emits imu / wheels (/odom/odom_raw) / volt lines; rover_link logs them + step times; record_battery saves rep<N>_{imu,wheels,gyro,volt}.csv, wheel odom vx/wz, battery rest/min/mean/end, resting-voltage floor 10.6, in-trial sag abort 10.25, shuffled round order, 5 repeats default. Fake-rover rehearsal passed |
| Real-trial sufficiency proof | **done** 2026-12-01 | `real_trials/sufficiency.py` (+ `test_sufficiency.py`): 1 precision, 2 saturation, 3 bootstrap decision stability (with `--sim`), 4 session effect (ICC, n_eff), 5 fit/holdout equivalence, 6 battery/drift covariates; pre-registered criteria + stopping rule. Concrete pilot (n=6): fails 1/2/5, session effect 73 % pass |
| Optimiser on kinematic descriptors (B5/B6, staged kinematic fit, warm start) | next - see **`docs/PHASE2_PLAN.md`** (P2-0 … P2-9, revised 2026-12-01) | after the light_carpet K dataset exists |
| tests | done | `loop/tests/test_dist_scoring.py`, `loop/tests/test_sim_noise.py` (run these by name; `test_link_dropout_real.py` in the same folder contacts the rover) |

---

## 0. What the current code actually does (verified 2026-11-30)

**One sim run is compared to the mean of the real repeats, everywhere.**

| Place | What happens | Code |
|---|---|---|
| Optimiser candidate | `BatchObjective.evaluate` calls `run_battery` **once** per candidate: one Isaac launch, one track per test | `loop/closed_loop.py` `BatchObjective.evaluate` |
| Repeated candidates | A re-visited parameter vector returns the **cached** first draw; it is never re-sampled | `BatchObjective.__call__` (`self.cache`) |
| Scoring | `z = (one sim value − real mean) / hypot(real σ, SIM_NOISE_REL·|mean|)` | `closed_loop.score` |
| Sim noise term | A fixed relative table (`SIM_NOISE_REL`) from 7 null runs at **default** parameters (2026-10-14), not at the candidate. Features missing from the table (latency-corrected `tau_v`, `coast_*`, `omega_s*`, `v_ss_max`) get **zero** sim noise | `optimize/calibrate.py` `SIM_NOISE_REL`, `_sim_noise` |
| "before" | One draw, then installed as the incumbent the search must beat | `closed_loop.py` ~L1307–1317 |
| "after" | **Reuses the optimiser's best single draw**; no fresh run. It is the minimum over N noisy draws (selection bias) and is in-sample (same real trials it was fitted on) | `closed_loop.py` ~L1336–1347 |
| Held-out verify | One battery run per parameter set (baseline, calibrated) | `loop/verify_params.py` main |
| Real side | n = 3 repeats (the code warns below `MIN_REPEATS = 5`); carpet held-out had **one** real spin trial | `optimize/features.py` `aggregate` |

Consequences:
- Every per-iteration "rms z before → after" in `RESULTS.md` is in-sample and biased
  toward looking better. Held-out verifies are unbiased on the real side but still use
  one sim draw per side.
- Spins are bistable in Isaac. In the concrete verify, the calibrated T2 spin scored
  z = −8.45 while T6 scored +8.45 in the same run. One draw can land in either mode.
- An unused distribution scorer already exists: `optimize/dist_score.py` (mean term +
  spread term, many sim runs vs many real trials). Only `path_errors.py` imports it.

---

## A. Compare distributions, not one sim draw (sim repeats)

### A1. Measure Isaac's run-to-run noise at fixed parameters
- **New** `loop/sim_noise.py`: run the full battery K = 10 times (separate launches) at
  (a) baseline and (b) `surfaces/concrete_physics.yaml`. Per feature, write the sim mean,
  sd and a bimodality flag (e.g. a gap test on the sorted values) to
  `loop/runs/simnoise_<stamp>/`.
- Also run K = 10 repeats **inside one launch** (see A2) and compare the within-launch
  sd with the across-launch sd. That shows whether in-launch repeats are an honest,
  cheaper substitute.
- Why: replaces the `SIM_NOISE_REL` guess with measured values at the parameters that
  matter, and quantifies spin bistability (fraction of runs in each mode).
- Done when: there's a per-feature sim noise table for both parameter sets, plus a spin
  mode-fraction figure. Sim-only, about 1–2 h of Isaac.

### A2. Repeat the battery inside one Isaac launch
- `loop/sim_batch.py`: `run_battery(theta, plan, workdir, combine_mode, repeats=1)`.
  `concat` repeats the plan K times, shuffling test order per block (so order effects
  don't line up), and `split` returns `{test: [csv_rep1, …, csv_repK]}`. Keep
  `repeats=1` behaviour identical so nothing else breaks.
- Why: the ~50 s Isaac startup dominates. K in-launch repeats cost K × battery time, not
  K × launches.
- Done when: the A1 comparison shows the in-launch sd is close to the across-launch sd
  (otherwise use separate launches for verification).

### A3. Distribution-level score
- `loop/closed_loop.py` `score(sim_feats, targets)` accepts a **list** of sim feature
  dicts per test. It aggregates them with `features.aggregate` and scores through
  `optimize/dist_score.py`. Report two terms:
  - **mean term:** sim mean vs real mean. Use the standardised mean difference for the
    objective, and the n-aware standard error `sqrt(s_r²/n_r + s_s²/n_s)` for reporting
    and significance.
  - **spread term:** does the sim vary as much as the rover does? Log sd ratio.
- Add **per-test rms** and an equal-weight-per-test total next to the current pooled
  rms. R3 and R4 carry 24 features each while T3b carries 1, so the pooled rms is
  dominated by whichever tests have the most features.
- `SIM_NOISE_REL` becomes a fallback used only when K = 1.
- Done when: `score` gives identical numbers to today for K = 1 (regression test in
  `loop/tests/`) and distribution numbers for K > 1.

### A4. Repeats during the search
- `BatchObjective`: `--sim-repeats-search K_s` (default 2–3). The cache stores every draw
  and can top up a promising candidate with more draws, instead of freezing its first one.
- Why: the optimiser stops chasing lucky draws.
- Cost: K_s × battery time per candidate. Do this **after** A2 makes repeats cheap.

### A5. Honest "before" and "after"
- `closed_loop.py` iteration step 6: always re-run the chosen parameters with
  `--sim-repeats-final K_f` (default 10) **fresh** draws, and score "before" with K_f
  draws too. Never report the optimiser's own best draw as "after".
- Label per-iteration numbers **in-sample** in `summary.md` and `viz/session_index.py`
  (the source of `RESULTS.md`).
- Done when: before and after each show mean ± CI over K_f draws, with an in-sample label.

### A6. Held-out verification with uncertainty
- `loop/verify_params.py`: `--sim-repeats K` (default 10) per parameter set. Then:
  - bootstrap the change in rms z, resampling **both** real trials and sim draws
    (2000 resamples, 95% CI)
  - per-test table (rms z per test, baseline vs calibrated, with CIs)
  - spin mode fractions
  - an **equivalence** check per feature: is the sim–real mean difference inside
    ±δ, with δ = real trial-to-trial sd (TOST-style)?
  - print n per test, and flag any test with n < 5 in the report itself
- Re-run on recorded data (`--real-from`) for concrete `iter_02`, and carpet / padded /
  light_carpet where held-out data exists. Sim-only.

### A7. More real repeats [rover]
- Held-out sessions with `--repeats 5` minimum (8–10 for T2, T6, R2, R3, R4). Prefer a
  fresh day, so the held-out check also covers day-to-day variation (battery, floor).
- Log battery voltage per trial as a covariate. The pack sags hard on spins, and the
  failing battery is a known confound.

---

## B. Skid-steer ICR kinematic model (Mandow et al. 2007; Martínez et al. 2005)

Fits the standard skid-steer turning-centre (ICR) model to every real trial and every sim
trial, so the two can be compared on a handful of physically meaningful numbers, not 101
loosely linked features. Then it can become the optimiser's objective.

Model, per step: commanded track speeds `V_L, V_R` and achieved body twist
`(v_x, v_y, ω)`:

    ω   = (V_R − V_L) / (y_L − y_R)
    v_x = (V_R·y_L − V_L·y_R) / (y_L − y_R)
    v_y = x_v · ω

Parameters: `y_L`, `y_R` (left/right tread ICR offsets) and `x_v` (longitudinal ICR
offset, i.e. sideways skid). An ideal differential drive has `y_L = −y_R = B/2` and
`x_v = 0`. Derived quantities to report: expansion factor `χ = (y_L − y_R)/B` (how much
wider the rover turns than its track), asymmetry `y_L + y_R`, and a longitudinal
efficiency `η` (straight-line speed ratio) to absorb speed-scale errors.

### B0. Check that real and sim track the same body point
- Real: `calib/sticker_config.json` `reference_point: chassis_center`, the origin midway
  between the middle-wheel hubs.
- Sim: `/ugv_sim/odom` (`optimize/sim_eval.py` `ODOM_TOPIC`). Find which prim and frame
  this reports in the USD, and whether it is ground-truth chassis pose or wheel odometry.
- Why: any offset d between the two points shows up as fake sideways velocity `ω·d`,
  which corrupts `x_v`.
- Done when: the offset is measured, and corrected in feature extraction if it isn't zero.

### B1. Sideways velocity per step
- `optimize/features.py` `extract`: add `u_k<i>`, the signed body-frame lateral velocity
  over each step's tail, next to `v_k<i>` and `w_k<i>`. Unscored by default.

### B2. ICR fit module
- **New** `optimize/icr_model.py`:
  - Inputs, **command space** (primary): `V_{L,R} = v_c ∓ ω_c·B/2` with B = the physical
    track 0.1745 m, the same for real and sim. This compares "how the platform answers
    /cmd_vel", which is what Nav2 sees.
  - Apply the real driver's spin clamp before fitting (`ugv_driver.py`: when v = 0,
    |ω| < 0.2 is raised to 0.2), or drop those steps.
  - Least-squares fit of `(y_L, y_R, x_v, η)`: pooled over all steps, **and per regime**
    (spins; arcs binned by curvature ω_c/v_c; straights). Per-regime fits are what expose
    the arc defect.
  - Uncertainty: bootstrap over trials, giving a CI per parameter.
- Tests in `optimize/test_icr_model.py`: recover known ICR parameters from synthetic
  tracks, and an ideal diff-drive gives χ = 1, x_v = 0.

### B3. Real-vs-sim comparison in ICR space (offline, existing data)
- **New** `optimize/icr_compare.py --real <iter dirs> --sim <sim dirs>`. Produces:
  - a table of ICR parameters (with CIs) for real, baseline sim and calibrated sim, per
    surface
  - a figure of χ and ω-efficiency vs commanded curvature, real vs sim. Expected:
    consistent real values across spins and arcs, and a sim that collapses at
    non-zero v.
- Run over every `loop/runs/*/iter_*/opt/eval_*` battery as well. Every past Isaac
  evaluation is a (θ → ICR) sample, which gives a **parameter → ICR sensitivity map**
  with no new Isaac runs.
- Done when: the thesis figure exists for concrete, carpet, padded and light_carpet.

### B4. Wheel-space ICR (separates drive tracking from contact slip)
- Real: `rep*_wheel_odom.csv` already logs the base's encoder odometry (10 Hz). Invert it
  with the bringup's track constant to get measured `V_L, V_R`.
- Sim: log the driven wheels' joint velocities (shared with C1).
- Why: if measured wheel speeds follow their targets but the body doesn't turn, the
  problem is contact. If they don't follow, it's the drive.

### B5. ICR as the optimiser objective
- `closed_loop.py`: `--objective icr` (keep `features` as the default until it's
  validated). Loss = Mahalanobis distance between sim and real ICR parameters (covariance
  from the B2 bootstrap), plus the transient features ICR doesn't cover: `tau_v`,
  `coast_*`, `v_ss_max`, `omega_max`.
- Why: a few smooth, physically meaningful targets, instead of 101 noisy, correlated,
  unevenly weighted ones. It is also the structural link between features and parameters
  that the current objective lacks.

### B6. Identifiability from the sensitivity map
- From B3's (θ → ICR) samples, estimate the Jacobian at the fitted point. Report which
  keys are identifiable (and the degenerate pairs, e.g. wheel/floor μ). Derive the stage
  grouping from it, replacing the hand-assigned `calibrate.STAGES`.
- Freeze the unidentifiable keys at documented values. The thesis claim becomes
  "N identifiable of 16 searched".

### B7. Search algorithm (last)
- The current search is Nelder–Mead in a trust region. The concrete stage E ran 24
  evaluations for 16 keys, so the initial simplex (17 points) used almost the whole
  budget. Once B5/B6 shrink the problem to a few keys and A4 provides repeats, switch the
  multi-key stages to a noise-aware Bayesian optimiser (e.g. optuna's GP sampler) or
  CMA-ES.
- Run an equal-budget comparison (NM vs BO) on recorded data as a small methods result.

---

## C. The arc defect

Known so far: the sim reaches about 5% of the commanded yaw rate in arcs vs 107% in spins.
It is independent of all 16 parameters and of the ROS/controller path (direct mode fails
too). Your planar Coulomb model (`docs/param_validation/coulomb_skid.py`) arcs fine.
Calibration makes it slightly worse: lowering `wheel_distance` to fix spins shrinks the
wheel-speed differential (held-out arc turn-rate rms 2.09 → 2.35 on concrete).

### C0. Done 2026-11-30: is it the friction shape? No.
- Variant of the planar model with friction clamped **per axis** ("box", the shape
  constraint solvers approximate) vs the isotropic **cone**:
  cone = 146% of commanded yaw in spins **and** arcs; box = 249–277% in both.
- A per-axis friction clamp doesn't collapse arcs in a slip-regularised model. So that
  simple explanation is out; the remaining candidates are solver-specific (static
  friction anchors, load sharing across 6 rigid contacts, articulation drives).
  Add this to `PARAMETER_TEST_VALIDATION.md` §2.4.

### C1. Instrument Isaac during arcs and spins
- `ugv_controller_v2/common/run_baked_rover.py` (+ `optimize/sim_eval.py` to collect it):
  an optional sidecar CSV per trial with, per wheel, the joint velocity **target and
  actual**, the contact normal force, and the friction force/impulse split into
  longitudinal and lateral (PhysX contact report on the six wheel colliders).
- Run direct-mode T4 and T2 at baseline.
- Answers: do the wheels reach their targets in arcs? How is the load shared across the
  six wheels (statically indeterminate with rigid coplanar contacts)? Is lateral friction
  at μN (sliding) or below it (stuck)?

### C2. Minimal reproduction
- **New** `docs/param_validation/arc_minimal_repro.py`: a primitive skid-steer built in
  code with the rover's track, wheelbase, wheel radius and masses, 4-wheel and 6-wheel
  variants, the same velocity drives. Measure arc and spin yaw efficiency.
- Sweep settings the 2026-10-14 probes did **not** cover:
  - TGS vs PGS solver
  - position iterations 4 → 32 (only velocity iterations were tried)
  - physics rate 240 → 480 / 960 Hz (it already runs at 240 Hz: `run_baked_rover.PHYSICS_DT`)
  - CPU vs GPU dynamics
  - articulation vs plain rigid bodies with revolute joints
  - convex-hull vs custom cylinder wheel geometry
  - the asset's own suggestion: 4 wheels with spring-damper suspension so loads become
    determinate
- Run the real rover asset under the same switches.

### C3. Branch on the C2 result
- **The primitive box fails too** → it's a PhysX rigid-contact skid-steer limitation.
  Document it as a finding (with C1 traces as evidence). Then try physics-only remedies:
  a proper contact-compliance sweep (only one stiffness was tried), the suspension
  variant, and, larger, PhysX vehicle "tank" mode with a tyre model.
- **The primitive box arcs** → asset defect. Bisect by swapping pieces of the asset into
  the repro (joint frames/axes, centre of mass, inertias, articulation root, collider
  hulls) until it breaks.

### C4. Make the loss consistent while arcs are broken
- `loop/loop_config.yaml` scoring: T4 is display-only, but the arc steps' `w_k*` in
  R3/R4/R5 are still scored. So an error no parameter can remove sits in the loss and
  pulls spin parameters around.
- Add a reported-but-unscored "known defect" group (arc-step `w_k`, by step type, not by
  test) in `build_targets`/`score`. Report the arc gap separately in every report.

### C5. Bring arcs back into the calibration (after C3 fixes them)
- Score T4 `arc_radius` and the arc-regime ICR parameters (B2), and fit `wheel_distance`
  jointly on spins + arcs so one value can't trade arcs away for spins.
- R3 already sweeps radii 1.0 / 0.4 / 0.24 m left and right, so the curvature sweep data
  exists.

### C6. Spin bistability
- With C1 traces and the A1 mode fractions, check whether the bistable spins share the
  arc root cause (stick-slip at the contacts). If C3 finds a fix, re-measure.

---

## Recommended order

| # | Item | Needs | Unlocks |
|---|---|---|---|
| 1 | A1 sim noise at fixed θ | Isaac | real noise numbers, spin bistability |
| 2 | A2 + A3 repeats + distribution score | Isaac | everything in A |
| 3 | A5 + A6 honest before/after + verify CIs; re-run verifies on recorded data | Isaac | defensible headline numbers |
| 4 | B0 + B1 + B2 + B3 ICR fit + comparison on existing data | recorded data | thesis figure, sensitivity map |
| 5 | C1 + C2 arc instrumentation + minimal repro → C3 | Isaac | arc root cause |
| 6 | C4 consistent loss | config | cleaner fits now |
| 7 | B4 wheel-space ICR | C1 logging | drive vs contact split |
| 8 | B5 + B6 ICR objective + identifiability | B3 | structured optimiser |
| 9 | A4 + B7 repeats in search, noise-aware BO | A2, B5 | better search |
| 10 | C5 arcs back in calibration | C3 fix | arc calibration |
| 11 | A7 fresh-day held-out, n ≥ 5 **[rover]** | A6 | final validation |
