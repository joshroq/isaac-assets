# sim2real_system_v2: the decoupled sim2real system

v1 (`../sim2real_system/`) ran the real rover and the Isaac simulator in one session, in
tandem. v2 splits them into two phases joined by a stored dataset:

```
 PHASE 1  REAL TRIALS  (rover + overhead camera + taped grid; no simulator)
 ───────────────────────────────────────────────────────────────────────────────
 00 environment ─ 01 overhead camera ─ 02 grid calibration ─ 03 sticker calibration
      ─ 04 rover link + rig checks ─ 05 pose tracking, homing, workspace
      ─ 06 start stations (taught) ─ 07 test battery (12 command sequences)
      ─ 08 trial recorder (live OpenCV view, annotated trial videos)
      ─ 09 real-trial dataset  ──►  real_runs/<surface>_<stamp>/
                                          │   tracks, raw + annotated videos, path images,
                                          │   features, trial records, rig snapshot
 PHASE 2  OFFLINE SIMULATION  (no rover)  ▼
 ───────────────────────────────────────────────────────────────────────────────
 10 features + error ─ 11 physics model + optimiser ─ 12 Isaac simulation
      ─ 13 offline fit (dataset 'fit' set) + verification (dataset 'holdout' set)
      ─ 14 nav comparison
```

The real trials never depended on the simulator. Each one is a fixed open-loop `cmd_vel`
sequence, and the measured features come out the same whatever the sim parameters are.
v1 interleaved the two phases only to get fresh held-out repeats. The costs:

* the rover sat idle on its failing battery for hours while Isaac ran;
* a crash on either side could take down the session.

In v2:

* the holdout set is recorded straight after the fit set;
* the rover is done ("REAL ROVER DONE") before any simulation starts;
* phase 2 can be re-run any number of times on the same dataset.

**Scope of this version.** Phase 1 is new. Phase 2 is copied unchanged from v1 and reads a
dataset's `fit/` and `holdout/` folders directly, because they have the format of v1's
`iter_NN/real/`. Phase 2 is the next part to rework.

All files are independent copies (no symlinks), so the folder can be uploaded through a
browser. The source of truth is the original repository: `sim2real_calib/real_trials/`
for the new code. Refresh this snapshot from there with
`python3 sim2real_system_v2/make_snapshot.py`.

**Running from this folder works.** Every runnable copy has a short marked header (added
by `make_snapshot.py`) that runs the original file in the repository with the same
arguments. This covers each Python script with a main block, and `staged_physics.sh`.
So `python3 PHASE_1_REAL_TRIALS/run_real.py --surface concrete` does exactly what
`python3 sim2real_calib/real_trials/run_real.py --surface concrete` does. A copy can't run
on its own: its sibling modules live in other folders, and the rig config and data stay
in the repository. Outside the repository, a copy says so and exits. Commands below are
written from `~/projects/isaac-assets/sim2real_calib`.

**Calibration frames are clean stills.** Each is the median of ~0.5 s of the stream, so
H.264 artifacts don't end up in a calibration. Press **R** in any grid or sticker click
window to retake the frame; your clicks are kept. `capture/grab_frame.py` saves a
reviewed still for `--image`. Details are in `PHASE_1_REAL_TRIALS/README.md`.

---

## Phase 1: run it

```bash
python3 real_trials/run_real.py --surface concrete            # every step, in order
python3 real_trials/run_real.py --surface concrete --list     # what's done + datasets
```

Each step runs as its own process, and you can run any of them on their own:

```bash
python3 real_trials/run_real.py --surface concrete grid               # grid calibration (click 4 corners)
python3 real_trials/run_real.py --surface concrete stickers           # sticker calibration + check
python3 real_trials/run_real.py --surface concrete stations           # teach start stations
python3 real_trials/run_real.py --surface concrete record             # the full test battery
python3 real_trials/run_real.py --surface concrete --from stations    # continue the full run
```

| # | step | rover moves | folder | tool(s) |
|---|---|---|---|---|
| 1 | `profile` | | 00 | `rig_profile.py` |
| 2 | `preflight` | | 01, 04 | Pi camera service, UDP 5000 frames, `rover_link.py --check` |
| 3 | `grid` | | 02 | `calibrate_grid.py` (click) then `--verify` |
| 4 | `stickers` | | 01, 03 | `camera_exposure.py --tune`, `calibrate_stickers.py`, `camera_guard.py --save-reference`, `verify_stickers.py` |
| 5 | `rig` | yes | 04 | `selfcheck.py --motion`, `measure_odom_scale.py --write` |
| 6 | `workspace` | | 05 | `check_workspace.py` |
| 7 | `stations` | yes | 06 | `stations.py teach / list / verify` |
| 8 | `record` | yes | 07, 08, 09 | `record_battery.py` |
| 9 | `save` | | 00 | `rig_profile.py save` |

The full step reference, the recorder window and the dataset format are in
`PHASE_1_REAL_TRIALS/README.md`.

### What the recorder shows and stores

The live window shows:

* **Live overhead camera.** The rover's path drawn as it drives, plus the start station,
  the commanded (ideal) path and earlier repeats of the test.
* **Top-down view.** The same paths in grid metres.
* **Features panel.** The last trial's features with the test's running mean ± sigma.
* **Command vs measured plot.** Speed and yaw rate over the trial.
* **Progress grid and log.** Set × test × repeat status, with the log ticker below.

It has no simulator, optimiser or parameter panels.

For every trial the dataset stores:

* the aligned and raw tracks, frame times and wheel odometry;
* the trial record;
* the raw overhead video;
* `rep<N>_annotated.mp4`, which shows the rover moving with its path being drawn, beside
  the growing top-down and speed plots, and ends on the features;
* `rep<N>_card.png`, a one-image summary;
* the extracted features.

For every test it adds `features.json` (mean, sigma, n per feature) and `paths.png`
(every repeat). For the session it adds:

* `features.csv`, `README.md` and `dataset.json`;
* the whole-session window video;
* `rig/`, the exact grid/sticker calibration, homography, taught stations, config and
  sequences the trials were recorded with.

See `PHASE_1_REAL_TRIALS/09_real_trial_dataset/example_concrete/` for real output. It is
the 2026-11-11 concrete recording, converted with `dataset.py import-v1`.

## Phase 2: from a dataset (unchanged v1 tools)

```bash
source ../ros2env.sh
bash loop/staged_physics.sh real_runs/<session>/fit concrete                  # 16-key staged fit
python3 loop/verify_params.py --surface concrete --calibrated surfaces/concrete_physics.yaml \
    --combine-mode average --real-from real_runs/<session>/holdout --tests T1,T2,T3,T3b,T4,T5,T6,R1,R2,R3,R4,R5
python3 optimize/path_errors.py real_runs/<session>/holdout/<test> --sim NAME=DIR ...
```

## Folder map

```
PHASE_1_REAL_TRIALS/
  run_real.py, README.md          step runner + the phase-1 reference
  00_environment/                 ros2env.sh, RUNBOOK.md, rig_profile.py (per-surface rig state)
  01_overhead_camera/             Pi streamer (service + install), desktop receiver, exposure tool
  02_grid_calibration/            tape-grid detector + homography fit, metric overlay, saved grid
  03_sticker_calibration/         sticker tracker + colour calibration + checks, camera guard
  04_real_rover_link/             RoverLink (desktop) + rover_agent (Jetson), bringup scripts,
                                  selfcheck (latency / lidar), odometry-scale measurement
  05_pose_tracking_and_homing/    camera pose stream, camera+odometry fusion, homing,
                                  loop_config.yaml (fence, start poses, gains), workspace check
  06_start_stations/              teach-and-repeat stations (camera + lidar ICP), taught data
  07_test_battery/                the 12 command sequences
  08_trial_recorder/              record_battery.py, trial_view.py (window, cards),
                                  trial_video.py (annotated videos), features extraction
  09_real_trial_dataset/          dataset.py (layout, manifest, features, README, import-v1),
                                  example_concrete/ (sample output)
PHASE_2_OFFLINE_SIMULATION/       (v1 copies)
  10_measurement_features_and_error/  11_physics_model_and_optimizer/  12_isaac_simulation/
  13_offline_fit_and_verification/    14_nav_comparison/
TESTS/                            fake rover + offline tests (test_real_trials.py: phase 1)
```

## Testing without hardware

```bash
python3 -m pytest -q real_trials/test_real_trials.py                       # 13 offline tests
source ../ros2env.sh && python3 real_trials/record_battery.py --surface fakefloor --tests quick \
    --repeats 2 --test-fake-rover        # whole recorder vs fake_rover.py + fake camera -> real_runs/TESTFAKE_*
```
