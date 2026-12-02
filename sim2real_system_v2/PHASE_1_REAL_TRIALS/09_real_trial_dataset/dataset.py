#!/usr/bin/env python3
"""The REAL-TRIAL DATASET: one self-contained folder per recording session.

The real rover is recorded once (record_battery.py); everything the offline simulation /
optimiser step needs is stored here, so that step never needs the rover, the camera or
the rig again. Layout of real_runs/<surface>_<YYYYmmdd_HHMMSS>/:

    dataset.json            machine-readable manifest (schema, surface, tests, sets,
                            repeats, per-trial status, rig snapshot used, git revision)
    README.md               human index: per test the cards, videos and feature tables
    features.csv            every extracted feature of every trial (long format)
    session.log             the recorder's log
    session_video.mp4       the live recorder window for the whole session
    final_view.png          the window at the end
    rig/                    snapshot of the setup the trials were recorded with:
        grid_calib.json, homography_used.json (the pixel<->metre mapping actually used,
        incl. a camera-guard correction), sticker_config.json, camera_settings.json,
        loop_config.yaml, stations/ (taught start stations + lidar fingerprints),
        sequences/<test>.yaml (the exact command sequences driven)
    rig_resume_<stamp>/     only if the rig changed when a session was resumed
    <set>/<test>/           set = fit (fit the sim to these) | holdout (check it on these)
        rep<N>.csv              aligned track t,x,y,yaw (t=0 at the sequence start)  <- the data
        rep<N>_raw.csv          un-aligned camera track (t from the rover's sequence start)
        rep<N>_frames.csv       time of every raw video frame (aligned clock)
        rep<N>_wheel_odom.csv   rover wheel odometry during the trial (t,x,y,yaw,vx,wz)
        rep<N>_wheels.csv       left / right wheel odometers (t,left_m,right_m) - per-side
                                wheel speed for the turning-centre model
        rep<N>_imu.csv          raw IMU (t,ax,ay,az,gx,gy,gz) - acceleration, braking, judder
        rep<N>_gyro.csv         bias-corrected yaw rate (t,wz) - lag-free turn rate / alignment
        rep<N>_volt.csv         battery voltage (t,v) ~10 Hz
        rep<N>.json             trial record: start station gate, alignment offset,
                                battery (resting / min / mean / end), session order and
                                timing, rover-side step times, camera samples, rig snapshot
        rep<N>.mp4              raw overhead video (kept so tracking can be redone)
        rep<N>_features.json    features extracted from rep<N>.csv
        rep<N>_annotated.mp4    the rover moving with its path being drawn + live plots
        rep<N>_card.png         one-image summary: camera + path, top-down, features
        features.json           all repeats of this test: per-rep values, mean, sigma, n
        paths.png               every repeat of this test, on the camera view + top-down

<set>/<test>/rep<N>.csv uses the exact format of the v1 loop's iter_NN/real/, so the
existing offline tools read a set folder directly, e.g.

    bash loop/staged_physics.sh real_runs/<session>/fit <surface>
    python3 loop/verify_params.py --surface <surface> --calibrated surfaces/<surface>_physics.yaml \\
        --real-from real_runs/<session>/holdout --tests ...

Command line (no hardware):
    python3 real_trials/dataset.py list                     # every dataset, newest first
    python3 real_trials/dataset.py show <session>           # trials per set/test + status
    python3 real_trials/dataset.py rebuild <session>        # recompute features + README
    python3 real_trials/dataset.py import-v1 loop/runs/<v1 session>   # convert a v1 recording
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/real_trials/dataset.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import csv
import datetime
import fnmatch
import glob
import hashlib
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

SC = Path(__file__).resolve().parents[1]
REPO = SC.parent
for sub in ("optimize", "loop", "viz", "calib", "capture"):
    if str(SC / sub) not in sys.path:
        sys.path.insert(0, str(SC / sub))

import features as F                                   # noqa: E402

RUNS = SC / "real_runs"
SEQ_DIR = SC / "parallel" / "sequences"
STATIONS_DIR = SC / "loop" / "stations"
SCHEMA = "sim2real-real-dataset/1"
SETS = ("fit", "holdout")
BATTERY = {
    # the kinematic battery (parallel/kinematic_battery.py): the full sweep of the rover's
    # movements - translation, rotation, arcs over curvature x speed, direct transitions,
    # ramps, short pulses and the low-command deadband
    "full": ["K01_translation_sweep", "K02_rotation_sweep", "K03_arc_sweep_slow", "K04_arc_sweep_mid",
             "K05_arc_sweep_fast", "K06_direction_transitions", "K07_acceleration_ramps",
             "K08_short_pulses", "K09_low_speed_deadband"],
    # translation, rotation and mid-speed arcs: the quickest set that still covers the
    # speed gain, the yaw gain and the turning centre
    "quick": ["K01_translation_sweep", "K02_rotation_sweep", "K04_arc_sweep_mid"],
    # the battery used before 2026-12-01 (T*/R* tests)
    "legacy": ["T1_straight", "T2_spin", "T3_speed_sweep", "T3b_top_speed", "T4_arc", "T5_stop",
               "T6_spin_sweep", "R1_straight_fb", "R2_spin_rates", "R3_arcs_slow", "R4_arcs_fast",
               "R5_nav_pattern"],
}
# The active rig files copied into every dataset (name in rig/ -> live location).
RIG_FILES = {
    "grid_calib.json": SC / "calib" / "grid_calib.json",
    "sticker_config.json": SC / "calib" / "sticker_config.json",
    "camera_settings.json": SC / "calib" / "camera_settings.json",
}
# Features shown first in tables (the rest follow in natural order).
HEADLINE = ["v_ss", "dist", "tau_v", "t_lat", "coast_time", "coast_dist", "v_ss_max",
            "omega_mean", "omega_ss", "dyaw", "tau_omega", "turn_walk", "omega_max",
            "spin_coast_time", "spin_coast_angle", "arc_radius"]


# ───────────────────────────── tests + sequences ─────────────────────────────
# Test spec -> {test stem: sequence yaml path}. spec = 'full' | 'quick' | a comma list of
# stems or prefixes ('T1,T2_spin,R5').
def resolve_tests(spec):
    names = BATTERY.get(spec) or [name.strip() for name in spec.split(",") if name.strip()]
    resolved = {}
    for name in names:
        exact_path = SEQ_DIR / f"{name}.yaml"
        if exact_path.exists():
            resolved[name] = exact_path
            continue
        prefix_matches = sorted(glob.glob(str(SEQ_DIR / f"{name}_*.yaml")))
        if not prefix_matches:
            raise SystemExit(f"no command sequence for test '{name}' in {SEQ_DIR}")
        resolved[Path(prefix_matches[0]).stem] = Path(prefix_matches[0])
    return resolved


# A sequence yaml -> list of {linear, angular, duration} steps.
def load_steps(path):
    return F.load_sequence(str(path))


# ───────────────────────────── file layout ─────────────────────────────
# A path as shown in commands and READMEs: relative to sim2real_calib/ when inside it.
def display_path(path):
    path = Path(path).resolve()
    try:
        return path.relative_to(SC)
    except ValueError:
        return path


# A dataset folder from a command-line argument: as given, relative to sim2real_calib/,
# or just its name inside real_runs/.
def find_session(argument):
    for candidate in (Path(argument), SC / argument, RUNS / Path(argument).name):
        if (candidate / "dataset.json").exists():
            return candidate.resolve()
    raise SystemExit(f"no dataset '{argument}' (looked as given, under {SC} and in {RUNS})")


# A new, empty dataset folder: real_runs/<prefix><surface>_<stamp>.
def new_session_dir(surface, prefix=""):
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = RUNS / f"{prefix}{surface}_{stamp}"
    session_dir.mkdir(parents=True, exist_ok=False)
    return session_dir


# Every file of one trial (set, test, repeat number) in a session.
def trial_files(session_dir, set_name, test, rep):
    test_dir = Path(session_dir) / set_name / test
    stem = f"rep{rep}"
    return {"dir": test_dir, "csv": test_dir / f"{stem}.csv", "raw": test_dir / f"{stem}_raw.csv",
            "frames": test_dir / f"{stem}_frames.csv", "odom": test_dir / f"{stem}_wheel_odom.csv",
            "wheels": test_dir / f"{stem}_wheels.csv", "imu": test_dir / f"{stem}_imu.csv",
            "gyro": test_dir / f"{stem}_gyro.csv", "volt": test_dir / f"{stem}_volt.csv",
            "meta": test_dir / f"{stem}.json", "video": test_dir / f"{stem}.mp4",
            "features": test_dir / f"{stem}_features.json",
            "annotated": test_dir / f"{stem}_annotated.mp4", "card": test_dir / f"{stem}_card.png"}


# Has this trial been recorded completely (aligned track + trial record)?
def trial_done(session_dir, set_name, test, rep):
    files = trial_files(session_dir, set_name, test, rep)
    return files["csv"].exists() and files["meta"].exists()


# Repeat numbers recorded for one test of one set, ascending.
def recorded_reps(session_dir, set_name, test):
    test_dir = Path(session_dir) / set_name / test
    rep_numbers = []
    for meta_path in test_dir.glob("rep*.json"):
        match = re.fullmatch(r"rep(\d+)\.json", meta_path.name)
        if match and (test_dir / f"rep{match.group(1)}.csv").exists():
            rep_numbers.append(int(match.group(1)))
    return sorted(rep_numbers)


# Write rows to a CSV (default columns t, x, y, yaw) with 5 decimals.
def write_csv(path, rows, header=("t", "x", "y", "yaw")):
    with open(path, "w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(header)
        for row in rows:
            writer.writerow([f"{value:.5f}" for value in row])


# Track CSV -> N x 4 array (t, x, y, yaw); empty (0, 4) array when missing.
def load_track(path):
    if not Path(path).exists():
        return np.zeros((0, 4))
    t, x, y, yaw = F.load_csv(str(path))
    return np.column_stack([t, x, y, yaw]) if len(t) else np.zeros((0, 4))


# One-column CSV of times -> numpy array.
def load_times(path):
    if not Path(path).exists():
        return np.zeros(0)
    with open(path) as csv_file:
        return np.array([float(row["t"]) for row in csv.DictReader(csv_file)])


# ───────────────────────────── rig snapshot ─────────────────────────────
# Short content hash of a list of files (to see whether the rig changed on resume).
def files_digest(paths):
    digest = hashlib.sha1()
    for path in sorted(str(p) for p in paths):
        digest.update(Path(path).name.encode())
        digest.update(Path(path).read_bytes())
    return digest.hexdigest()[:12]


# Plain files of the taught-stations folder (stations, lidar fingerprints, camera-guard
# reference); archive_* / reports sub-folders are left out.
def station_files(stations_dir=STATIONS_DIR):
    stations_dir = Path(stations_dir)
    return sorted(path for path in stations_dir.iterdir() if path.is_file()) if stations_dir.exists() else []


# Copy the rig setup used for the recording into the dataset (see module docstring).
# The first snapshot is rig/; a resumed session whose rig changed gets rig_resume_<stamp>/.
# Returns the snapshot folder name, which every trial record stores.
def snapshot_rig(session_dir, config_path, H_m2img_used, tests, stations_dir=STATIONS_DIR,
                 synthetic_camera=False, log=print):
    source_files = [path for path in RIG_FILES.values() if path.exists()]
    source_files += [Path(config_path)] + station_files(stations_dir)
    source_files += [Path(sequence_path) for sequence_path in tests.values()]
    homography_text = json.dumps({"H_m2img": np.asarray(H_m2img_used, float).tolist(),
                                  "synthetic_camera": bool(synthetic_camera)}, indent=2)
    digest = files_digest(source_files) + hashlib.sha1(homography_text.encode()).hexdigest()[:6]
    session_dir = Path(session_dir)
    existing_snapshots = sorted(session_dir.glob("rig*/snapshot.json"))
    for snapshot_meta in existing_snapshots:
        if json.loads(snapshot_meta.read_text()).get("digest") == digest:
            return snapshot_meta.parent.name                 # same rig as before: reuse
    snapshot_name = "rig" if not existing_snapshots else \
        f"rig_resume_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}"
    if existing_snapshots:
        log(f"[dataset] the rig changed since this session started -> new snapshot {snapshot_name}/ "
            f"(trials recorded from now on point to it)")
    snapshot_dir = session_dir / snapshot_name
    (snapshot_dir / "stations").mkdir(parents=True, exist_ok=True)
    (snapshot_dir / "sequences").mkdir(exist_ok=True)
    for name, live_path in RIG_FILES.items():
        if live_path.exists():
            shutil.copy2(live_path, snapshot_dir / name)
    shutil.copy2(config_path, snapshot_dir / "loop_config.yaml")
    for station_path in station_files(stations_dir):
        shutil.copy2(station_path, snapshot_dir / "stations" / station_path.name)
    for test, sequence_path in tests.items():
        shutil.copy2(sequence_path, snapshot_dir / "sequences" / f"{test}.yaml")
    (snapshot_dir / "homography_used.json").write_text(homography_text)
    active_profile_file = SC / "rig_profiles" / "ACTIVE"
    (snapshot_dir / "snapshot.json").write_text(json.dumps({
        "digest": digest, "taken": datetime.datetime.now().isoformat(timespec="seconds"),
        "rig_profile": active_profile_file.read_text().strip() if active_profile_file.exists() else None,
        "stations_source": str(stations_dir), "synthetic_camera": bool(synthetic_camera)}, indent=2))
    return snapshot_name


# The metres->pixels homography a trial was recorded with (from its rig snapshot).
def recorded_homography(session_dir, snapshot_name="rig"):
    homography_path = Path(session_dir) / snapshot_name / "homography_used.json"
    if not homography_path.exists():
        return None, False
    data = json.loads(homography_path.read_text())
    return np.asarray(data["H_m2img"], float), bool(data.get("synthetic_camera"))


# Grid size (w, h) in metres from a rig snapshot's grid calibration (default 1 x 1).
def recorded_grid_dims(session_dir, snapshot_name="rig"):
    grid_path = Path(session_dir) / snapshot_name / "grid_calib.json"
    if not grid_path.exists():
        return (1.0, 1.0)
    from metric_overlay import grid_dims
    return tuple(grid_dims(json.loads(grid_path.read_text())))


# ───────────────────────────── features ─────────────────────────────
# Unit of a feature name (see optimize/features.py).
def feature_unit(name):
    if name.startswith(("v_ss", "v_k")):
        return "m/s"
    if name.startswith(("omega", "w_k")):
        return "rad/s"
    if name in ("dist", "coast_dist", "turn_walk", "arc_radius"):
        return "m"
    if name in ("dyaw", "spin_coast_angle"):
        return "rad"
    if name in ("t_lat", "tau_v", "tau_omega", "coast_time", "spin_coast_time"):
        return "s"
    return ""


# Sort key: headline features first, then natural order (v_k2 before v_k10).
# Display order: turning-centre fit, then the kinematic descriptors (grouped by quantity),
# then the headline features, then the rest (per-step v_k / w_k last).
KINEMATIC_ORDER = ["k_icr_chi", "k_icr_off", "k_icr_xv", "k_icr_yl", "k_icr_yr", "k_icr_res",
                   "k_vgain", "k_wgain", "k_vasym", "k_wasym", "k_veer", "k_walk", "k_slip",
                   "k_delay", "k_rise", "k_stop", "k_stopd", "k_lag", "k_ramplag", "k_pulse"]


def feature_sort_key(name):
    natural = [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", name)]
    quantity = name.split("@", 1)[0]
    if quantity in KINEMATIC_ORDER:
        return (0, KINEMATIC_ORDER.index(quantity), natural)
    if name in HEADLINE:
        return (1, HEADLINE.index(name), [])
    is_per_step = re.match(r"[vw]_k\d+$", name) is not None
    return (3 if is_per_step else 2, 0, natural)


# Does a feature match one of loop_config's scoring patterns for its test?
def is_scored(name, patterns):
    return any(fnmatch.fnmatch(name, pattern) for pattern in patterns or [])


# Features of one aligned track (t=0 at the sequence start).
def extract_features(track_csv, steps):
    track = load_track(track_csv)
    if len(track) < 4:
        return {}
    return {name: float(value) for name, value in
            F.extract(track[:, 0], track[:, 1], track[:, 2], track[:, 3], steps).items()
            if value is not None and np.isfinite(value)}


# Extract and store rep<N>_features.json for one trial; returns the feature dict.
def write_trial_features(session_dir, set_name, test, rep, steps):
    files = trial_files(session_dir, set_name, test, rep)
    trial_features = extract_features(files["csv"], steps)
    files["features"].write_text(json.dumps(
        {"test": test, "set": set_name, "rep": rep, "features": trial_features,
         "units": {name: feature_unit(name) for name in trial_features}}, indent=2))
    return trial_features


# Per-repeat features of one test (reading rep<N>_features.json, extracting if missing).
def test_features(session_dir, set_name, test, steps):
    per_rep = {}
    for rep in recorded_reps(session_dir, set_name, test):
        features_path = trial_files(session_dir, set_name, test, rep)["features"]
        if features_path.exists():
            per_rep[rep] = json.loads(features_path.read_text())["features"]
        else:
            per_rep[rep] = write_trial_features(session_dir, set_name, test, rep, steps)
    return per_rep


# Aggregate a test's repeats (mean, sigma, n via features.aggregate) and write
# <set>/<test>/features.json. Returns {feature: {mean, sigma, n, unit, scored, reps}}.
def summarize_test(session_dir, set_name, test, steps, scoring_patterns):
    per_rep = test_features(session_dir, set_name, test, steps)
    if not per_rep:
        return {}
    aggregated = F.aggregate(list(per_rep.values())) if len(per_rep) else {}
    summary = {}
    for name in sorted(aggregated, key=feature_sort_key):
        summary[name] = {**aggregated[name], "unit": feature_unit(name),
                         "scored": is_scored(name, scoring_patterns),
                         "reps": {str(rep): values.get(name) for rep, values in per_rep.items()}}
    test_dir = Path(session_dir) / set_name / test
    (test_dir / "features.json").write_text(json.dumps(
        {"test": test, "set": set_name, "n_reps": len(per_rep), "scoring": scoring_patterns,
         "features": summary}, indent=2))
    return summary


# features.csv: one row per (set, test, rep, feature) over the whole session.
def write_features_csv(session_dir, plan, sets):
    rows = []
    for set_name in sets:
        for test, steps in plan.items():
            for rep, values in test_features(session_dir, set_name, test, steps).items():
                for name in sorted(values, key=feature_sort_key):
                    rows.append((set_name, test, rep, name, values[name], feature_unit(name)))
    with open(Path(session_dir) / "features.csv", "w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(("set", "test", "rep", "feature", "value", "unit"))
        for set_name, test, rep, name, value, unit in rows:
            writer.writerow((set_name, test, rep, name, f"{value:.6g}", unit))
    return len(rows)


# ───────────────────────────── manifest + README ─────────────────────────────
# Short git commit of the code (+ a note when there are uncommitted changes).
def git_revision():
    try:
        commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=SC, text=True,
                                capture_output=True, timeout=5).stdout.strip()
        uncommitted = subprocess.run(["git", "status", "--porcelain", "--", "."], cwd=SC, text=True,
                                     capture_output=True, timeout=10).stdout.strip()
        return commit + (" (+uncommitted changes)" if uncommitted else "") if commit else "unknown"
    except Exception:
        return "unknown"


# dataset.json of a session ({} if none yet).
def load_manifest(session_dir):
    manifest_path = Path(session_dir) / "dataset.json"
    return json.loads(manifest_path.read_text()) if manifest_path.exists() else {}


# Write dataset.json, recomputing the per-set/test trial counts and the status
# (recording | partial | complete) from what is on disk.
def write_manifest(session_dir, manifest):
    session_dir = Path(session_dir)
    counts, missing = {}, 0
    for set_name in manifest["sets"]:
        counts[set_name] = {}
        for test in manifest["tests"]:
            recorded = recorded_reps(session_dir, set_name, test)
            counts[set_name][test] = len(recorded)
            missing += max(0, manifest["repeats"] - len(recorded))
    manifest["trials"] = counts
    manifest["trials_recorded"] = sum(sum(per_test.values()) for per_test in counts.values())
    manifest["trials_planned"] = len(manifest["sets"]) * len(manifest["tests"]) * manifest["repeats"]
    if manifest.get("status") != "recording":
        manifest["status"] = "complete" if missing == 0 else "partial"
    manifest["updated"] = datetime.datetime.now().isoformat(timespec="seconds")
    (session_dir / "dataset.json").write_text(json.dumps(manifest, indent=2, default=str))
    return manifest


# Markdown link relative to the session folder (or a dash when the file is missing).
def _link(session_dir, path, label):
    path = Path(path)
    return f"[{label}]({path.relative_to(session_dir)})" if path.exists() else "-"


# Short number format for tables.
def _num(value):
    if value is None or (isinstance(value, float) and not np.isfinite(value)):
        return "-"
    return f"{value:.4g}"


# README.md: what the dataset is, how to use it offline, and per set/test the trial
# videos, cards, path images and the feature table (mean +/- sigma, * = scored).
def write_readme(session_dir, manifest, plan, scoring):
    session_dir = Path(session_dir)
    lines = [f"# Real-trial dataset: {manifest['surface']} ({session_dir.name})", "",
             f"Status **{manifest.get('status')}**: {manifest.get('trials_recorded', 0)}/"
             f"{manifest.get('trials_planned', 0)} trials recorded. Started {manifest.get('started')}, "
             f"updated {manifest.get('updated')}. Code {manifest.get('git')}.", "",
             f"Tests: {', '.join(manifest['tests'])}. Sets: {', '.join(manifest['sets'])} "
             f"({manifest['repeats']} repeats each, order {manifest.get('order')}).", "",
             "## Use it offline (no rover needed)", "", "```",
             "cd ~/projects/isaac-assets/sim2real_calib && source ../ros2env.sh",
             f"bash loop/staged_physics.sh {display_path(session_dir)}/fit {manifest['surface']}",
             f"python3 loop/verify_params.py --surface {manifest['surface']} --calibrated "
             f"surfaces/{manifest['surface']}_physics.yaml --combine-mode average \\",
             f"    --real-from {display_path(session_dir)}/holdout --tests {','.join(manifest['tests'])}",
             "```", "",
             "The rig the trials were recorded with is in `rig/` (grid + sticker calibration, the "
             "homography actually used, taught stations, loop config, command sequences).", "",
             "## Session", "",
             f"* {_link(session_dir, session_dir / 'session_video.mp4', 'session video (live window)')}",
             f"* {_link(session_dir, session_dir / 'final_view.png', 'final window')}",
             f"* {_link(session_dir, session_dir / 'features.csv', 'features.csv (every trial)')}",
             f"* {_link(session_dir, session_dir / 'session.log', 'session log')}", ""]
    for set_name in manifest["sets"]:
        lines += [f"## Set: {set_name}", ""]
        for test, steps in plan.items():
            reps = recorded_reps(session_dir, set_name, test)
            test_dir = session_dir / set_name / test
            lines += [f"### {test}  ({len(reps)}/{manifest['repeats']} repeats)", ""]
            if not reps:
                lines += ["_no trials recorded_", ""]
                continue
            if (test_dir / "paths.png").exists():
                lines += [f"![{test} paths]({(test_dir / 'paths.png').relative_to(session_dir)})", ""]
            lines += ["| rep | annotated video | raw video | card | track | battery V | start gate |",
                      "|---|---|---|---|---|---|---|"]
            for rep in reps:
                files = trial_files(session_dir, set_name, test, rep)
                record = json.loads(files["meta"].read_text())
                gate = record.get("start") or {}
                gate_text = (f"{gate.get('method', '?')} {100 * gate['camera_err_m']:.1f} cm"
                             if gate.get("camera_err_m") is not None else gate.get("method", "-"))
                lines.append(f"| {rep} | {_link(session_dir, files['annotated'], 'mp4')} | "
                             f"{_link(session_dir, files['video'], 'mp4')} | "
                             f"{_link(session_dir, files['card'], 'png')} | "
                             f"{_link(session_dir, files['csv'], 'csv')} | "
                             f"{_num(record.get('battery_v'))} | {gate_text} |")
            summary_path = test_dir / "features.json"
            if summary_path.exists():
                summary = json.loads(summary_path.read_text())["features"]
                lines += ["", "| feature | unit | mean | sigma | n | " +
                          " | ".join(f"rep {rep}" for rep in reps) + " |",
                          "|---|---|---|---|---|" + "---|" * len(reps)]
                for name, stats in summary.items():
                    marker = " *" if stats.get("scored") else ""
                    lines.append(f"| {name}{marker} | {stats['unit']} | {_num(stats['mean'])} | "
                                 f"{_num(stats['sigma'])} | {stats['n']} | " +
                                 " | ".join(_num(stats["reps"].get(str(rep))) for rep in reps) + " |")
                lines += ["", "\\* = scored by the offline fit (loop_config.yaml `scoring`)."]
            lines.append("")
    (session_dir / "README.md").write_text("\n".join(lines) + "\n")


# Everything derived from the recorded tracks, rebuilt from disk: per-trial and per-test
# features, features.csv, dataset.json counts and README.md.
def rebuild(session_dir, log=print):
    session_dir = Path(session_dir)
    manifest = load_manifest(session_dir)
    if not manifest:
        raise SystemExit(f"{session_dir} has no dataset.json")
    plan = {test: load_steps(session_dir / "rig" / "sequences" / f"{test}.yaml")
            for test in manifest["tests"]}
    scoring = manifest.get("scoring", {})
    for set_name in manifest["sets"]:
        for test, steps in plan.items():
            for rep in recorded_reps(session_dir, set_name, test):
                write_trial_features(session_dir, set_name, test, rep, steps)
            summarize_test(session_dir, set_name, test, steps, scoring.get(test, []))
    row_count = write_features_csv(session_dir, plan, manifest["sets"])
    manifest = write_manifest(session_dir, manifest)
    write_readme(session_dir, manifest, plan, scoring)
    log(f"[dataset] rebuilt {session_dir.name}: {manifest['trials_recorded']} trials, "
        f"{row_count} feature values, status {manifest['status']}")
    return manifest


# Hard-link a file into the dataset (same disk, no extra space), copying if that fails.
def _link_or_copy(source, destination):
    import os
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        destination.unlink()
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


# Convert a v1 closed-loop / --real-only session (loop/runs/<session>/iter_NN/real/) into
# a dataset: iter_01 -> fit, iter_02 -> holdout (later iterations -> holdout_2, ...).
# Files are hard-linked; the v1 session is not modified. The v1 session saved its grid
# calibration, sticker config, loop config and sequences but not the taught stations or
# a camera-guard correction, so rig/ holds what it saved (noted in snapshot.json).
def import_v1_session(v1_dir, surface=None, log=print):
    v1_dir = Path(v1_dir)
    real_dirs = sorted(path for path in v1_dir.glob("iter_*/real") if path.is_dir())
    if not real_dirs:
        raise SystemExit(f"{v1_dir} has no iter_NN/real/ folders")
    v1_args = json.loads((v1_dir / "args.json").read_text()) if (v1_dir / "args.json").exists() else {}
    surface = surface or v1_args.get("surface") or v1_dir.name.rsplit("_", 2)[0]
    set_names = [SETS[index] if index < len(SETS) else f"holdout_{index}" for index in range(len(real_dirs))]
    session_dir = RUNS / f"{v1_dir.name}_from_v1"
    if session_dir.exists():
        raise SystemExit(f"{session_dir} already exists")
    tests = sorted({test_dir.name for real_dir in real_dirs for test_dir in real_dir.iterdir() if test_dir.is_dir()},
                   key=lambda name: BATTERY["full"].index(name) if name in BATTERY["full"] else 99)
    config_dir = v1_dir / "config"
    snapshot_dir = session_dir / "rig"
    (snapshot_dir / "sequences").mkdir(parents=True)
    for name in ("grid_calib.json", "sticker_config.json"):
        if (config_dir / name).exists():
            shutil.copy2(config_dir / name, snapshot_dir / name)
    loop_config_path = v1_dir / "loop_config.yaml"
    if loop_config_path.exists():
        shutil.copy2(loop_config_path, snapshot_dir / "loop_config.yaml")
    for test in tests:
        sequence_path = config_dir / f"{test}.yaml"
        shutil.copy2(sequence_path if sequence_path.exists() else SEQ_DIR / f"{test}.yaml",
                     snapshot_dir / "sequences" / f"{test}.yaml")
    grid_calib = json.loads((snapshot_dir / "grid_calib.json").read_text())
    (snapshot_dir / "homography_used.json").write_text(json.dumps(
        {"H_m2img": grid_calib["H_m2img"], "synthetic_camera": False}, indent=2))
    (snapshot_dir / "snapshot.json").write_text(json.dumps({
        "digest": "v1-import", "taken": datetime.datetime.now().isoformat(timespec="seconds"),
        "imported_from": str(v1_dir),
        "note": "v1 sessions did not save the taught stations or a camera-guard homography "
                "correction; homography_used.json is the saved grid calibration"}, indent=2))
    repeats = 0
    for real_dir, set_name in zip(real_dirs, set_names):
        for test in tests:
            for meta_path in sorted((real_dir / test).glob("rep*.json")):
                match = re.fullmatch(r"rep(\d+)\.json", meta_path.name)
                if not match or not (real_dir / test / f"rep{match.group(1)}.csv").exists():
                    continue
                rep = int(match.group(1))
                files = trial_files(session_dir, set_name, test, rep)
                for key in ("csv", "raw", "frames", "odom", "video"):
                    source = real_dir / test / files[key].name
                    if source.exists():
                        _link_or_copy(source, files[key])
                record = json.loads(meta_path.read_text())
                record.update(set=set_name, rig="rig", imported_from=str(meta_path))
                files["meta"].write_text(json.dumps(record, indent=2))
            repeats = max(repeats, len(recorded_reps(session_dir, set_name, test)))
    for name in ("session.log", "session_video.mp4"):
        if (v1_dir / name).exists():
            _link_or_copy(v1_dir / name, session_dir / f"v1_{name}")
    loop_config = {}
    if loop_config_path.exists():
        import yaml
        loop_config = yaml.safe_load(loop_config_path.read_text()) or {}
    manifest = {"schema": SCHEMA, "surface": surface, "tests": tests, "sets": set_names,
                "repeats": repeats, "order": v1_args.get("trial_order", "round-robin"),
                "started": json.loads((v1_dir / "manifest.json").read_text()).get("started")
                if (v1_dir / "manifest.json").exists() else None,
                "git": git_revision(), "source": f"imported from v1 session {v1_dir}",
                "scoring": {test: (loop_config.get("scoring") or {}).get(test, []) for test in tests}}
    write_manifest(session_dir, manifest)
    log(f"[dataset] imported {v1_dir.name} -> {display_path(session_dir)} "
        f"(sets {', '.join(set_names)}, {len(tests)} tests)")
    return rebuild(session_dir, log)


# Every dataset folder in real_runs/, newest first.
def list_sessions(surface=None, include_tests=False):
    found = []
    for manifest_path in sorted(RUNS.glob("*/dataset.json"), reverse=True):
        session_dir = manifest_path.parent
        if session_dir.name.startswith("TESTFAKE_") and not include_tests:
            continue
        manifest = json.loads(manifest_path.read_text())
        if surface and manifest.get("surface") != surface:
            continue
        found.append((session_dir, manifest))
    return found


# Command line: list | show <session> | rebuild <session>.
def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["list", "show", "rebuild", "import-v1"])
    parser.add_argument("session", nargs="?", help="dataset folder (show / rebuild) or v1 session (import-v1)")
    parser.add_argument("--surface", help="list: only this surface; import-v1: override the surface name")
    parser.add_argument("--include-tests", action="store_true", help="list: show TESTFAKE_ runs too")
    args = parser.parse_args()
    if args.command == "list":
        for session_dir, manifest in list_sessions(args.surface, args.include_tests):
            print(f"{session_dir.name:40s} {manifest.get('status', '?'):9s} "
                  f"{manifest.get('trials_recorded', 0):3d}/{manifest.get('trials_planned', 0):<3d} trials  "
                  f"{len(manifest.get('tests', []))} tests  sets {','.join(manifest.get('sets', []))}")
        return 0
    if not args.session:
        parser.error(f"{args.command} needs a session folder")
    if args.command == "import-v1":
        import_v1_session(args.session, args.surface)
        return 0
    session_dir = find_session(args.session)
    if args.command == "rebuild":
        rebuild(session_dir)
        return 0
    manifest = load_manifest(session_dir)
    print(f"{session_dir.name}: {manifest.get('status')}  {manifest.get('trials_recorded')}/"
          f"{manifest.get('trials_planned')} trials")
    for set_name, per_test in manifest.get("trials", {}).items():
        print(f"  {set_name}: " + "  ".join(f"{test}={count}" for test, count in per_test.items()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
