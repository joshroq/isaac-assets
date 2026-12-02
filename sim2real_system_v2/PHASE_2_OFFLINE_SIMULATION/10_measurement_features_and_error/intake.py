#!/usr/bin/env python3
"""Phase 2 intake of a real dataset (PHASE2_PLAN.md P2-0): gyro alignment, telemetry quality
check, and the wheel / IMU descriptors. No rover, no Isaac.

1. GYRO ALIGNMENT. The recorder times a trial by matching the first motion the camera sees
   to the first commanded move (tolerance +-0.35 s, nominal-latency fallback). The rover's
   own gyro is stamped on the rover clock - the same clock as the command sequence - and has
   no camera lag, so cross-correlating the camera's yaw rate with the gyro gives the camera
   lag of each trial to ~10 ms. The aligned track then also keeps the rover's true
   command-to-motion delay (the onset rule removed it), which is what the sim reproduces.
   --realign writes it: rep<N>.csv is replaced (the original kept as rep<N>_onset.csv) and
   rep<N>.json records alignment "gyro", the lag and the correlation. A trial that barely
   turns (crawl, short pulses: no clear gyro match) gets the dataset's median gyro lag
   instead (alignment "gyro-median") - the camera lag is a property of the rig.
2. TELEMETRY QA. Per trial and stream (camera, gyro, IMU, wheels, voltage, wheel odometry):
   samples, rate, largest gap inside the sequence, coverage; resting / minimum voltage;
   flags for missing streams, gaps > 0.5 s, a weak gyro match, a lag far from the onset
   offset.
3. WHEEL / IMU DESCRIPTORS (t_*, real-only diagnostics - the sim does not log wheels or IMU
   yet, PHASE2_PLAN P2-4, so they are never scored):
     t_wtrack@G  measured / commanded wheel speed (both sides): does the drive deliver the
                 commanded wheel speeds? (left/right odometers, 1 cm resolution -> a
                 straight-line fit over each steady window)
     t_slip@G    translation: 1 - body speed / mean wheel speed (longitudinal slip)
     t_weff@G    rotation / arcs: body yaw rate / wheel-differential yaw rate (w_wheels =
                 (V_R - V_L) / B): how much of the wheel speed difference becomes turning
     t_accel@G   peak forward acceleration in the first 0.8 s of a step from rest [m/s^2]
     t_brake@G   peak braking deceleration in the 0.8 s after a step ends [m/s^2]
   IMU forward axis: whichever horizontal accelerometer axis correlates best with the
   camera's forward acceleration (sign included).

    python3 real_trials/intake.py real_runs/<dataset>              # report only
    python3 real_trials/intake.py real_runs/<dataset> --realign    # + apply the gyro alignment

Output: <dataset>/qa/report.md, qa/trials.csv (QA per trial), qa/telemetry_descriptors.csv,
<set>/<test>/rep<N>_telemetry.json.
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/real_trials/intake.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import csv
import datetime
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dataset as D          # noqa: E402  (puts optimize/ on the path)
import kinematics as K       # noqa: E402

LAG_RANGE_S = (0.0, 1.5)     # camera lag searched (measured 0.57-0.75 s)
LAG_STEP_S = 0.01
MIN_CORRELATION = 0.8        # a weaker gyro / camera match is flagged and not applied
MIN_GYRO_SD = 0.05           # rad/s: the trial must turn enough to align on
MAX_GAP_S = 0.5
ONSET_DISAGREEMENT_S = 0.15  # flag when the gyro lag and the onset offset differ more
EXPECTED_STREAMS = {"gyro": 10.0, "imu": 10.0, "wheels": 10.0, "volt": 5.0, "odom": 5.0}   # min Hz
RESPONSE_WINDOW_S = 0.8      # t_accel / t_brake windows


# ───────────────────────────── loading ─────────────────────────────
# A telemetry CSV as a dict of column arrays (None when the file is missing / empty).
def load_columns(path):
    path = Path(path)
    if not path.exists() or path.stat().st_size < 10:
        return None
    table = np.genfromtxt(path, delimiter=",", names=True)
    if table.size < 2:
        return None
    return {name: np.atleast_1d(table[name]).astype(float) for name in table.dtype.names}


# Every recorded trial of a dataset: dicts with set, test, rep, files, record, steps.
def dataset_trials(session_dir):
    manifest = D.load_manifest(session_dir)
    trials = []
    for set_name in manifest["sets"]:
        for test in manifest["tests"]:
            sequence_path = session_dir / "rig" / "sequences" / f"{test}.yaml"
            steps = D.load_steps(sequence_path if sequence_path.exists() else D.SEQ_DIR / f"{test}.yaml")
            for rep in D.recorded_reps(session_dir, set_name, test):
                files = D.trial_files(session_dir, set_name, test, rep)
                trials.append({"set": set_name, "test": test, "rep": rep, "files": files, "steps": steps,
                               "record": json.loads(files["meta"].read_text())})
    return manifest, trials


# ───────────────────────────── 1. gyro alignment ─────────────────────────────
# Camera lag of one trial: the shift L that best matches the camera yaw rate at raw time
# t + L to the gyro yaw rate at t (normalised correlation over the sequence). Returns
# {lag_s, correlation, sign} or None (no gyro / too little turning / no raw track).
def gyro_lag(raw_track, gyro, sequence_s):
    if raw_track is None or gyro is None or len(raw_track["t"]) < 20:
        return None
    camera = K.smoothed_motion(raw_track["t"], raw_track["x"], raw_track["y"], raw_track["yaw"])
    grid_t = np.arange(0.0, sequence_s, 1.0 / K.RESAMPLE_HZ)
    gyro_rate = np.interp(grid_t, gyro["t"], gyro["wz"])
    if np.std(gyro_rate) < MIN_GYRO_SD:
        return None
    best = None
    for lag in np.arange(LAG_RANGE_S[0], LAG_RANGE_S[1] + 1e-9, LAG_STEP_S):
        camera_rate = np.interp(grid_t + lag, camera["t"], camera["w"], left=np.nan, right=np.nan)
        valid = np.isfinite(camera_rate)
        if valid.sum() < 0.7 * len(grid_t):
            continue
        correlation = float(np.corrcoef(camera_rate[valid], gyro_rate[valid])[0, 1])
        if best is None or abs(correlation) > abs(best["correlation"]):
            best = {"lag_s": round(float(lag), 3), "correlation": round(correlation, 3),
                    "sign": 1 if correlation >= 0 else -1}
    return best


# Replace rep<N>.csv by the raw track shifted by the gyro lag (original kept once as
# rep<N>_onset.csv) and record the alignment in rep<N>.json.
def apply_gyro_alignment(trial, lag, method="gyro"):
    files = trial["files"]
    onset_copy = files["csv"].with_name(files["csv"].stem + "_onset.csv")
    if not onset_copy.exists():
        shutil.copy2(files["csv"], onset_copy)
    raw = np.loadtxt(files["raw"], delimiter=",", skiprows=1)
    aligned = raw.copy()
    aligned[:, 0] -= lag["lag_s"]
    D.write_csv(files["csv"], aligned[aligned[:, 0] >= 0.0])
    record = trial["record"]
    record.setdefault("onset_alignment", {"offset_s": record.get("onset_offset_s"),
                                          "method": record.get("alignment")})
    record.update({"alignment": method, "onset_offset_s": lag["lag_s"], "gyro_lag_s": lag["lag_s"],
                   "gyro_correlation": lag.get("correlation"),
                   "realigned_at": datetime.datetime.now().isoformat(timespec="seconds")})
    files["meta"].write_text(json.dumps(record, indent=2, default=float))


# ───────────────────────────── 2. telemetry QA ─────────────────────────────
# Rate, largest gap inside [0, sequence_s] and coverage of one time column.
def stream_stats(times, sequence_s):
    if times is None or len(times) < 2:
        return {"samples": 0, "rate_hz": 0.0, "max_gap_s": None, "coverage": 0.0}
    inside = times[(times >= 0.0) & (times <= sequence_s)]
    edges = np.concatenate([[0.0], inside, [sequence_s]]) if len(inside) else np.array([0.0, sequence_s])
    return {"samples": int(len(times)), "rate_hz": round(float(1.0 / np.median(np.diff(times))), 1),
            "max_gap_s": round(float(np.max(np.diff(edges))), 3),
            "coverage": round(float((min(times[-1], sequence_s) - max(times[0], 0.0)) / sequence_s), 3)}


# QA row of one trial: every stream's stats, battery, alignment comparison, and flags.
def trial_qa(trial, streams, lag):
    record, sequence_s = trial["record"], float(trial["record"].get("sequence_s", 0.0))
    row = {"set": trial["set"], "test": trial["test"], "rep": trial["rep"]}
    flags = []
    for name, times in (("camera", streams["camera"]["t"] if streams["camera"] else None),
                        ("gyro", streams["gyro"]["t"] if streams["gyro"] else None),
                        ("imu", streams["imu"]["t"] if streams["imu"] else None),
                        ("wheels", streams["wheels"]["t"] if streams["wheels"] else None),
                        ("volt", streams["volt"]["t"] if streams["volt"] else None),
                        ("odom", streams["odom"]["t"] if streams["odom"] else None)):
        stats = stream_stats(times, sequence_s)
        row.update({f"{name}_hz": stats["rate_hz"], f"{name}_gap_s": stats["max_gap_s"]})
        if stats["samples"] == 0:
            flags.append(f"no {name}")
        elif name in EXPECTED_STREAMS and stats["rate_hz"] < EXPECTED_STREAMS[name]:
            flags.append(f"{name} {stats['rate_hz']} Hz")
        if stats["max_gap_s"] is not None and stats["max_gap_s"] > MAX_GAP_S:
            flags.append(f"{name} gap {stats['max_gap_s']} s")
    battery = record.get("battery") or {}
    row.update({"rest_v": battery.get("rest_v"), "min_v": battery.get("min_v"),
                "onset_offset_s": record.get("onset_offset_s"), "alignment": record.get("alignment")})
    if lag:
        row.update({"gyro_lag_s": lag["lag_s"], "gyro_corr": lag["correlation"]})
        if abs(lag["correlation"]) < MIN_CORRELATION:
            flags.append(f"weak gyro match {lag['correlation']}")
        elif record.get("alignment") != "gyro" and record.get("onset_offset_s") is not None \
                and abs(lag["lag_s"] - record["onset_offset_s"]) > ONSET_DISAGREEMENT_S:
            flags.append(f"onset offset {record['onset_offset_s']} vs gyro {lag['lag_s']} s")
    else:
        flags.append("no gyro alignment (too little turning or no gyro)")
    row["flags"] = "; ".join(flags)
    return row


# ───────────────────────────── 3. wheel / IMU descriptors ─────────────────────────────
# Slope of a signal over [lo, hi) by least squares (nan with < 4 samples).
def window_slope(times, values, lo, hi):
    mask = (times >= lo) & (times < hi)
    if mask.sum() < 4:
        return float("nan")
    return float(np.polyfit(times[mask], values[mask], 1)[0])


# The IMU's forward axis: (column, sign) of the horizontal accelerometer axis that best
# correlates with the camera's forward acceleration over the trial (None if unclear).
def imu_forward_axis(imu, motion):
    camera_accel = np.gradient(motion["vx"], motion["t"])
    best = None
    for column in ("ax", "ay"):
        imu_on_grid = np.interp(motion["t"], imu["t"], imu[column] - np.median(imu[column]))
        if np.std(imu_on_grid) < 1e-6 or np.std(camera_accel) < 1e-6:
            continue
        correlation = float(np.corrcoef(imu_on_grid, camera_accel)[0, 1])
        if best is None or abs(correlation) > abs(best[2]):
            best = (column, 1 if correlation >= 0 else -1, correlation)
    return best if best and abs(best[2]) > 0.3 else None


# t_* descriptors of one trial (module docstring), from the aligned camera track, the
# wheel odometers and the IMU. Returns {name: value}.
def telemetry_descriptors(trial, streams):
    track, wheels, imu = streams["track"], streams["wheels"], streams["imu"]
    if track is None or len(track["t"]) < 20:
        return {}
    motion = K.smoothed_motion(track["t"], track["x"], track["y"], track["yaw"])
    forward_axis = imu_forward_axis(imu, motion) if imu else None
    collected = {}

    # Append one value to (quantity, group) for one direction.
    def add(quantity, group, direction, value):
        if value is not None and np.isfinite(value):
            collected.setdefault((quantity, group), {}).setdefault(direction, []).append(float(value))

    for segment in K.segments_of(trial["steps"]):
        if segment.regime not in ("translation", "rotation", "arc", "crawl"):
            continue
        group, direction = segment.group or segment.regime, segment.direction
        tail_start = segment.end - K.STEADY_TAIL * (segment.end - segment.start)
        command_left, command_right = K.track_speeds(segment.linear, segment.angular)
        steady = K.steady_response(motion, segment)
        if wheels is not None:
            left_speed = window_slope(wheels["t"], wheels["left_m"], tail_start, segment.end)
            right_speed = window_slope(wheels["t"], wheels["right_m"], tail_start, segment.end)
            ratios = [measured / commanded for measured, commanded in
                      ((left_speed, command_left), (right_speed, command_right)) if abs(commanded) > 0.02]
            if ratios:
                add("wtrack", group, direction, float(np.mean(ratios)))
            mean_wheel_speed = (left_speed + right_speed) / 2
            if segment.regime in ("translation", "crawl") and abs(mean_wheel_speed) > 0.02:
                add("slip", group, direction, 1.0 - steady["vx"] / mean_wheel_speed)
            wheel_yaw_rate = (right_speed - left_speed) / K.TRACK_M
            if segment.regime in ("rotation", "arc") and abs(wheel_yaw_rate) > K.MOVE_RATE:
                add("weff", group, direction, steady["w"] / wheel_yaw_rate)
        if forward_axis and abs(segment.linear) > 1e-9:
            column, sign = forward_axis[0], forward_axis[1]
            forward = sign * (imu[column] - np.median(imu[column])) * np.sign(segment.linear)
            if segment.from_rest:
                start_mask = (imu["t"] >= segment.start) & (imu["t"] < segment.start + RESPONSE_WINDOW_S)
                if start_mask.sum():
                    add("accel", group, direction, float(forward[start_mask].max()))
            if segment.to_rest:
                stop_mask = (imu["t"] >= segment.end) & (imu["t"] < segment.end + RESPONSE_WINDOW_S)
                if stop_mask.sum():
                    add("brake", group, direction, float(-forward[stop_mask].min()))
    result = {}
    for (quantity, group), by_direction in collected.items():
        mean, _ = K.combine_directions(by_direction)
        if np.isfinite(mean):
            result[f"t_{quantity}@{group}"] = mean
    if forward_axis:
        result["t_imu_forward_axis"] = f"{'+' if forward_axis[1] > 0 else '-'}{forward_axis[0]}"
    return result


# ───────────────────────────── report ─────────────────────────────
# Write a list of dict rows as CSV (columns = union of keys, in first-seen order).
def write_rows(path, rows):
    columns = []
    for row in rows:
        columns += [key for key in row if key not in columns]
    with open(path, "w", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


# qa/report.md: alignment summary, flagged trials, stream rates, descriptor means per test.
def write_report(out_dir, session_dir, qa_rows, descriptor_rows, realigned):
    lags = [row["gyro_lag_s"] for row in qa_rows if row.get("gyro_lag_s") is not None
            and abs(row.get("gyro_corr") or 0) >= MIN_CORRELATION]
    differences = [row["gyro_lag_s"] - row["onset_offset_s"] for row in qa_rows
                   if row.get("gyro_lag_s") is not None and row.get("onset_offset_s") is not None
                   and row.get("alignment") != "gyro"]
    flagged = [row for row in qa_rows if row["flags"]]
    lines = [f"# Intake - {D.display_path(session_dir)}", "",
             f"{datetime.datetime.now():%Y-%m-%d %H:%M} · {len(qa_rows)} trials · real_trials/intake.py "
             f"(PHASE2_PLAN P2-0)" + (" · gyro alignment APPLIED" if realigned else ""), "",
             "## Gyro alignment", ""]
    if lags:
        lines.append(f"camera lag from the gyro: median {np.median(lags):.3f} s (range {min(lags):.3f}-"
                     f"{max(lags):.3f} s) over {len(lags)} trials with a match >= {MIN_CORRELATION}")
    if differences:
        lines.append(f"gyro lag minus the recorder's onset offset: median {np.median(differences):+.3f} s, "
                     f"range {min(differences):+.3f} to {max(differences):+.3f} s - the onset rule's timing "
                     "error (it also hid the rover's own command-to-motion delay)")
    lines += ["", f"## Flagged trials ({len(flagged)} of {len(qa_rows)})", ""]
    if flagged:
        lines += ["| set/test/rep | flags |", "|---|---|"]
        lines += [f"| {row['set']}/{row['test']}/rep{row['rep']} | {row['flags']} |" for row in flagged]
    else:
        lines.append("None.")
    lines += ["", "## Stream rates (median over trials)", "", "| stream | Hz | largest gap [s] |", "|---|---|---|"]
    for name in ("camera", "gyro", "imu", "wheels", "volt", "odom"):
        rates = [row.get(f"{name}_hz") for row in qa_rows if row.get(f"{name}_hz")]
        gaps = [row.get(f"{name}_gap_s") for row in qa_rows if row.get(f"{name}_gap_s") is not None]
        lines.append(f"| {name} | {np.median(rates) if rates else 0:.1f} | {max(gaps) if gaps else float('nan'):.2f} |")
    lines += ["", "## Wheel / IMU descriptors (real only; mean over trials)", "",
              "t_wtrack = measured / commanded wheel speed; t_slip = 1 - body / wheel speed; t_weff = body yaw "
              "rate / wheel-differential yaw rate; t_accel / t_brake in m/s^2.", "",
              "| test | descriptor | mean | sd | n |", "|---|---|---|---|---|"]
    by_key = {}
    for row in descriptor_rows:
        for name, value in row.items():
            if name.startswith("t_") and isinstance(value, float):
                by_key.setdefault((row["test"], name), []).append(value)
    for (test, name), values in sorted(by_key.items()):
        lines.append(f"| {test} | {name} | {np.mean(values):.3f} | "
                     f"{np.std(values, ddof=1) if len(values) > 1 else float('nan'):.3f} | {len(values)} |")
    (out_dir / "report.md").write_text("\n".join(lines) + "\n")


# Run the intake over a dataset: QA + gyro lag (+ --realign) + t_* descriptors.
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", help="real_runs/<dataset>")
    parser.add_argument("--realign", action="store_true",
                        help="apply the gyro alignment (rep<N>.csv replaced, original kept as rep<N>_onset.csv), "
                             "then rebuild the dataset's features")
    args = parser.parse_args()
    session_dir = D.find_session(args.dataset)
    manifest, trials = dataset_trials(session_dir)
    qa_rows, descriptor_rows, realigned = [], [], 0
    # pass 1: every trial's gyro lag; the median of the good ones is the rig's camera lag
    for trial in trials:
        files = trial["files"]
        trial["streams"] = {"camera": load_columns(files["raw"]), "gyro": load_columns(files["gyro"]),
                            "imu": load_columns(files["imu"]), "wheels": load_columns(files["wheels"]),
                            "volt": load_columns(files["volt"]), "odom": load_columns(files["odom"])}
        trial["lag"] = gyro_lag(trial["streams"]["camera"], trial["streams"]["gyro"],
                                float(trial["record"].get("sequence_s", 0.0)))
    good_lags = [trial["lag"]["lag_s"] for trial in trials
                 if trial["lag"] and abs(trial["lag"]["correlation"]) >= MIN_CORRELATION]
    median_lag = float(np.median(good_lags)) if good_lags else None
    # pass 2: QA, (re)alignment, descriptors
    for trial in trials:
        files, streams, lag = trial["files"], trial["streams"], trial["lag"]
        if args.realign:
            if lag and abs(lag["correlation"]) >= MIN_CORRELATION:
                apply_gyro_alignment(trial, lag)
                realigned += 1
            elif median_lag is not None and files["raw"].exists():
                apply_gyro_alignment(trial, {"lag_s": round(median_lag, 3), "correlation": None}, "gyro-median")
                realigned += 1
        qa_rows.append(trial_qa(trial, streams, lag))
        streams["track"] = load_columns(files["csv"])
        descriptors = telemetry_descriptors(trial, streams)
        files["meta"].with_name(f"rep{trial['rep']}_telemetry.json").write_text(json.dumps(descriptors, indent=1))
        descriptor_rows.append({"set": trial["set"], "test": trial["test"], "rep": trial["rep"], **descriptors})
    if realigned:
        D.rebuild(session_dir)
    out_dir = session_dir / "qa"
    out_dir.mkdir(exist_ok=True)
    write_rows(out_dir / "trials.csv", qa_rows)
    write_rows(out_dir / "telemetry_descriptors.csv", descriptor_rows)
    write_report(out_dir, session_dir, qa_rows, descriptor_rows, realigned)
    print(f"{len(trials)} trials, {sum(1 for row in qa_rows if row['flags'])} flagged, {realigned} realigned "
          f"-> {out_dir / 'report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
