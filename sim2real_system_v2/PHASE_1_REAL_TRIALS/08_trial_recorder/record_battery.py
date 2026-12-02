#!/usr/bin/env python3
"""RECORD the real-rover test battery into a dataset. Real rover only: no Isaac, no optimiser.

For every set (fit, then holdout), every test and every repeat:
  1. HOME     the rover returns to the test's taught start station (camera coarse +
              lidar fine + acceptance gate, loop/stations.py)
  2. DRIVE    the command sequence runs on the Jetson (rover_agent.py) while the overhead
              camera records the true path (poses + raw video) and the rover's wheel odometry
  3. STORE    aligned track (t=0 at the sequence start), raw track, frame times, odometry,
              trial record (start gate, alignment, battery), extracted features
  4. SHOW     the window draws the path live on the camera, then the trial's features and
              its command-vs-measured plot; the progress grid fills in
  5. RENDER   (background, paused while the rover drives) the annotated trial video - the
              rover moving with its path being drawn - and the trial card image

After the last trial the rover parks and its base driver stops ("REAL ROVER DONE"); the
remaining videos finish rendering, every test gets a paths.png, and dataset.json /
README.md / features.csv are finalised. The dataset (real_runs/<surface>_<stamp>/, see
dataset.py) is everything the offline simulation step needs.

    source ros2env.sh && cd sim2real_calib
    python3 real_trials/record_battery.py --surface concrete                   # 12 tests x 3, fit + holdout
    python3 real_trials/record_battery.py --surface concrete --tests quick --sets fit
    python3 real_trials/record_battery.py --surface concrete --tests T1,T2 --repeats 5
    python3 real_trials/record_battery.py --resume real_runs/concrete_20261201_101500   # after a battery stop

Round-robin order (default) records rep 1 of every test, then rep 2, ... so a run cut short
still covers every test. A resumed session keeps every finished trial; its tests, sets and
repeats come from its dataset.json. If the rig changed in between (grid / stickers /
stations re-done), the new state is snapshotted separately and later trials point to it.

Prerequisites (run_real.py does them in order): grid + sticker calibration, rig check,
workspace check, taught stations. Safety: the rover only drives inside the configured
workspace (abort + stop on leaving it or losing the camera), the agent zeroes on any link
loss, and recording stops at loop_config.yaml battery_min_v (resume after charging).
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/real_trials/record_battery.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import datetime
import json
import math
import os
import sys
import time
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SC = HERE.parent
for sub in ("loop", "optimize", "viz", "calib", "capture"):
    sys.path.insert(0, str(SC / sub))
sys.path.insert(0, str(HERE))

import dataset as D                                        # noqa: E402
import trial_view as V                                     # noqa: E402
import trial_video as TV                                   # noqa: E402
import build_targets as BT                                 # noqa: E402
import stations as ST                                      # noqa: E402
from homing import load_config, start_pose, go_to_pose, in_workspace, HomingError, CONFIG  # noqa: E402

ALIGN_TOL_S = 0.35
MAX_CAMERA_GAP_S = 0.5      # the feed runs at ~30 Hz (max gap 0.18 s on 2026-11-03)
# Battery. The voltage read right after a trial is the LOADED voltage: spins sag it 0.3-0.4 V
# and it recovers within seconds, so a floor on it stopped sessions on a half-full pack
# (concrete 2026-11-11). The floor is applied to the RESTING voltage measured before each
# trial; a separate in-trial guard stops the rover if the loaded voltage nears brownout.
DEFAULT_REST_MIN_V = 10.6   # loop_config battery_rest_min_v
DEFAULT_SAG_ABORT_V = 10.25 # loop_config battery_sag_abort_v (the pack browned out at 10.17 V)
# High-current tests (a step of HIGH_LOAD_SPEED or faster: the 1.0 m/s bursts) only run on a
# fresh pack. On light_carpet 2026-12-02 the K01 1.0 m/s burst sagged the pack from 11.19 V
# (resting) to 9.94 V and ended the session; at 11.51 V the same burst only reached 11.26 V.
# Below DEFAULT_HIGH_LOAD_MIN_V (loop_config battery_high_load_min_v) such trials are deferred
# to the next charge and the session goes on with the others.
HIGH_LOAD_SPEED = 0.8
DEFAULT_HIGH_LOAD_MIN_V = 11.4
SESSION = {"t0": time.time(), "trial_count": 0}   # session start + trials recorded this run
LOST_WAIT_S = 900.0         # how long to wait for the rover to be put back in view
MAKEUP_PASSES = 1           # extra passes over a set's failed / missed trials before moving on


# ───────────────────────────── utilities ─────────────────────────────
# Session logger: each call prints '<HH:MM:SS> message', appends it to session.log and,
# once the window exists, shows it in the window's log ticker (sink).
class Log:
    def __init__(self, path):
        self.file = open(path, "a")
        self.sink = None

    def __call__(self, *parts):
        text = " ".join(str(part) for part in parts)
        stamp = datetime.datetime.now().strftime("%H:%M:%S")
        print(f"{stamp} {text}", flush=True)
        self.file.write(f"{stamp} {text}\n")
        self.file.flush()
        if self.sink is not None:
            self.sink(f"{stamp} {text}")


# Expected delay from the rover's sequence start to camera-visible motion: camera lag
# (fusion.cam_latency_s) + link/motor lag (timing.link_latency_s).
def nominal_latency(cfg):
    return (float(cfg.get("fusion", {}).get("cam_latency_s", 0.71))
            + float(cfg.get("timing", {}).get("link_latency_s", 0.15)))


# How much to shift a trial's time axis so t=0 is the sequence start as the rover
# executed it -> (offset_s, 'onset' | 'nominal', onset_estimate_s). The motion-onset
# estimate is used when it agrees with the rig's known latency; slow stick-slip spins
# fire the onset detector late, so then the nominal latency is used (same rule as the
# v1 loop, closed_loop.alignment_offset).
def alignment_offset(raw_track, steps, cfg):
    onset_estimate = BT.aligned_offset(raw_track[:, 0], raw_track[:, 1], raw_track[:, 2], raw_track[:, 3], steps)
    nominal = nominal_latency(cfg)
    if abs(onset_estimate - nominal) <= ALIGN_TOL_S:
        return onset_estimate, "onset", onset_estimate
    return nominal, "nominal", onset_estimate


# Reject a trial whose camera track has a gap: any gap > max_gap inside the sequence,
# or > max_gap + 1 s at its start/end. Returns the reason, or None if usable.
def recording_problem(t, sequence_s, max_gap=MAX_CAMERA_GAP_S):
    t = np.asarray(t, float)
    in_sequence = t[(t >= 0.0) & (t <= sequence_s)]
    if len(in_sequence) < 10:
        return f"only {len(in_sequence)} samples during the {sequence_s:.1f} s sequence"
    edges = np.concatenate([[0.0], in_sequence, [sequence_s]])
    if float(np.max(np.diff(edges))) > max_gap + 1.0:
        return f"{float(np.max(np.diff(edges))):.2f} s without a camera fix"
    sample_gaps = np.diff(in_sequence)
    if len(sample_gaps) and sample_gaps.max() > max_gap:
        gap_index = int(np.argmax(sample_gaps))
        return f"{sample_gaps[gap_index]:.2f} s camera gap at t={in_sequence[gap_index]:.1f} s"
    return None


# Camera moved since the camera-guard reference? Small -> correct the homography in
# memory (and the dataset records the corrected one); large -> refuse to record.
def camera_check(cam, log):
    import camera_guard
    if not hasattr(cam, "cam"):                    # no image stream (fake camera)
        return
    try:
        guard = camera_guard.CameraGuard()
    except FileNotFoundError:
        log("[camera] no reference image - run loop/camera_guard.py --save-reference "
            "(camera-move detection disabled)")
        return
    pose = cam.pose(1.0)
    frame = cam.cam.read()[0]
    guard_result = guard.check(frame, rover_xy=list(pose[1:3]) if pose else None)
    if not guard_result.get("ok"):
        raise RuntimeError(f"camera check failed: {guard_result.get('why')}")
    if guard_result["moved"]:
        cam.set_grid_homography(guard_result["H_m2img"])
        log(f"[camera] moved {guard_result['shift_px']} px since the reference -> corrected homography "
            f"used (and stored in the dataset)")
    else:
        log(f"[camera] unmoved ({guard_result['shift_px']} px)")


# (test, rep) pairs of one set in recording order: round-robin (rep 1 of every test,
# then rep 2, ...) or test-by-test.
# Order of the trials of one set. round-robin: rep 1 of every test, then rep 2, ...;
# shuffled (default): round-robin with the tests in a seeded random order in every round,
# so no test always runs at the same point of the battery discharge; test: all repeats of
# one test, then the next.
def trial_order(tests, repeats, order="shuffled", seed=0):
    import random
    if order == "test":
        return [(test, rep) for test in tests for rep in range(1, repeats + 1)]
    if order == "shuffled":
        shuffler = random.Random(seed)
        trials = []
        for rep in range(1, repeats + 1):
            round_tests = list(tests)
            shuffler.shuffle(round_tests)
            trials += [(test, rep) for test in round_tests]
        return trials
    return [(test, rep) for rep in range(1, repeats + 1) for test in tests]


# Battery voltage summary of one trial from the rover's ~10 Hz voltage log (times relative
# to the sequence start): resting = median over the stationary pre-roll and the sequence's
# idle lead-in; min / mean over the moving part; end = the last sample.
def battery_summary(volt_rows, lead_in_s, sequence_s):
    if not volt_rows:
        return None
    times = np.array([row[0] for row in volt_rows])
    volts = np.array([row[1] for row in volt_rows])
    resting = volts[(times >= -0.6) & (times <= lead_in_s)]
    moving = volts[(times > lead_in_s) & (times <= sequence_s)]
    return {"rest_v": round(float(np.median(resting)), 3) if len(resting) else None,
            "min_v": round(float(moving.min()), 3) if len(moving) else None,
            "mean_v": round(float(moving.mean()), 3) if len(moving) else None,
            "end_v": round(float(volts[-1]), 3), "samples": int(len(volts))}


# The pose a test starts from: its taught station, else the loop_config start pose.
def station_pose(cfg, test):
    station = ST.load_station(test)
    if station is not None:
        return tuple(station["camera_pose"])
    return start_pose(cfg, test)


# Drive to loop_config's park pose (if any) at the end.
def park_rover(rover, tracker, cfg, log, view):
    view.status("parking the rover")
    park_pose = cfg.get("park")
    if park_pose:
        try:
            go_to_pose(rover, tracker, (park_pose["x"], park_pose["y"], math.radians(park_pose["yaw"])),
                       cfg, log=log)
        except Exception as exc:
            log(f"[real] park failed: {exc}")


# ───────────────────────────── hardware ─────────────────────────────
# Real rig: overhead camera (+ camera-guard check), rover link, fused tracker.
# Returns (cam, rover, tracker, H_m2img actually used, synthetic_camera=False).
def open_real_rig(args, cfg, session_dir, log):
    from camera_track import CameraTrack
    from rover_link import RoverLink
    cam = CameraTrack(allow_approximate=args.allow_approximate)
    cam.latency_s = cfg.get("fusion", {}).get("cam_latency_s", 0.0)
    camera_check(cam, log)
    rover = RoverLink(log=log, logfile=str(session_dir / "rover_agent.log"), fusion_cfg=cfg.get("fusion", {}))
    rover.open()
    ST.set_guard(rover, cfg)
    fusion_cfg = cfg.get("fusion", {})
    tracker = cam
    if fusion_cfg.get("enabled", True):
        from localizer import FusedTracker
        tracker = FusedTracker(cam, rover, cam_latency_s=fusion_cfg.get("cam_latency_s", 0.2),
                               gain=fusion_cfg.get("gain", 0.3))
    taught = ST.list_stations()
    untaught = [test for test in args.plan if test not in taught]
    if untaught:
        log(f"[stations] NOT taught: {untaught} -> they start from the camera-only config pose. "
            f"Teach them first: python3 real_trials/run_real.py --surface {args.surface} stations")
    return cam, rover, tracker, np.asarray(cam.H_m2img, float), False


# TEST ONLY: fake_rover.py + a fake overhead camera stand in for the hardware, in an
# isolated ROS domain; stations are taught into the session folder. Returns the same
# tuple as open_real_rig (with the virtual camera's homography).
def open_fake_rig(args, cfg, session_dir, log):
    import atexit
    import subprocess
    sys.path.insert(0, str(SC / "loop" / "tests"))
    saved_env = {key: os.environ.get(key) for key in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY")}
    os.environ.update(ROS_DOMAIN_ID="91", ROS_LOCALHOST_ONLY="1")
    import test_stations_sim as TS
    fake_rover = subprocess.Popen([sys.executable, str(SC / "loop" / "tests" / "fake_rover.py"),
                                   "0.5", "0.5", "1.5708"], start_new_session=True)
    atexit.register(lambda: os.killpg(fake_rover.pid, 15))
    time.sleep(2.0)
    cam = TS.FakeCamera()
    cfg.setdefault("fusion", {})["cam_latency_s"] = cam.latency   # align with the FAKE camera's lag
    from rover_link import RoverLink
    from localizer import FusedTracker
    rover = RoverLink(host="local", log=log, fusion_cfg=cfg.get("fusion", {}))
    rover.open()
    ST.set_guard(rover, cfg)
    tracker = FusedTracker(cam, rover, cam_latency_s=0.15)
    for key, value in saved_env.items():
        if value is None:
            os.environ.pop(key, None)
        else:
            os.environ[key] = value
    ST.ST_DIR = session_dir / "stations"
    cfg["stations"]["lidar_offset"] = [0.0, 0.0, 0.0]         # fake rover conventions
    cfg["stations"]["lidar_flip"] = False
    for test in args.plan:
        if ST.load_station(test) is None:
            ST.teach(rover, cam, tracker, test, cfg, log)
    return cam, rover, tracker, V.synthetic_homography((1.0, 1.0)), True   # fake world: 1 m grid


# ───────────────────────────── one trial ─────────────────────────────
# One real trial (see module docstring): home to the station, record camera (+ raw
# video) and wheel odometry while the rover runs the sequence (abort if the camera loses
# the rover or it leaves the workspace), then align, store and extract features.
def record_trial(rig, cfg, session_dir, rig_name, set_name, test, rep, steps, view, renders, log):
    cam, rover, tracker = rig
    files = D.trial_files(session_dir, set_name, test, rep)
    files["dir"].mkdir(parents=True, exist_ok=True)
    earlier_paths = [D.load_track(D.trial_files(session_dir, set_name, test, earlier)["csv"])
                     for earlier in D.recorded_reps(session_dir, set_name, test) if earlier < rep]
    view.start_trial(set_name, test, rep, steps, station_pose(cfg, test), earlier_paths)
    view.status(f"{test} rep {rep} ({set_name}): returning to the start station")
    station_record = ST.goto_station(rover, cam, tracker, test, cfg, log)
    guard_events_before = len(rover.guard_events)
    partial_before = getattr(cam, "n_partial", 0)
    view.set_battery(rover.voltage)
    view.status(f"{test} rep {rep} ({set_name}): driving")
    view.start_driving()
    if renders is not None:
        renders.pause()                          # nothing competes with the tracker now
    cam.start_recording(video_path=files["video"])
    rover.odom_log = []
    for log_name in ("gyro_log", "imu_log", "wheels_log", "volt_log"):   # rover telemetry streams
        if hasattr(rover, log_name):
            setattr(rover, log_name, [])
    sag_abort_v = float(cfg.get("battery_sag_abort_v", DEFAULT_SAG_ABORT_V))
    preroll_start = time.time()
    while time.time() - preroll_start < 0.6:     # stationary pre-roll
        view.update_live(cam.pose(0.5))
        time.sleep(0.02)
    lost_state = {"since": None}

    # Called every tick of the running sequence; returns a reason string to abort.
    def guard(elapsed):
        camera_pose = cam.pose(0.5)
        view.update_live(camera_pose, elapsed)
        if camera_pose is None:
            lost_state["since"] = lost_state["since"] or time.time()
            return "camera lost the rover" if time.time() - lost_state["since"] > 1.5 else None
        lost_state["since"] = None
        if not in_workspace(cfg, camera_pose[1], camera_pose[2]):
            return f"left the workspace at ({camera_pose[1]:.2f},{camera_pose[2]:.2f})"
        loaded_v = getattr(rover, "voltage_fast", float("nan"))
        if sag_abort_v and loaded_v == loaded_v and loaded_v < sag_abort_v:
            return f"battery sagged to {loaded_v:.2f} V (< {sag_abort_v} V, near brownout)"
        return None

    sequence_start = None
    try:
        sequence_start = rover.run_sequence(steps, on_tick=guard)
        coast_start = time.time()
        while time.time() - coast_start < 1.0:   # capture the coast-down
            view.update_live(cam.pose(0.5))
            time.sleep(0.02)
    finally:
        camera_rows, frame_times = cam.stop_recording()
        wheel_odom = rover.odom_log or []
        rover.odom_log = None
        telemetry = {}
        for log_name in ("gyro_log", "imu_log", "wheels_log", "volt_log"):
            telemetry[log_name] = getattr(rover, log_name, None) or []
            if hasattr(rover, log_name):
                setattr(rover, log_name, None)
        if renders is not None:
            renders.resume()
    camera_rows = np.array(camera_rows, float)
    if len(camera_rows) < 10:
        raise HomingError(f"only {len(camera_rows)} camera samples recorded")
    raw_track = camera_rows.copy()
    raw_track[:, 0] -= sequence_start
    sequence_s = sum(float(step["duration"]) for step in steps)
    problem = recording_problem(raw_track[:, 0], sequence_s)
    if problem:                                  # a feed hiccup would corrupt step features
        raise HomingError(f"camera recording unusable: {problem}")
    offset_s, alignment_method, onset_estimate = alignment_offset(raw_track, steps, cfg)
    aligned = raw_track.copy()
    aligned[:, 0] -= offset_s
    aligned = aligned[aligned[:, 0] >= 0.0]
    D.write_csv(files["raw"], raw_track)
    D.write_csv(files["csv"], aligned)
    if wheel_odom:
        D.write_csv(files["odom"], [(t - sequence_start, x, y, yaw, vx, wz) for t, x, y, yaw, vx, wz in wheel_odom],
                    ("t", "x", "y", "yaw", "vx", "wz"))
    # rover telemetry, times relative to the sequence start (rover clock mapped to desktop)
    for log_name, file_key, header in (("gyro_log", "gyro", ("t", "wz")),
                                       ("imu_log", "imu", ("t", "ax", "ay", "az", "gx", "gy", "gz")),
                                       ("wheels_log", "wheels", ("t", "left_m", "right_m")),
                                       ("volt_log", "volt", ("t", "v"))):
        if telemetry[log_name]:
            D.write_csv(files[file_key], [(row[0] - sequence_start, *row[1:]) for row in telemetry[log_name]], header)
    D.write_csv(files["frames"], [(t - sequence_start - offset_s,) for t in frame_times], ("t",))
    lead_in_s = 0.0
    for entry in steps:                                   # leading idle steps = resting window
        if abs(entry["linear"]) > 1e-9 or abs(entry["angular"]) > 1e-9:
            break
        lead_in_s += float(entry["duration"])
    battery = battery_summary([(row[0] - sequence_start, row[1]) for row in telemetry["volt_log"]],
                              lead_in_s, sequence_s)
    if battery and battery.get("rest_v"):
        rover.last_rest_v = battery["rest_v"]
    missing_streams = [name.replace("_log", "") for name, rows in telemetry.items() if not rows]
    if missing_streams and hasattr(rover, "volt_log"):
        log(f"[real] WARNING: no {', '.join(missing_streams)} telemetry from the rover this trial "
            f"(old rover_agent, or the topic is not published: imu=/imu/data_raw, wheels=/odom/odom_raw, "
            f"volt=/voltage)")
    SESSION["trial_count"] += 1
    record = {"test": test, "set": set_name, "rep": rep, "rig": rig_name,
              "recorded_at": datetime.datetime.now().isoformat(timespec="seconds"),
              "sequence_s": sequence_s, "start": station_record,
              "onset_offset_s": round(float(offset_s), 3), "alignment": alignment_method,
              "onset_estimate_s": round(float(onset_estimate), 3), "n_camera": int(len(aligned)),
              "n_partial": int(getattr(cam, "n_partial", 0) - partial_before),
              "n_video_frames": len(frame_times), "battery_v": rover.voltage, "battery": battery,
              "session_trial": SESSION["trial_count"],
              "session_elapsed_s": round(time.time() - SESSION["t0"], 1),
              "step_times": [[index, round(step_time - sequence_start, 4)]
                             for index, step_time in getattr(rover, "last_step_times", [])],
              "telemetry_samples": {name.replace("_log", ""): len(rows) for name, rows in telemetry.items()},
              "obstacle_stops": rover.guard_events[guard_events_before:]}
    files["meta"].write_text(json.dumps(record, indent=2, default=float))
    displacement_m = math.hypot(aligned[-1, 1] - aligned[0, 1], aligned[-1, 2] - aligned[0, 2])
    turned_deg = math.degrees(abs(np.unwrap(aligned[:, 3])[-1] - aligned[0, 3]))
    log(f"[real] {set_name}/{test} rep {rep}: {len(aligned)} samples, moved {displacement_m * 100:.1f} cm, "
        f"turned {turned_deg:.0f} deg, onset offset {offset_s:+.2f}s, battery "
        + (f"rest {battery['rest_v']} / min {battery['min_v']} V" if battery and battery.get("rest_v")
           else f"{rover.voltage:.2f} V"))
    return aligned


# Record one trial with retries; link drops, rover reboots and lost base drivers are
# waited out / restarted (same handling as the v1 loop). Returns the aligned track or
# None when every attempt failed. The battery floor raises (stop + resume later).
def wait_for_rover_in_view(cam, rover, cfg, view, log):
    try:
        rover.stop()
    except Exception:
        pass
    log("[real] THE CAMERA HAS LOST THE ROVER - put it back on the grid (inside the fence); recording "
        "continues by itself once all three stickers are tracked for 1 s")
    print("\a", end="", flush=True)
    deadline, visible_since = time.time() + LOST_WAIT_S, None
    while time.time() < deadline:
        pose = cam.pose(0.5)
        view.update_live(pose)
        view.status("CAMERA LOST THE ROVER - put it back on the grid; continuing when it is tracked")
        if pose is not None and in_workspace(cfg, pose[1], pose[2]):
            visible_since = visible_since or time.time()
            if time.time() - visible_since > 1.0:
                log(f"[real] rover tracked again at ({pose[1]:.2f}, {pose[2]:.2f}) - continuing")
                return True
        else:
            visible_since = None
        time.sleep(0.1)
    return False


# Does a test drive a high-current step (|linear| >= HIGH_LOAD_SPEED)?
def is_high_load(steps):
    return any(abs(float(entry.get("linear", 0.0))) >= HIGH_LOAD_SPEED for entry in steps)


# One trial with up to `retries` extra attempts. A rover the camera cannot see is waited
# for (wait_for_rover_in_view) without spending an attempt - before, a rover parked at the
# grid edge burned every attempt of two trials in a row (light_carpet 2026-12-01).
def record_with_retries(rig, cfg, session_dir, rig_name, set_name, test, rep, steps, view, renders, log,
                        retries, resume_hint):
    cam, rover, tracker = rig
    battery_min_v = float(cfg.get("battery_min_v", 0))
    rest_min_v = float(cfg.get("battery_rest_min_v", DEFAULT_REST_MIN_V))
    attempt = 0
    while attempt <= retries:
        if cam.pose(1.0) is None and not wait_for_rover_in_view(cam, rover, cfg, view, log):
            raise RuntimeError(f"the rover was out of the camera view for {LOST_WAIT_S / 60:.0f} min - put it "
                               f"back on the grid, then {resume_hint}")
        rest_v = getattr(rover, "last_rest_v", None)
        if rest_v is not None and rest_min_v and rest_v < rest_min_v:
            raise RuntimeError(f"battery resting voltage {rest_v:.2f} V < {rest_min_v} V - charge the rover, "
                               f"then {resume_hint}")
        if rest_v is None and battery_min_v and rover.voltage == rover.voltage and rover.voltage < battery_min_v:
            raise RuntimeError(f"battery {rover.voltage:.2f} V < {battery_min_v} V - charge the rover "
                               f"(it browns out on a low pack), then {resume_hint}")
        try:
            return record_trial(rig, cfg, session_dir, rig_name, set_name, test, rep, steps, view, renders, log)
        except Exception as exc:
            if "battery sagged" in str(exc):
                rover.stop()
                raise RuntimeError(f"{exc} - charge the rover, then {resume_hint}") from exc
            if "camera lost the rover" in str(exc):          # waited for at the loop top; no attempt spent
                rover.stop()
                log(f"[real] {set_name}/{test} rep {rep}: {exc}")
                if not wait_for_rover_in_view(cam, rover, cfg, view, log):
                    raise RuntimeError(f"the rover was out of the camera view for {LOST_WAIT_S / 60:.0f} min - "
                                       f"put it back on the grid, then {resume_hint}") from exc
                continue
            if getattr(rover, "alive", False) and not getattr(rover, "link_up", True):
                log(f"[real] {exc}; link down - waiting for it to reconnect")
                view.status("rover link down - reconnecting")
                if not rover.wait_link(rover.reconnect_timeout):
                    raise RuntimeError(f"rover link did not come back - check its power / WiFi / "
                                       f"Tailscale, then {resume_hint}")
                log("[real] link back - retrying the trial")
            elif not rover.alive and hasattr(rover, "reopen"):
                log(f"[real] {exc}; rover agent gone - waiting up to 10 min for the rover to come back")
                view.status("rover unreachable - check its power / WiFi")
                rover.reopen(600.0)
                log(f"[rover] reconnected: battery {rover.voltage:.2f} V")
            elif "base driver stopped" in str(exc) or (hasattr(rover, "base_alive") and not rover.base_alive):
                log(f"[real] {exc}; restarting the rover base driver")
                view.status("rover base driver lost - restarting it")
                rover.restart_bringup()
            elif not rover.alive or "motors" in str(exc):
                raise
            if "link to the rover stalled" in str(exc):
                log(f"[real] {exc}; waiting up to 90 s for the link to recover")
                view.status("rover link stalled - waiting for WiFi")
                wait_deadline = time.time() + 90.0
                while time.time() < wait_deadline and rover.alive and rover.rx_age > 0.5:
                    time.sleep(0.5)
                if not rover.alive or rover.rx_age > 0.5:
                    raise RuntimeError(f"rover link did not recover in 90 s - fix the WiFi, then {resume_hint}")
            rover.stop()
            log(f"[real] {set_name}/{test} rep {rep} attempt {attempt + 1} failed: {exc}")
            view.mark(set_name, test, rep, "fail" if attempt == retries else "run")
            attempt += 1
    log(f"[real] {set_name}/{test} rep {rep} skipped after {retries + 1} attempts (made up at the end of the set)")
    return None


# After a trial: features, the test's running summary, the window, background render,
# dataset.json + README.
def after_trial(session_dir, manifest, plan, set_name, test, rep, track, view, renders, log):
    steps = plan[test]
    scoring = manifest.get("scoring", {}).get(test, [])
    trial_features = D.write_trial_features(session_dir, set_name, test, rep, steps)
    summary = D.summarize_test(session_dir, set_name, test, steps, scoring)
    view.finish_trial(set_name, test, rep, steps, track, trial_features, summary)
    if renders is not None:
        renders.submit(f"{set_name}/{test}/rep{rep}", TV.render_trial, session_dir, set_name, test, rep, steps)
    manifest = D.write_manifest(session_dir, manifest)
    D.write_readme(session_dir, manifest, plan, manifest.get("scoring", {}))
    shown = ", ".join(f"{name}={value:.3f}" for name, value in list(
        sorted(trial_features.items(), key=lambda item: D.feature_sort_key(item[0])))[:5])
    log(f"[features] {set_name}/{test} rep {rep}: {shown or 'none'}")


# A trial kept from an earlier run of a resumed session: show its stored track and
# features in the window (so the panels are not empty until the next new trial).
def show_recorded(view, session_dir, manifest, plan, set_name, test, rep):
    files = D.trial_files(session_dir, set_name, test, rep)
    trial_features = (json.loads(files["features"].read_text())["features"] if files["features"].exists()
                      else D.write_trial_features(session_dir, set_name, test, rep, plan[test]))
    summary_path = files["dir"] / "features.json"
    summary = json.loads(summary_path.read_text())["features"] if summary_path.exists() else {}
    view.finish_trial(set_name, test, rep, plan[test], D.load_track(files["csv"]), trial_features, summary)


# ───────────────────────────── main ─────────────────────────────
# Parse options, open the dataset (new or resumed), the rig and the window, record
# every set/test/repeat, then park, finish rendering and finalise the dataset.
def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--surface", help="floor surface name (names the dataset); required unless --resume")
    parser.add_argument("--tests", default="full", help="full | quick | comma list of tests / prefixes")
    parser.add_argument("--repeats", type=int, default=5, help="repeats per test per set")
    parser.add_argument("--sets", default="fit,holdout",
                        help="comma list, recorded in order (default fit,holdout: fit the sim on "
                             "'fit', check it on the unseen 'holdout')")
    parser.add_argument("--order", choices=("shuffled", "round-robin", "test"), default="shuffled",
                        help="shuffled (default): every round in a seeded random test order")
    parser.add_argument("--order-seed", type=int, default=None,
                        help="seed of the shuffled order (default: from the dataset time stamp)")
    parser.add_argument("--retries", type=int, default=2, help="extra attempts per failed trial")
    parser.add_argument("--config", default=str(CONFIG))
    parser.add_argument("--resume", metavar="SESSION_DIR", help="continue an interrupted dataset")
    parser.add_argument("--show", dest="show", action="store_true", default=True)
    parser.add_argument("--no-show", dest="show", action="store_false", help="no window (live.jpg still written)")
    parser.add_argument("--no-hold", action="store_true", help="exit at the end instead of keeping the window")
    parser.add_argument("--render", action="store_true",
                        help="render the annotated trial videos during the session (off by default: it slows "
                             "homing and keeps the rover waiting; make them afterwards with trial_video.py)")
    parser.add_argument("--no-render", action="store_true", help=argparse.SUPPRESS)   # the default now
    parser.add_argument("--keep-bringup", action="store_true",
                        help="leave a rover base driver we started running at the end")
    parser.add_argument("--allow-approximate", action="store_true")
    parser.add_argument("--test-fake-rover", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()

    # ---- dataset (new or resumed) ----
    if args.resume:
        session_dir = D.find_session(args.resume)
        manifest = D.load_manifest(session_dir)
        args.surface = manifest["surface"]
        tests = {test: session_dir / "rig" / "sequences" / f"{test}.yaml" for test in manifest["tests"]}
        sets, repeats = manifest["sets"], manifest["repeats"]
        order = manifest.get("order", "round-robin")            # older datasets: round-robin
        order_seed = manifest.get("order_seed", 0)
    else:
        if not args.surface:
            parser.error("--surface is required for a new dataset")
        tests = D.resolve_tests(args.tests)
        sets = [name.strip() for name in args.sets.split(",") if name.strip()]
        repeats, order = args.repeats, args.order
        session_dir = D.new_session_dir(args.surface, "TESTFAKE_" if args.test_fake_rover else "")
        order_seed = args.order_seed if args.order_seed is not None else int(time.time()) % 100000
    config = load_config(args.config)
    plan = {test: D.load_steps(path) for test, path in tests.items()}
    args.plan = plan
    log = Log(session_dir / "session.log")
    resume_hint = f"resume: python3 real_trials/record_battery.py --resume {D.display_path(session_dir)}"
    if not args.resume:
        manifest = {"schema": D.SCHEMA, "surface": args.surface, "tests": list(plan), "sets": sets,
                    "repeats": repeats, "order": order, "order_seed": order_seed,
                    "started": datetime.datetime.now().isoformat(timespec="seconds"),
                    "git": D.git_revision(), "command": " ".join(sys.argv),
                    "fake_rover_test": bool(args.test_fake_rover),
                    "scoring": {test: (config.get("scoring") or {}).get(test, []) for test in plan}}
    manifest["status"] = "recording"
    manifest.setdefault("sessions", []).append({"started": datetime.datetime.now().isoformat(timespec="seconds"),
                                                "command": " ".join(sys.argv)})
    D.write_manifest(session_dir, manifest)
    log(f"[record] dataset {session_dir}")
    log(f"[record] tests {list(plan)}; sets {sets}; {repeats} repeats; order {order} (seed {order_seed})"
        + ("  (RESUMED)" if args.resume else ""))

    cam = rover = tracker = view = renders = None
    exit_code = None
    try:
        # ---- rig + window ----
        opener = open_fake_rig if args.test_fake_rover else open_real_rig
        cam, rover, tracker, H_m2img, synthetic_camera = opener(args, config, session_dir, log)
        rig_name = D.snapshot_rig(session_dir, args.config, H_m2img, tests, ST.ST_DIR, synthetic_camera, log)
        log(f"[record] rig snapshot: {rig_name}/")
        grid_dims = D.recorded_grid_dims(session_dir, rig_name)
        workspace = config.get("workspace")
        view = V.TrialView(f"real trials - {args.surface}", cam, H_m2img, grid_dims, plan, sets, repeats,
                           manifest.get("scoring"),
                           (tuple(workspace["x"]), tuple(workspace["y"])) if workspace else None,
                           show=args.show, snapshot=session_dir / "live.jpg",
                           record=session_video_path(session_dir), synthetic_camera=synthetic_camera)
        log.sink = view.log
        view.set_battery(rover.voltage)
        renders = TV.RenderWorker(log) if args.render else None   # off: the rover never waits on video

        # ---- the battery ----
        # every set: one pass in the planned order, then MAKEUP_PASSES passes over the trials
        # that failed or were skipped, before the next set starts; high-current trials wait
        # for a fresh pack (is_high_load)
        high_load_min_v = float(config.get("battery_high_load_min_v", DEFAULT_HIGH_LOAD_MIN_V))
        deferred = set()
        for set_index, set_name in enumerate(sets):
            set_order = trial_order(list(plan), repeats, order, order_seed + set_index)
            for pass_number in range(1 + MAKEUP_PASSES):
                missing = [(test, rep) for test, rep in set_order if not D.trial_done(session_dir, set_name, test, rep)]
                if pass_number and not missing:
                    break
                if pass_number:
                    log(f"[record] make-up pass {pass_number}: {len(missing)} missed trial(s) of '{set_name}': "
                        + ", ".join(f"{test} rep {rep}" for test, rep in missing))
                for test, rep in set_order:
                    if D.trial_done(session_dir, set_name, test, rep):
                        if pass_number == 0:                              # resumed: keep it
                            view.mark_recorded(set_name, test, rep)
                            show_recorded(view, session_dir, manifest, plan, set_name, test, rep)
                        continue
                    rest_v = getattr(rover, "last_rest_v", None)
                    if is_high_load(plan[test]) and rest_v is not None and rest_v < high_load_min_v:
                        if (set_name, test, rep) not in deferred:
                            log(f"[real] {set_name}/{test} rep {rep} deferred: high-current test, pack at "
                                f"{rest_v:.2f} V resting (< {high_load_min_v} V) - recorded after the next charge")
                        deferred.add((set_name, test, rep))
                        view.mark(set_name, test, rep, "skip")
                        continue
                    deferred.discard((set_name, test, rep))
                    track = record_with_retries((cam, rover, tracker), config, session_dir, rig_name, set_name,
                                                test, rep, plan[test], view, renders, log, args.retries,
                                                resume_hint)
                    if track is None:
                        view.mark(set_name, test, rep, "fail")
                        continue
                    after_trial(session_dir, manifest, plan, set_name, test, rep, track, view, renders, log)

        # ---- the rover is done ----
        park_rover(rover, tracker, config, log, view)
        if tracker is not cam and hasattr(tracker, "close"):
            tracker.close()
        tracker = cam
        rover.close(stop_bringup=not args.keep_bringup)
        rover = None
        log("[real] " + "#" * 60)
        if deferred:
            log(f"[real] ROVER DONE FOR THIS CHARGE - {len(deferred)} high-current trial(s) wait for a fresh "
                "pack; charge it and run `record` again. It is safe to power the rover off")
            view.status("ROVER DONE FOR THIS CHARGE - charge it, then run record again")
        else:
            log("[real] REAL ROVER DONE - every trial recorded; it is safe to power the rover off")
            view.status("REAL ROVER DONE - safe to power it off; finishing the dataset")
        log("[real] " + "#" * 60)
    except KeyboardInterrupt:
        log("[record] interrupted - stopping the rover")
        exit_code = 130
    except Exception as exc:
        log(f"[record] STOPPED: {exc}")
        log(traceback.format_exc())
        log("[record] the rover has been stopped - it can be switched off / put on charge now")
        if view is not None:
            view.status(f"STOPPED: {exc}"[:90])
        exit_code = 1
    finally:
        # The rover first (stop + close), then the dataset (it must survive any teardown error).
        if rover is not None:
            try:
                rover.stop()
                rover.close(stop_bringup=not args.keep_bringup)
            except Exception as exc:
                log(f"[rover] close: {exc}")
        if tracker is not None and tracker is not cam and hasattr(tracker, "close"):
            tracker.close()
        try:
            finalise(session_dir, manifest, plan, view, renders, log, exit_code)
        except Exception as exc:
            log(f"[record] dataset finalise failed: {exc}")
            log(traceback.format_exc())
        if exit_code is not None:
            log(f"[record] partial dataset kept; {resume_hint}")
        if cam is not None:
            cam.close()
        if view is not None:
            log.sink = None
            if not args.no_hold and exit_code != 130:
                view.hold("finished - press q or close the window to exit")
            view.close()
    return exit_code or 0


# The window's whole-session recording path (never overwrites: _part2, ... on resume).
def session_video_path(session_dir):
    video_path = Path(session_dir) / "session_video.mp4"
    part_number = 2
    while video_path.exists():
        video_path = Path(session_dir) / f"session_video_part{part_number}.mp4"
        part_number += 1
    return video_path


# Finish the dataset: wait for the background renders (the window shows progress),
# draw each test's paths.png, write features.csv, dataset.json (final status) and
# README.md, save the final window image and close the session video.
def finalise(session_dir, manifest, plan, view, renders, log, exit_code):
    if renders is not None:
        renders.drain(lambda left: view.status(f"rendering trial videos: {left} left") if view else None)
    for set_name in manifest["sets"]:
        for test in plan:
            try:
                TV.render_paths(session_dir, set_name, test, plan[test])
            except Exception as exc:
                log(f"[render] {set_name}/{test} paths.png: {exc}")
    feature_rows = D.write_features_csv(session_dir, plan, manifest["sets"])
    manifest.pop("status", None)
    manifest["sessions"][-1]["ended"] = datetime.datetime.now().isoformat(timespec="seconds")
    manifest["sessions"][-1]["exit"] = "ok" if exit_code is None else ("interrupted" if exit_code == 130 else "stopped")
    manifest = D.write_manifest(session_dir, manifest)
    D.write_readme(session_dir, manifest, plan, manifest.get("scoring", {}))
    log(f"[record] dataset {manifest['status']}: {manifest['trials_recorded']}/{manifest['trials_planned']} "
        f"trials, {feature_rows} feature values -> {session_dir / 'README.md'}")
    missing = [f"{set_name}/{test} rep {rep}" for set_name in manifest["sets"] for test in plan
               for rep in range(1, manifest["repeats"] + 1) if not D.trial_done(session_dir, set_name, test, rep)]
    if missing:
        log(f"[record] {len(missing)} trial(s) still to record: " + ", ".join(missing[:12])
            + (" ..." if len(missing) > 12 else ""))
        log(f"[record] make them up (only the missing ones are driven): python3 real_trials/run_real.py "
            f"--surface {manifest['surface']} record")
    if renders is None:
        log(f"[record] trial videos were not rendered (no rover needed for that): python3 "
            f"real_trials/trial_video.py {D.display_path(session_dir)}")
    if view is not None:
        view.status(f"dataset {manifest['status']}: {manifest['trials_recorded']}/{manifest['trials_planned']} "
                    f"trials - see README.md")
        import cv2
        cv2.imwrite(str(session_dir / "final_view.png"), view.compose())   # with the final status
        view.stop_recording()


if __name__ == "__main__":
    raise SystemExit(main())
