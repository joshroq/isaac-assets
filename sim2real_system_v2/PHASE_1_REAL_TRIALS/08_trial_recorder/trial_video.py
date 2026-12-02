#!/usr/bin/env python3
"""Annotated per-trial videos, trial cards and per-test path images, from stored data.

Everything here is rendered from what record_battery.py stored, so it can be re-run any
time without the rover (e.g. after re-aligning a trial, or to change the look):

  rep<N>_annotated.mp4  the raw overhead video with the rover's path drawn as it drives
                        (grid, start station, commanded path, earlier repeats dim), and
                        beside it the top-down path and the command-vs-measured speed and
                        yaw-rate plots growing with a time cursor; the last 2.5 s hold on
                        the extracted features. Real time, 30 fps, 1840 x 720.
  rep<N>_card.png       one-image summary of the trial (trial_view.trial_card)
  paths.png             every repeat of a test (trial_view.paths_image)

The overlay is drawn with the homography the trial was RECORDED with (the dataset's
rig snapshot), so it stays correct if the camera or grid is recalibrated later. Trials
without a raw video (the fake-rover test) are drawn on the virtual overhead camera.

    python3 real_trials/trial_video.py real_runs/<session>                 # missing ones
    python3 real_trials/trial_video.py real_runs/<session> --force         # everything
    python3 real_trials/trial_video.py real_runs/<session> --set fit --test T2_spin --rep 1
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/real_trials/trial_video.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import json
import queue
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import dataset as D                     # noqa: E402  (puts loop/, viz/, capture/ on the path)
import trial_view as V                  # noqa: E402
from stream import brighten_for_display  # noqa: E402
from dashboard import Track, topdown, _txt, _fit     # noqa: E402

FPS = 30.0
CAMERA_SIZE = (1280, 720)
SIDE_W = 560
TOPDOWN_H = 400
HOLD_S = 2.5


# ───────────────────────────── inputs of one trial ─────────────────────────────
# Everything needed to draw one trial: record, homography, grid, steps, tracks,
# frame times, station, earlier repeats, features. Returns a dict.
def load_trial(session_dir, set_name, test, rep, steps=None):
    session_dir = Path(session_dir)
    files = D.trial_files(session_dir, set_name, test, rep)
    record = json.loads(files["meta"].read_text())
    snapshot_name = record.get("rig", "rig")
    H_m2img, synthetic_camera = D.recorded_homography(session_dir, snapshot_name)
    grid_dims = D.recorded_grid_dims(session_dir, snapshot_name)
    if H_m2img is None:
        H_m2img, synthetic_camera = V.synthetic_homography(grid_dims), True
    if steps is None:
        steps = D.load_steps(session_dir / snapshot_name / "sequences" / f"{test}.yaml")
    offset_s = float(record.get("onset_offset_s", 0.0))
    raw_track = D.load_track(files["raw"])
    if len(raw_track):
        raw_track[:, 0] -= offset_s                 # same clock as rep<N>.csv and the frames
    station_pose = (record.get("start") or {}).get("camera_pose")
    earlier_paths = [D.load_track(D.trial_files(session_dir, set_name, test, earlier_rep)["csv"])
                     for earlier_rep in D.recorded_reps(session_dir, set_name, test) if earlier_rep < rep]
    features_path = files["features"]
    trial_features = (json.loads(features_path.read_text())["features"] if features_path.exists()
                      else D.write_trial_features(session_dir, set_name, test, rep, steps))
    summary_path = files["dir"] / "features.json"
    summary = json.loads(summary_path.read_text())["features"] if summary_path.exists() else {}
    return {"files": files, "record": record, "H": H_m2img, "synthetic": synthetic_camera,
            "grid_dims": grid_dims, "steps": steps, "track": D.load_track(files["csv"]),
            "raw": raw_track if len(raw_track) else D.load_track(files["csv"]),
            "frame_times": D.load_times(files["frames"]),
            "station": tuple(station_pose) if station_pose else None,
            "earlier": [path for path in earlier_paths if len(path)],
            "features": trial_features, "summary": summary,
            "title": f"{test}  rep {rep}  ({set_name})"}


# Workspace fence ((x0, x1), (y0, y1)) from the snapshot's loop_config, or None.
def recorded_workspace(session_dir, snapshot_name="rig"):
    import yaml
    config_path = Path(session_dir) / snapshot_name / "loop_config.yaml"
    if not config_path.exists():
        return None
    workspace = (yaml.safe_load(config_path.read_text()) or {}).get("workspace")
    return (tuple(workspace["x"]), tuple(workspace["y"])) if workspace else None


# Reads the raw overhead video in order, returning for any time the newest frame
# captured at or before it (frames are stamped by rep<N>_frames.csv).
class FrameSource:
    def __init__(self, video_path, frame_times, H_m2img, grid_dims, synthetic):
        self.frame_times = np.asarray(frame_times, float)
        self.capture = None
        self.background = None
        if not synthetic and Path(video_path).exists() and len(self.frame_times):
            self.capture = cv2.VideoCapture(str(video_path))
            if not self.capture.isOpened():
                self.capture = None
        if self.capture is None:
            self.background = V.synthetic_frame(H_m2img, grid_dims, CAMERA_SIZE)
        self.next_index = 0
        self.current = None

    # Time span covered by the frames (None for the virtual camera).
    def span(self):
        if self.capture is None or not len(self.frame_times):
            return None
        return float(self.frame_times[0]), float(self.frame_times[-1])

    # Newest frame with a stamp <= t (decoding forward only).
    def frame_at(self, t):
        if self.capture is None:
            return self.background.copy()
        while self.next_index < len(self.frame_times) and self.frame_times[self.next_index] <= t:
            ok, frame = self.capture.read()
            if not ok:
                self.next_index = len(self.frame_times)
                break
            self.current = frame
            self.next_index += 1
        if self.current is None:                           # before the first stamp
            ok, frame = self.capture.read()
            if ok:
                self.current = frame
                self.next_index = 1
        return brighten_for_display(self.current.copy()) if self.current is not None else self.background_or_black()

    # A black frame when the video cannot be read at all.
    def background_or_black(self):
        return np.zeros((CAMERA_SIZE[1], CAMERA_SIZE[0], 3), np.uint8)

    # Last frame of the video (or the virtual camera background).
    def last_frame(self):
        if self.capture is None:
            return self.background.copy()
        self.frame_at(float("inf"))
        return self.current.copy() if self.current is not None else self.background_or_black()

    def release(self):
        if self.capture is not None:
            self.capture.release()


# ───────────────────────────── one video frame ─────────────────────────────
# Camera half of a video frame at time t: the frame with grid (virtual camera only;
# the raw video shows the real tape), paths so far, station, rover outline, and a HUD
# with the time, the command being executed and its step.
def camera_frame(trial, frame, t):
    raw = trial["raw"]
    shown = raw[raw[:, 0] <= t] if len(raw) else raw
    rover_pose = tuple(shown[-1, 1:4]) if len(shown) else None
    start_pose = tuple(trial["track"][0, 1:4]) if len(trial["track"]) else trial["station"]
    commanded = V.commanded_path(trial["steps"], start_pose) if start_pose is not None else None
    image = V.camera_with_paths(frame, trial["H"], shown, trial["earlier"], commanded, trial["station"],
                                rover_pose)
    if image.shape[1] != CAMERA_SIZE[0] or image.shape[0] != CAMERA_SIZE[1]:
        image = _fit(image, *CAMERA_SIZE)
    linear, angular, step_index = V.command_at(trial["steps"], t)
    step_text = f"step {step_index + 1}/{len(trial['steps'])}" if step_index is not None else \
        ("before start" if t < 0 else "after the sequence")
    _txt(image, trial["title"], (14, 34), (0, 220, 255), 0.9, 2)
    _txt(image, f"t = {t:+5.2f} s   cmd v = {linear:+.2f} m/s  w = {angular:+.2f} rad/s   {step_text}",
         (14, 66), (255, 255, 255), 0.65, 2)
    _txt(image, "green = path   grey = commanded (ideal)   dim = earlier repeats   orange = start station",
         (14, CAMERA_SIZE[1] - 14), (220, 220, 220), 0.5)
    return image


# Side half of a video frame: top-down path so far, then the response plot up to t
# (or, while holding at the end, the feature table).
def side_panel(trial, t, show_features=False, workspace=None):
    panel = np.full((CAMERA_SIZE[1], SIDE_W, 3), 32, np.uint8)
    raw = trial["raw"]
    shown = raw[raw[:, 0] <= t] if len(raw) else raw
    start_pose = tuple(trial["track"][0, 1:4]) if len(trial["track"]) else trial["station"]
    commanded = V.commanded_path(trial["steps"], start_pose) if start_pose is not None else None
    tracks = V.trial_tracks(shown, trial["earlier"], commanded)
    panel[:TOPDOWN_H] = topdown((SIDE_W, TOPDOWN_H), tracks, trial["grid_dims"], "top-down (grid metres)",
                                (), workspace)
    lower_size = (SIDE_W, CAMERA_SIZE[1] - TOPDOWN_H)
    if show_features:
        panel[TOPDOWN_H:] = V.feature_panel(lower_size, "extracted features", trial["features"],
                                            trial["summary"])
    else:
        track = trial["track"]
        panel[TOPDOWN_H:] = V.response_panel(lower_size, trial["steps"], track[track[:, 0] <= t] if len(track)
                                             else track, cursor_t=t)
    return panel


# ───────────────────────────── renderers ─────────────────────────────
# rep<N>_annotated.mp4 (see module docstring). wait() is called between frames so a
# background render can be paused while the rover drives. Returns the output path.
def render_video(trial, out_path, workspace=None, wait=None):
    files = trial["files"]
    source = FrameSource(files["video"], trial["frame_times"], trial["H"], trial["grid_dims"],
                         trial["synthetic"])
    sequence_s = sum(float(step["duration"]) for step in trial["steps"])
    span = source.span()
    if span is None:
        raw_times = trial["raw"][:, 0] if len(trial["raw"]) else np.array([0.0, sequence_s])
        span = (min(float(raw_times[0]), 0.0), max(float(raw_times[-1]), sequence_s))
    out_size = (CAMERA_SIZE[0] + SIDE_W, CAMERA_SIZE[1])
    temporary_path = Path(out_path).with_suffix(".part.mp4")
    writer = cv2.VideoWriter(str(temporary_path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, out_size)
    try:
        for t in np.arange(span[0], span[1] + 1e-9, 1.0 / FPS):
            if wait is not None:
                wait()
            frame = source.frame_at(t)
            writer.write(np.hstack([camera_frame(trial, frame, t), side_panel(trial, t, False, workspace)]))
        final_frame = np.hstack([camera_frame(trial, source.last_frame(), span[1]),
                                 side_panel(trial, span[1], True, workspace)])
        for _ in range(int(HOLD_S * FPS)):
            writer.write(final_frame)
    finally:
        writer.release()
        source.release()
    temporary_path.replace(out_path)
    return out_path


# rep<N>_card.png (trial_view.trial_card on the last video frame).
def render_card(trial, out_path, workspace=None):
    source = FrameSource(trial["files"]["video"], trial["frame_times"], trial["H"], trial["grid_dims"],
                         trial["synthetic"])
    try:
        frame = source.last_frame()
    finally:
        source.release()
    record = trial["record"]
    gate = record.get("start") or {}
    lines = [f"battery {record.get('battery_v', float('nan')):.2f} V   alignment {record.get('alignment')} "
             f"{record.get('onset_offset_s', 0):+.2f} s",
             f"start gate: {gate.get('method', '-')}" + (f", camera error {100 * gate['camera_err_m']:.1f} cm"
                                                         if gate.get("camera_err_m") is not None else "")]
    card = V.trial_card(trial["title"], frame, trial["H"], trial["grid_dims"], trial["steps"], trial["track"],
                        trial["earlier"], trial["station"], trial["features"], trial["summary"], lines,
                        workspace)
    cv2.imwrite(str(out_path), card)
    return out_path


# paths.png of one test of one set: every repeat on the first trial's camera frame.
def render_paths(session_dir, set_name, test, steps=None):
    session_dir = Path(session_dir)
    reps = D.recorded_reps(session_dir, set_name, test)
    if not reps:
        return None
    first_trial = load_trial(session_dir, set_name, test, reps[0], steps)
    source = FrameSource(first_trial["files"]["video"], first_trial["frame_times"], first_trial["H"],
                         first_trial["grid_dims"], first_trial["synthetic"])
    try:
        frame = source.frame_at(-1e9) if source.span() else source.last_frame()
    finally:
        source.release()
    tracks_by_rep = {rep: D.load_track(D.trial_files(session_dir, set_name, test, rep)["csv"]) for rep in reps}
    workspace = recorded_workspace(session_dir, first_trial["record"].get("rig", "rig"))
    image = V.paths_image(f"{test} ({set_name}): {len(reps)} repeats", frame, first_trial["H"],
                          first_trial["grid_dims"], first_trial["steps"], tracks_by_rep,
                          first_trial["station"], workspace)
    out_path = session_dir / set_name / test / "paths.png"
    cv2.imwrite(str(out_path), image)
    return out_path


# Card + annotated video of one trial (skips existing outputs unless force).
def render_trial(session_dir, set_name, test, rep, steps=None, force=False, wait=None, video=True):
    trial = load_trial(session_dir, set_name, test, rep, steps)
    workspace = recorded_workspace(session_dir, trial["record"].get("rig", "rig"))
    outputs = []
    if force or not trial["files"]["card"].exists():
        outputs.append(render_card(trial, trial["files"]["card"], workspace))
    if video and (force or not trial["files"]["annotated"].exists()):
        outputs.append(render_video(trial, trial["files"]["annotated"], workspace, wait))
    return outputs


# ───────────────────────────── background rendering ─────────────────────────────
# Renders trial videos on a worker thread while the recorder carries on. pause() /
# resume() bracket each driven sequence so rendering never competes with the camera
# tracker while a trial is being measured; drain() waits for the queue to empty.
class RenderWorker:
    def __init__(self, log=print):
        self.log = log
        self.jobs = queue.Queue()
        self.allowed = threading.Event()
        self.allowed.set()
        self.pending = 0
        self.failures = []
        self._lock = threading.Lock()
        self.thread = threading.Thread(target=self._run, name="trial-render", daemon=True)
        self.thread.start()

    # Queue one rendering job: a function and its arguments (it receives wait=...).
    def submit(self, label, function, *args, **kwargs):
        with self._lock:
            self.pending += 1
        self.jobs.put((label, function, args, kwargs))

    def pause(self):
        self.allowed.clear()

    def resume(self):
        self.allowed.set()

    # Worker body: run each job (errors are logged, not raised).
    def _run(self):
        while True:
            label, function, args, kwargs = self.jobs.get()
            try:
                self.allowed.wait()
                started = time.time()
                function(*args, wait=self.allowed.wait, **kwargs)
                self.log(f"[render] {label} done in {time.time() - started:.0f} s")
            except Exception as exc:
                self.failures.append((label, str(exc)))
                self.log(f"[render] {label} FAILED: {exc}")
            finally:
                with self._lock:
                    self.pending -= 1

    # Block until every queued job finished (progress(n_left) called about once a second).
    def drain(self, progress=None, timeout=3600.0):
        self.resume()
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                pending = self.pending
            if pending <= 0:
                return True
            if progress is not None:
                progress(pending)
            time.sleep(1.0)
        return False


# Command line: (re-)render cards, videos and path images of a dataset.
def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("session", help="dataset folder (real_runs/<session>)")
    parser.add_argument("--set", dest="set_name", help="only this set (fit | holdout)")
    parser.add_argument("--test", help="only this test")
    parser.add_argument("--rep", type=int, help="only this repeat")
    parser.add_argument("--force", action="store_true", help="re-render existing outputs too")
    parser.add_argument("--no-video", action="store_true", help="cards + path images only")
    args = parser.parse_args()
    session_dir = D.find_session(args.session)
    manifest = D.load_manifest(session_dir)
    for set_name in [args.set_name] if args.set_name else manifest["sets"]:
        for test in [args.test] if args.test else manifest["tests"]:
            for rep in D.recorded_reps(session_dir, set_name, test):
                if args.rep and rep != args.rep:
                    continue
                started = time.time()
                outputs = render_trial(session_dir, set_name, test, rep, force=args.force,
                                       video=not args.no_video)
                if outputs:
                    print(f"{set_name}/{test}/rep{rep}: {', '.join(Path(o).name for o in outputs)} "
                          f"({time.time() - started:.1f} s)")
            paths_path = render_paths(session_dir, set_name, test)
            if paths_path:
                print(f"{set_name}/{test}: {paths_path.name}")
    plan = {test: D.load_steps(session_dir / "rig" / "sequences" / f"{test}.yaml") for test in manifest["tests"]}
    D.write_readme(session_dir, manifest, plan, manifest.get("scoring", {}))   # links to the new files
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
