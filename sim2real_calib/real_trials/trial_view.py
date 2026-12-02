#!/usr/bin/env python3
"""OpenCV views of the REAL rover trials: no simulator, no optimiser, no parameters.

One persistent window for a recording session (TrialView), drawn by the GUI thread of
viz/dashboard.Dashboard (so it stays responsive while the rover homes or drives and is
recorded to session_video.mp4 in real time):

    +-------------------------------------------------------------------------------+
    | title | status                              trial 7/72  battery 11.6 V  02:31 |
    +----------------------------------------------+--------------------------------+
    | live overhead camera: grid, sticker tracking,| top-down (grid metres): this   |
    | the start station, this trial's path being   | trial's path, earlier repeats  |
    | drawn, earlier repeats of the test (dim)     | of the test, commanded path    |
    +----------------------+-----------------------+---------+----------------------+
    | features of the last | commanded vs measured speed and | progress: set x test |
    | trial + mean/sigma   | yaw rate over the trial         | x repeat; log ticker |
    +----------------------+---------------------------------+----------------------+

The same drawing functions make the stored images: trial_card() (one trial: camera with
its path, top-down, features, response plot) and paths_image() (all repeats of a test).
trial_video.py uses them for the annotated per-trial videos.

Keys: q / Esc or closing the window interrupts the recording (the recorder stops the
rover). Without a display the window is still composed into live.jpg every second.
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

SC = Path(__file__).resolve().parents[1]
for sub in ("viz", "calib", "loop", "optimize"):
    if str(SC / sub) not in sys.path:
        sys.path.insert(0, str(SC / sub))

from dashboard import Dashboard, Track, topdown, _txt, _fit, _ascii      # noqa: E402
from metric_overlay import draw_metric_grid, draw_axes_and_labels    # noqa: E402

import dataset as D                                                   # noqa: E402

W, H = 1600, 900
BANNER = 46
TOP_H = 576
CAM_W = W - TOP_H
BOTTOM_Y = BANNER + TOP_H
BOTTOM_H = H - BOTTOM_Y
FEATURES_W, PLOT_W = 540, 520
PROGRESS_W = W - FEATURES_W - PLOT_W

LIVE = (60, 220, 60)            # this trial
EARLIER = (40, 120, 40)         # earlier repeats of the same test
COMMANDED = (150, 150, 150)     # ideal path / commanded values
STATION = (0, 200, 255)
ANGULAR = (0, 165, 255)
STATUS_COLOURS = {"ok": (60, 200, 60), "fail": (60, 60, 230), "run": (0, 220, 255),
                  "skip": (90, 90, 90), "todo": (55, 55, 55)}


# ───────────────────────────── geometry helpers ─────────────────────────────
# Ideal (no-slip, no-lag) path of a command sequence from a start pose: unicycle
# integration of each step's (linear, angular) for its duration -> (t, x, y, yaw) rows.
def commanded_path(steps, start_pose, dt=0.05):
    x, y, yaw = start_pose
    rows, t = [(0.0, x, y, yaw)], 0.0
    for step in steps:
        linear, angular, duration = float(step["linear"]), float(step["angular"]), float(step["duration"])
        for _ in range(max(1, int(round(duration / dt)))):
            x += linear * math.cos(yaw) * dt
            y += linear * math.sin(yaw) * dt
            yaw += angular * dt
            t += dt
            rows.append((t, x, y, yaw))
    return np.array(rows)


# Commanded (linear, angular) at time t of a sequence (zeros outside it).
def command_at(steps, t):
    step_start = 0.0
    for index, step in enumerate(steps):
        if step_start <= t < step_start + float(step["duration"]):
            return float(step["linear"]), float(step["angular"]), index
        step_start += float(step["duration"])
    return 0.0, 0.0, None


# Signed forward speed and yaw rate of a track (t, x, y, yaw rows), lightly smoothed
# over `window` samples so the camera's pixel jitter does not swamp the plot.
def track_rates(rows, window=5):
    rows = np.asarray(rows, float)
    if len(rows) < 4:
        return np.zeros(0), np.zeros(0), np.zeros(0)
    t, x, y = rows[:, 0], rows[:, 1], rows[:, 2]
    yaw = np.unwrap(rows[:, 3])
    dt = np.gradient(t)
    dt[dt <= 0] = 1e-3
    forward = (np.cos(yaw) * np.gradient(x) + np.sin(yaw) * np.gradient(y)) / dt
    yaw_rate = np.gradient(yaw) / dt
    if window > 1 and len(t) > window:
        kernel = np.ones(window) / window
        forward = np.convolve(forward, kernel, mode="same")
        yaw_rate = np.convolve(yaw_rate, kernel, mode="same")
    return t, forward, yaw_rate


# Metres -> pixel points through a homography.
def to_pixels(H_m2img, points_m):
    points_m = np.asarray(points_m, float).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(points_m, np.asarray(H_m2img, float)).reshape(-1, 2)


# Virtual overhead camera for runs without one (the fake-rover test): a straight-down
# metres -> pixels mapping that fits the grid plus a margin into `size`, +Y up.
def synthetic_homography(grid_dims=(1.0, 1.0), size=(1280, 720), margin_m=0.45):
    width_px, height_px = size
    grid_w, grid_h = grid_dims
    scale = min(width_px / (grid_w + 2 * margin_m), height_px / (grid_h + 2 * margin_m))
    offset_x = width_px / 2 - scale * grid_w / 2
    offset_y = height_px / 2 + scale * grid_h / 2
    return np.array([[scale, 0, offset_x], [0, -scale, offset_y], [0, 0, 1]], float)


# Background frame of the virtual camera: floor colour, metric grid and axes.
def synthetic_frame(H_m2img, grid_dims=(1.0, 1.0), size=(1280, 720)):
    frame = np.full((size[1], size[0], 3), (70, 80, 88), np.uint8)
    draw_metric_grid(frame, H_m2img, grid_dims)
    draw_axes_and_labels(frame, H_m2img, grid_dims)
    _txt(frame, "virtual overhead camera (no real camera in this run)", (12, 24), (200, 200, 200), 0.55)
    return frame


# Rover outline (~0.26 x 0.22 m) with a heading arrow at a pose, on a camera image.
def draw_rover(image, H_m2img, pose, colour=(255, 255, 255), thickness=2):
    x, y, yaw = pose
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    corners = np.array([[.13, .11], [.13, -.11], [-.13, -.11], [-.13, .11]]) @ rotation.T + [x, y]
    corners_px = to_pixels(H_m2img, corners)
    cv2.polylines(image, [np.int32(corners_px)], True, colour, thickness, cv2.LINE_AA)
    centre_px, nose_px = to_pixels(H_m2img, [[x, y], [x + .16 * math.cos(yaw), y + .16 * math.sin(yaw)]])
    cv2.arrowedLine(image, tuple(np.int32(centre_px)), tuple(np.int32(nose_px)), colour, thickness,
                    cv2.LINE_AA, tipLength=0.3)


# Start-station marker (circle + heading tick) on a camera image.
def draw_station(image, H_m2img, pose, label="start"):
    x, y, yaw = pose
    centre_px, nose_px = to_pixels(H_m2img, [[x, y], [x + .1 * math.cos(yaw), y + .1 * math.sin(yaw)]])
    cv2.circle(image, tuple(np.int32(centre_px)), 9, STATION, 2, cv2.LINE_AA)
    cv2.line(image, tuple(np.int32(centre_px)), tuple(np.int32(nose_px)), STATION, 2, cv2.LINE_AA)
    _txt(image, label, tuple(np.int32(centre_px) + [12, -10]), STATION, 0.5)


# Draw (points in metres, BGR colour, thickness) paths on a camera image.
def draw_paths(image, H_m2img, paths):
    for points_m, colour, thickness in paths:
        points_m = np.asarray(points_m, float)
        if points_m.ndim == 2 and points_m.shape[1] == 4:
            points_m = points_m[:, 1:3]
        if len(points_m) >= 2:
            cv2.polylines(image, [np.int32(to_pixels(H_m2img, points_m[:, :2]))], False, colour,
                          thickness, cv2.LINE_AA)


# ───────────────────────────── panels ─────────────────────────────
# Feature table: per feature its value in this trial and the test's mean +/- sigma over
# the repeats so far (n). * marks the features the offline fit scores. When the list is
# long (the R tests have a v_k / w_k pair per step) it uses two compact columns: names
# shortened, no units, no n (all of it is in features.json).
def feature_panel(size, title, trial_features, summary=None, scored=()):
    width_px, height_px = size
    image = np.full((height_px, width_px, 3), 22, np.uint8)
    _txt(image, title, (8, 18), (0, 220, 255), 0.47)
    names = sorted(set(trial_features) | set(summary or {}), key=D.feature_sort_key)
    if not names:
        _txt(image, "features appear after the first trial", (8, 44), (150, 150, 150), 0.42)
        return image
    row_h = 15
    rows_per_column = max(1, (height_px - 70) // row_h + 1)     # rows from y=50, footer at the bottom
    compact = len(names) > rows_per_column
    column_count = 2 if compact else 1
    column_w = (width_px - 8) // column_count
    # column offsets (pixels) of the value and the mean +/- sigma inside one column
    value_x, stats_x = (int(column_w * 0.40), int(column_w * 0.64)) if compact else \
        (int(column_w * 0.36), int(column_w * 0.62))
    header_y = 34
    for column in range(column_count):
        column_x = 8 + column * column_w
        _txt(image, "feature", (column_x, header_y), (130, 130, 130), 0.36)
        _txt(image, "trial" if compact else "this trial", (column_x + value_x, header_y), (130, 130, 130), 0.36)
        _txt(image, "mean+/-sd" if compact else "mean +/- sigma (n)", (column_x + stats_x, header_y),
             (130, 130, 130), 0.36)
    for index, name in enumerate(names[:rows_per_column * column_count]):
        column, row = divmod(index, rows_per_column)
        column_x, row_y = 8 + column * column_w, 50 + row * row_h
        unit = D.feature_unit(name)
        value = trial_features.get(name)
        stats = (summary or {}).get(name)
        scored_feature = name in scored or bool(stats and stats.get("scored"))
        name_colour = (210, 230, 255) if scored_feature else (200, 200, 200)
        shown_name = (name[:12] if compact else name) + ("*" if scored_feature else "")
        _txt(image, shown_name, (column_x, row_y), name_colour, 0.36 if compact else 0.38)
        value_text = "-" if value is None else (f"{value:.3f}" if abs(value) < 100 else f"{value:.0f}")
        if not compact:
            if unit == "rad" and value is not None:
                value_text += f" ({math.degrees(value):.0f}d)"
            value_text += f" {unit}"
        _txt(image, value_text, (column_x + value_x, row_y), (255, 255, 255), 0.36 if compact else 0.38)
        if stats:
            stats_text = (f"{stats['mean']:.3f}+/-{stats['sigma']:.3f}" if compact else
                          f"{stats['mean']:.3f} +/- {stats['sigma']:.3f} ({stats['n']})")
            _txt(image, stats_text, (column_x + stats_x, row_y), (180, 220, 180), 0.34 if compact else 0.36)
    hidden = len(names) - rows_per_column * column_count
    footer = f"+{hidden} more in features.json" if hidden > 0 else ("units + n: features.json" if compact else "")
    if footer:
        _txt(image, footer, (8, height_px - 6), (150, 150, 150), 0.36)
    return image


# One small time plot: step boundaries, zero line, commanded values (grey steps),
# measured curve, optional time cursor. Returns nothing; draws into `image` at the
# rectangle (x, y, w, h).
def _time_plot(image, rect, t_end, steps, step_values, measured_t, measured_values, colour, label,
               unit, cursor_t=None):
    x0, y0, width_px, height_px = rect
    cv2.rectangle(image, (x0, y0), (x0 + width_px, y0 + height_px), (40, 40, 40), -1)
    values = list(step_values) + ([float(np.nanmin(measured_values)), float(np.nanmax(measured_values))]
                                  if len(measured_values) else []) + [0.0]
    low, high = min(values), max(values)
    padding = max(0.15 * (high - low), 0.05)
    low, high = low - padding, high + padding

    def px(t, v):
        return (int(x0 + width_px * max(0.0, min(1.0, t / max(t_end, 1e-6)))),
                int(y0 + height_px - height_px * (v - low) / (high - low)))

    zero_y = px(0, 0)[1]
    cv2.line(image, (x0, zero_y), (x0 + width_px, zero_y), (80, 80, 80), 1)
    step_start = 0.0
    previous_point = None
    for step, value in zip(steps, step_values):
        step_end = step_start + float(step["duration"])
        boundary_x = px(step_start, 0.0)[0]
        cv2.line(image, (boundary_x, y0), (boundary_x, y0 + height_px), (60, 60, 60), 1)
        start_point, end_point = px(step_start, value), px(step_end, value)
        if previous_point is not None:
            cv2.line(image, previous_point, start_point, COMMANDED, 1, cv2.LINE_AA)
        cv2.line(image, start_point, end_point, COMMANDED, 2, cv2.LINE_AA)
        previous_point, step_start = end_point, step_end
    if len(measured_t) >= 2:
        keep = (measured_t >= 0) & (measured_t <= t_end)
        if keep.sum() >= 2:
            points = np.array([px(t, v) for t, v in zip(measured_t[keep], measured_values[keep])], np.int32)
            cv2.polylines(image, [points], False, colour, 2, cv2.LINE_AA)
    if cursor_t is not None:
        cursor_x = px(cursor_t, 0)[0]
        cv2.line(image, (cursor_x, y0), (cursor_x, y0 + height_px), (255, 255, 255), 1)
    _txt(image, f"{label} [{unit}]", (x0 + 4, y0 + 14), colour, 0.4)
    _txt(image, f"{high:.2f}", (x0 + width_px - 42, y0 + 12), (130, 130, 130), 0.34)
    _txt(image, f"{low:.2f}", (x0 + width_px - 42, y0 + height_px - 4), (130, 130, 130), 0.34)


# Commanded vs measured forward speed and yaw rate over a trial (two stacked plots).
# rows = aligned track (t=0 at the sequence start); cursor_t = live time marker.
def response_panel(size, steps, rows=None, cursor_t=None, title="command vs measured"):
    width_px, height_px = size
    image = np.full((height_px, width_px, 3), 22, np.uint8)
    _txt(image, title, (8, 18), (0, 220, 255), 0.47)
    if not steps:
        return image
    t_end = sum(float(step["duration"]) for step in steps)
    measured_t, forward, yaw_rate = track_rates(rows if rows is not None else [])
    plot_h = (height_px - 52) // 2
    _time_plot(image, (40, 28, width_px - 50, plot_h), t_end, steps,
               [float(step["linear"]) for step in steps], measured_t, forward, LIVE, "forward speed", "m/s",
               cursor_t)
    _time_plot(image, (40, 34 + plot_h, width_px - 50, plot_h), t_end, steps,
               [float(step["angular"]) for step in steps], measured_t, yaw_rate, ANGULAR, "yaw rate",
               "rad/s", cursor_t)
    _txt(image, "0 s", (40, height_px - 6), (130, 130, 130), 0.34)
    _txt(image, f"{t_end:.0f} s", (width_px - 40, height_px - 6), (130, 130, 130), 0.34)
    _txt(image, "grey = commanded", (width_px // 2 - 60, height_px - 6), COMMANDED, 0.34)
    return image


# Progress grid (one row per test, one cell per repeat per set; colour = status) and
# the newest log lines below it.
def progress_panel(size, tests, sets, repeats, status, log_lines=()):
    width_px, height_px = size
    image = np.full((height_px, width_px, 3), 22, np.uint8)
    _txt(image, "trials", (8, 18), (0, 220, 255), 0.47)
    name_w = 120
    cell = max(8, min(16, (width_px - name_w - 10 * len(sets)) // max(1, len(sets) * repeats)))
    row_h = max(10, min(15, (height_px - 110) // max(1, len(tests))))
    set_x = {}
    cursor_x = 8 + name_w
    for set_name in sets:
        set_x[set_name] = cursor_x
        _txt(image, set_name, (cursor_x, 34), (170, 170, 170), 0.36)
        cursor_x += repeats * cell + 10
    for test_index, test in enumerate(tests):
        row_y = 40 + test_index * row_h
        _txt(image, test[:16], (8, row_y + row_h - 3), (200, 200, 200), 0.34)
        for set_name in sets:
            for rep in range(1, repeats + 1):
                cell_x = set_x[set_name] + (rep - 1) * cell
                colour = STATUS_COLOURS[status.get((set_name, test, rep), "todo")]
                cv2.rectangle(image, (cell_x, row_y + 2), (cell_x + cell - 3, row_y + row_h - 1), colour, -1)
    log_top = 40 + len(tests) * row_h + 8
    cv2.line(image, (4, log_top), (width_px - 4, log_top), (60, 60, 60), 1)
    visible_lines = max(0, (height_px - log_top - 6) // 16)
    for line_index, line in enumerate(list(log_lines)[-visible_lines:] if visible_lines else []):
        _txt(image, line[:78], (8, log_top + 15 + 16 * line_index), (200, 200, 200), 0.36)
    return image


# Camera image of a trial: the frame (or virtual camera), grid already drawn by the
# caller, earlier repeats (dim), the commanded path (grey), this path, station + rover.
def camera_with_paths(frame, H_m2img, this_path, earlier_paths=(), commanded=None, station=None,
                      rover_pose=None):
    image = frame.copy()
    draw_paths(image, H_m2img, [(path, EARLIER, 2) for path in earlier_paths])
    if commanded is not None:                  # brighter than on the dark top-down panels
        draw_paths(image, H_m2img, [(commanded, (235, 235, 235), 2)])
    draw_paths(image, H_m2img, [(this_path, LIVE, 3)])
    if station is not None:
        draw_station(image, H_m2img, station)
    if rover_pose is not None:
        draw_rover(image, H_m2img, rover_pose, LIVE)
    return image


# Top-down tracks for one trial: commanded path, earlier repeats, this path.
def trial_tracks(this_path, earlier_paths=(), commanded=None):
    tracks = []
    if commanded is not None and len(commanded):
        tracks.append(Track("commanded (ideal)", commanded, COMMANDED, 1))
    for index, path in enumerate(earlier_paths):
        tracks.append(Track("earlier repeats" if index == 0 else "", path, EARLIER, 1))
    if this_path is not None and len(this_path):
        tracks.append(Track("this trial", this_path, LIVE, 2))
    return tracks


# ───────────────────────────── stored images ─────────────────────────────
# One-image summary of a finished trial (rep<N>_card.png): camera with paths, top-down,
# feature table, response plot.
def trial_card(title, frame, H_m2img, grid_dims, steps, track, earlier_paths, station,
               trial_features, summary, lines=(), workspace=None):
    card = np.full((H - BANNER + 40, W, 3), 32, np.uint8)
    _txt(card, title, (12, 28), (0, 220, 255), 0.75, 2)
    start_pose = tuple(track[0, 1:4]) if len(track) else station
    commanded = commanded_path(steps, start_pose) if start_pose is not None else None
    camera_image = camera_with_paths(frame, H_m2img, track, earlier_paths, commanded, station,
                                     tuple(track[-1, 1:4]) if len(track) else None)
    card[40:40 + TOP_H, :CAM_W] = _fit(camera_image, CAM_W, TOP_H)
    card[40:40 + TOP_H, CAM_W:] = topdown((TOP_H, TOP_H), trial_tracks(track, earlier_paths, commanded),
                                          grid_dims, "top-down (grid metres)", list(lines)[:4], workspace)
    bottom_y = 40 + TOP_H
    card[bottom_y:, :FEATURES_W] = feature_panel((FEATURES_W, card.shape[0] - bottom_y),
                                                 "features (this trial | test so far)", trial_features, summary)
    card[bottom_y:, FEATURES_W:] = response_panel((W - FEATURES_W, card.shape[0] - bottom_y), steps, track)
    return card


# Every repeat of one test (paths.png): left = camera view with all paths, right =
# top-down with all paths, each repeat in its own shade.
def paths_image(title, frame, H_m2img, grid_dims, steps, tracks_by_rep, station=None, workspace=None):
    image = np.full((TOP_H + 40, W, 3), 32, np.uint8)
    _txt(image, title, (12, 28), (0, 220, 255), 0.75, 2)
    shades = [(60, 220, 60), (255, 200, 0), (200, 120, 255), (0, 200, 255), (255, 120, 120),
              (120, 255, 255), (180, 180, 60), (90, 160, 255)]
    camera_image = frame.copy()
    topdown_tracks = []
    first_start = None
    for index, (rep, track) in enumerate(sorted(tracks_by_rep.items())):
        if not len(track):
            continue
        colour = shades[index % len(shades)]
        draw_paths(camera_image, H_m2img, [(track, colour, 2)])
        topdown_tracks.append(Track(f"rep {rep}", track, colour, 2))
        first_start = first_start or tuple(track[0, 1:4])
    if first_start is not None:
        commanded = commanded_path(steps, first_start)
        draw_paths(camera_image, H_m2img, [(commanded, COMMANDED, 1)])
        topdown_tracks.insert(0, Track("commanded (ideal)", commanded, COMMANDED, 1))
    if station is not None:
        draw_station(camera_image, H_m2img, station)
    image[40:, :CAM_W] = _fit(camera_image, CAM_W, TOP_H)
    image[40:, CAM_W:] = topdown((TOP_H, TOP_H), topdown_tracks, grid_dims, "all repeats", (), workspace)
    return image


# ───────────────────────────── the live window ─────────────────────────────
# The recording session's window (see module docstring). Callers only set state:
# start_trial / update_live / finish_trial / mark / status / log.
class TrialView(Dashboard):
    # cam: CameraTrack (or the fake camera); H_m2img + grid_dims for drawing; plan =
    # {test: steps}; sets, repeats for the progress grid; scoring = {test: patterns}.
    def __init__(self, title, cam, H_m2img, grid_dims, plan, sets, repeats, scoring=None,
                 workspace=None, show=True, snapshot=None, record=None, synthetic_camera=False):
        self.cam = cam
        self.H_m2img = np.asarray(H_m2img, float)
        self.plan, self.sets, self.repeats = plan, list(sets), repeats
        self.scoring = scoring or {}
        self.synthetic_camera = synthetic_camera
        self.background = synthetic_frame(self.H_m2img, grid_dims) if synthetic_camera else None
        self.progress = {}
        self.trial_label = ""
        self.battery_v = None
        self.trial_number, self.trial_total = 0, len(sets) * len(plan) * repeats
        # current trial
        self.steps, self.station = [], None
        self.trail = []                         # live camera poses (t, x, y, yaw), desktop time
        self.sequence_start = None              # desktop time of the sequence start
        self.earlier_paths = []
        # last finished trial
        self.finished_title = "features"
        self.finished_features, self.finished_summary = {}, {}
        self.finished_steps, self.finished_track = [], None
        super().__init__(title, grid_dims=grid_dims, show=show, snapshot=snapshot,
                         workspace=workspace, record=record)

    # A new trial starts homing: reset the trail, remember the station and the earlier
    # repeats of this test (drawn dim).
    def start_trial(self, set_name, test, rep, steps, station=None, earlier_paths=()):
        with self._lock:
            self.trial_number += 1
            self.trial_label = f"{set_name} / {test} rep {rep}"
            self.steps, self.station = steps, station
            self.trail, self.sequence_start = [], None
            self.earlier_paths = [np.asarray(path) for path in earlier_paths]
            self.progress[(set_name, test, rep)] = "run"

    # Add the newest camera pose to the trail (called ~50 Hz by the recorder).
    def update_live(self, pose, elapsed=None):
        with self._lock:
            if elapsed is not None and self.sequence_start is None:
                self.sequence_start = time.time() - elapsed
            if pose is not None and (not self.trail or pose[0] != self.trail[-1][0]):
                self.trail.append(tuple(pose))
                if len(self.trail) > 4000:
                    self.trail = self.trail[-4000:]

    # Clear the trail when driving starts (homing moves are not part of the trial).
    def start_driving(self):
        with self._lock:
            self.trail = []

    # A trial ended: show its aligned track, features and the test's running summary.
    def finish_trial(self, set_name, test, rep, steps, track, trial_features, summary):
        with self._lock:
            self.progress[(set_name, test, rep)] = "ok"
            self.finished_title = f"features: {test} rep {rep} ({set_name})"
            self.finished_features, self.finished_summary = dict(trial_features), dict(summary)
            self.finished_steps, self.finished_track = steps, np.asarray(track)
            self.sequence_start = None

    # A trial recorded in an earlier run of a resumed session: counted and shown as done.
    def mark_recorded(self, set_name, test, rep):
        with self._lock:
            self.progress[(set_name, test, rep)] = "ok"
            self.trial_number += 1

    # Set one cell of the progress grid (ok | fail | skip | todo | run).
    def mark(self, set_name, test, rep, state):
        with self._lock:
            self.progress[(set_name, test, rep)] = state

    # Rover battery voltage shown in the banner.
    def set_battery(self, volts):
        with self._lock:
            self.battery_v = volts

    # Camera panel: live frame with grid and tracking (or the virtual camera), the
    # station, earlier repeats, the commanded path and this trial's path so far.
    def _camera_image(self, trail, steps, station, earlier_paths):
        frame = None
        if not self.synthetic_camera and hasattr(self.cam, "overlay"):
            frame = self.cam.overlay()
        if frame is None:
            frame = (self.background if self.background is not None
                     else synthetic_frame(self.H_m2img, self.grid_dims)).copy()
        H_m2img = getattr(self.cam, "H_m2img", None) if not self.synthetic_camera else None
        H_m2img = self.H_m2img if H_m2img is None else np.asarray(H_m2img, float)
        trail_xy = np.array([(p[1], p[2]) for p in trail]) if trail else np.zeros((0, 2))
        start_pose = tuple(trail[0][1:4]) if trail else station
        commanded = commanded_path(steps, start_pose) if steps and start_pose is not None else None
        live_pose = None
        if self.synthetic_camera and hasattr(self.cam, "pose"):
            latest_pose = self.cam.pose(1.0)
            live_pose = tuple(latest_pose[1:4]) if latest_pose else None
        return camera_with_paths(frame, H_m2img, trail_xy, earlier_paths, commanded, station, live_pose)

    # Draw one 1600 x 900 frame from the current state (runs on the GUI thread).
    def compose(self):
        with self._lock:
            status, status_time = self._status, self._status_t
            log_lines = list(self._log)
            trail, steps, station = list(self.trail), list(self.steps), self.station
            earlier_paths = list(self.earlier_paths)
            sequence_start = self.sequence_start
            label, battery_v = self.trial_label, self.battery_v
            trial_number = self.trial_number
            progress = dict(self.progress)
            finished = (self.finished_title, dict(self.finished_features), dict(self.finished_summary),
                        list(self.finished_steps), self.finished_track)
        image = np.full((H, W, 3), 32, np.uint8)
        # banner
        cv2.rectangle(image, (0, 0), (W, BANNER), (48, 48, 48), -1)
        _txt(image, self.title, (12, 30), (0, 220, 255), 0.75, 2)
        title_w = cv2.getTextSize(_ascii(self.title), cv2.FONT_HERSHEY_SIMPLEX, 0.75, 2)[0][0]
        _txt(image, status[:80], (32 + title_w, 30), (255, 255, 255), 0.62, 2)
        right_text = f"trial {trial_number}/{self.trial_total}"
        if battery_v is not None and battery_v == battery_v:
            right_text += f"   battery {battery_v:.2f} V"
        elapsed_s = time.time() - status_time
        right_text += f"   {int(elapsed_s // 60):02d}:{int(elapsed_s % 60):02d}"
        text_w = cv2.getTextSize(right_text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)[0][0]
        _txt(image, right_text, (W - text_w - 12, 30), (200, 200, 200), 0.55)
        # live camera
        try:
            camera_image = self._camera_image(trail, steps, station, earlier_paths)
        except Exception as exc:              # never let a drawing error kill the GUI
            camera_image = None
            log_lines = log_lines + [f"[view] camera panel: {exc}"]
        image[BANNER:BOTTOM_Y, :CAM_W] = _fit(camera_image, CAM_W, TOP_H)
        if label:
            _txt(image, label, (10, BOTTOM_Y - 12), (255, 255, 255), 0.6, 2)
        # top-down of this trial
        trail_rows = np.array(trail) if trail else np.zeros((0, 4))
        start_pose = tuple(trail_rows[0, 1:4]) if len(trail_rows) else station
        commanded = commanded_path(steps, start_pose) if steps and start_pose is not None else None
        tracks = trial_tracks(trail_rows, earlier_paths, commanded)
        image[BANNER:BOTTOM_Y, CAM_W:] = topdown((TOP_H, TOP_H), tracks, self.grid_dims,
                                                 label or "waiting for the first trial", (), self.workspace)
        cv2.line(image, (CAM_W, BANNER), (CAM_W, BOTTOM_Y), (90, 90, 90), 1)
        # bottom row: features | response plot | progress + log
        finished_title, finished_features, finished_summary, finished_steps, finished_track = finished
        image[BOTTOM_Y:, :FEATURES_W] = feature_panel((FEATURES_W, BOTTOM_H), finished_title,
                                                      finished_features, finished_summary)
        if sequence_start is not None and steps:          # driving now: live plot
            live_rows = trail_rows.copy()
            if len(live_rows):
                live_rows[:, 0] -= sequence_start
            plot = response_panel((PLOT_W, BOTTOM_H), steps, live_rows, time.time() - sequence_start,
                                  "live: command vs measured (camera lag not removed)")
        else:
            plot = response_panel((PLOT_W, BOTTOM_H), finished_steps, finished_track,
                                  title="last trial: command vs measured (aligned)")
        image[BOTTOM_Y:, FEATURES_W:FEATURES_W + PLOT_W] = plot
        image[BOTTOM_Y:, FEATURES_W + PLOT_W:] = progress_panel((PROGRESS_W, BOTTOM_H), list(self.plan),
                                                                self.sets, self.repeats, progress, log_lines)
        for x in (FEATURES_W, FEATURES_W + PLOT_W):
            cv2.line(image, (x, BOTTOM_Y), (x, H), (70, 70, 70), 1)
        return image
