#!/usr/bin/env python3
"""Kinematic descriptors of a (t, x, y, yaw) track, incl. the skid-steer turning-centre (ICR)
model - the quantities the physics calibration matches between the real and the sim rover.

The same function runs on the real rover's camera track and on the sim's odometry, so every
descriptor is computed identically on both sides. Each one is a physical property of how
the rover answers a velocity command:

  per command level (a step "group", both directions combined):
    k_vgain@G      forward speed achieved / commanded          (translation, arcs, crawl)
    k_vasym@G      forward-direction gain minus reverse gain
    k_veer@G       yaw rate while driving straight [rad/s]     (straight-line drift)
    k_wgain@G      yaw rate achieved / commanded               (rotation, arcs)
    k_wasym@G      gain for a positive minus a negative commanded yaw rate (rotation:
                   left - right; arcs: driven out - retraced)
    k_walk@G       centre speed during an in-place spin [m/s]  (scrub walk)
    k_slip@G       sideways speed in an arc, per unit yaw rate [m] (x of the ICR)
    k_delay@G      command step -> first 10 % of the steady response [s]
    k_rise@G       10 % -> 90 % of the steady response [s] (the smoothing widens it by
                   ~0.06 s - the same on the real and the sim side, so comparisons hold)
    k_stop@G       command -> 0 until stopped [s];  k_stopd@G distance [m] / angle [rad]
    k_lag@G        transition between two moving commands: time to half the change [s]
    k_ramplag@G    lag of a ramped command (best time shift, measured vs commanded) [s]
    k_pulse@G      distance / angle moved by a short pulse (incl. overrun) / commanded

  per test, the turning-centre model (Mandow et al. 2007, Martinez et al. 2005):
      w   = (V_R - V_L) / (y_L - y_R)
      v_x = (V_R * y_L - V_L * y_R) / (y_L - y_R)
      v_y = x_v * w
    with track speeds V_L,R = v_cmd -/+ w_cmd * B / 2 (B = physical track), fitted by least
    squares over every steady rotation / arc step:
    k_icr_yl, k_icr_yr   left / right tread ICR offsets [m] (ideal: +-B/2)
    k_icr_chi            (y_L - y_R) / B - how much wider than its track the rover turns
    k_icr_off            (y_L + y_R) / 2 - left/right asymmetry of the turning centre [m]
    k_icr_xv             longitudinal ICR offset (sideways slip) [m]
    k_icr_res            rms residual of the fit [rad/s]

Velocities come from a Savitzky-Golay derivative of the track resampled to 50 Hz (0.25 s
window): finite differences of 30 Hz camera poses amplify the ~1 mm tracking noise into
~35 mm/s of speed noise (measured 2026-12-01), the smoothed derivative does not.

Step labels (regime / group / direction, written by parallel/kinematic_battery.py) define
the groups; unlabelled sequences (the older T*/R* tests) are labelled from their commands.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

TRACK_M = 0.1746          # wheel-centre track of jetson_rover_v2.usd (y = +-0.0873)
RESAMPLE_HZ = 50.0
SMOOTH_S = 0.25           # Savitzky-Golay window
STEADY_TAIL = 0.4         # steady state = last 40 % of a step (as features.SS_TAIL)
MOVE_SPEED = 0.02         # m/s  - "moving" / "stopped" thresholds (as features.py)
MOVE_RATE = 0.10          # rad/s
MIN_STEADY_SAMPLES = 5
MOVING_REGIMES = ("translation", "rotation", "arc", "transition", "pulse", "crawl")


@dataclass
class Segment:
    """One command interval: a single step, or a whole ramped profile."""
    regime: str
    group: str | None
    direction: int
    start: float
    end: float
    linear: float               # commanded (the hold value for a ramp)
    angular: float
    from_rest: bool = True      # previous command was zero
    to_rest: bool = True        # next command is zero
    pieces: list = field(default_factory=list)   # (start, end, linear, angular) of ramp pieces


# ───────────────────────────── signals ─────────────────────────────
# Track -> uniform 50 Hz samples with smoothed pose and body-frame velocities.
# Returns dict t, x, y, yaw, vx (forward), vy (left), w (yaw rate), speed.
def smoothed_motion(t, x, y, yaw):
    from scipy.signal import savgol_filter
    t = np.asarray(t, float)
    order = np.argsort(t)
    t, x, y = t[order], np.asarray(x, float)[order], np.asarray(y, float)[order]
    yaw = np.unwrap(np.asarray(yaw, float)[order])
    keep = np.concatenate([[True], np.diff(t) > 1e-6])
    t, x, y, yaw = t[keep], x[keep], y[keep], yaw[keep]
    dt = 1.0 / RESAMPLE_HZ
    uniform_t = np.arange(t[0], t[-1] + 1e-9, dt)
    x_u, y_u, yaw_u = (np.interp(uniform_t, t, signal) for signal in (x, y, yaw))
    window = max(5, int(round(SMOOTH_S * RESAMPLE_HZ)) | 1)
    if len(uniform_t) <= window:
        window = max(3, (len(uniform_t) - 1) | 1)
    polyorder = min(2, window - 1)
    smooth = {name: savgol_filter(signal, window, polyorder) for name, signal in
              (("x", x_u), ("y", y_u), ("yaw", yaw_u))}
    rate = {name: savgol_filter(signal, window, polyorder, deriv=1, delta=dt) for name, signal in
            (("x", x_u), ("y", y_u), ("yaw", yaw_u))}
    heading = smooth["yaw"]
    forward = np.cos(heading) * rate["x"] + np.sin(heading) * rate["y"]
    left = -np.sin(heading) * rate["x"] + np.cos(heading) * rate["y"]
    return {"t": uniform_t, "x": smooth["x"], "y": smooth["y"], "yaw": heading, "vx": forward,
            "vy": left, "w": rate["yaw"], "speed": np.hypot(rate["x"], rate["y"])}


# ───────────────────────────── segments ─────────────────────────────
# Regime of an unlabelled step from its command (older sequences without labels).
def inferred_labels(entry):
    linear, angular = entry["linear"], entry["angular"]
    if abs(linear) < 1e-9 and abs(angular) < 1e-9:
        return "idle", None, None
    if abs(angular) < 1e-9:
        regime = "crawl" if abs(linear) < 0.09 else "translation"
        return regime, f"{'crawl' if regime == 'crawl' else 'tr'}{abs(linear):.2f}", int(np.sign(linear))
    if abs(linear) < 1e-9:
        return "rotation", f"rot{abs(angular):.2f}", int(np.sign(angular))
    curvature = angular / linear
    return "arc", f"arc{abs(linear):.2f}k{curvature:+.1f}", int(np.sign(linear))


# Command intervals of a sequence (aligned to track t = 0 + t_offset). Ramp pieces with
# the same group and direction merge into one segment; idle steps are not segments.
def segments_of(steps, t_offset=0.0):
    timeline, elapsed = [], t_offset
    for entry in steps:
        if "regime" in entry:
            regime, group, direction = entry["regime"], entry.get("group"), entry.get("direction", 1)
        else:
            regime, group, direction = inferred_labels(entry)
        timeline.append((regime, group, direction, elapsed, elapsed + entry["duration"],
                         entry["linear"], entry["angular"], bool(entry.get("ramp")), entry.get("phase")))
        elapsed += entry["duration"]
    segments = []
    for index, (regime, group, direction, start, end, linear, angular, is_ramp, phase) in enumerate(timeline):
        if regime == "idle":
            continue
        previous = timeline[index - 1] if index else None
        following = timeline[index + 1] if index + 1 < len(timeline) else None
        if regime == "ramp":
            current = segments[-1] if segments else None
            if current and current.regime == "ramp" and current.group == group and current.direction == direction \
                    and abs(current.end - start) < 1e-9:
                current.end = end
                current.pieces.append((start, end, linear, angular))
                if phase == "hold":
                    current.linear, current.angular = linear, angular
                continue
            segments.append(Segment(regime, group, direction, start, end, linear, angular,
                                    pieces=[(start, end, linear, angular)]))
            continue
        segments.append(Segment(regime, group, direction, start, end, linear, angular,
                                from_rest=previous is None or previous[0] == "idle",
                                to_rest=following is None or following[0] == "idle"))
    return segments


# ───────────────────────────── per-segment measurements ─────────────────────────────
# Median of a signal over [lo, hi) (nan with too few samples).
def window_median(motion, signal, lo, hi):
    mask = (motion["t"] >= lo) & (motion["t"] < hi)
    return float(np.median(motion[signal][mask])) if mask.sum() >= MIN_STEADY_SAMPLES else float("nan")


# Steady response of a segment: median vx, vy, w over its last STEADY_TAIL.
def steady_response(motion, segment):
    tail_start = segment.end - STEADY_TAIL * (segment.end - segment.start)
    return {signal: window_median(motion, signal, tail_start, segment.end) for signal in ("vx", "vy", "w")}


# The response signal that a segment is about: forward speed, or yaw rate for a
# pure rotation. Returns (signal name, commanded value).
def main_signal(segment):
    if abs(segment.linear) < 1e-9:
        return "w", segment.angular
    return "vx", segment.linear


# Delay and rise of a segment that starts from rest: times at which the main signal
# first reaches 10 % and 90 % of its steady value. Returns (delay, rise) or (nan, nan).
def delay_and_rise(motion, segment, steady_value):
    if not segment.from_rest or not np.isfinite(steady_value) or abs(steady_value) < 1e-3:
        return float("nan"), float("nan")
    signal, _ = main_signal(segment)
    mask = (motion["t"] >= segment.start) & (motion["t"] < segment.end)
    times, values = motion["t"][mask], motion[signal][mask] * np.sign(steady_value)
    level = abs(steady_value)
    reach_10 = np.nonzero(values >= 0.1 * level)[0]
    reach_90 = np.nonzero(values >= 0.9 * level)[0]
    if not len(reach_10) or not len(reach_90):
        return float("nan"), float("nan")
    delay = times[reach_10[0]] - segment.start
    return float(delay), float(max(times[reach_90[0]] - times[reach_10[0]], 0.0))


# Stop of a segment followed by rest: time from the command end until both speed and yaw
# rate are below the stopped thresholds, and the distance / angle travelled meanwhile.
def stop_response(motion, segment):
    if not segment.to_rest:
        return float("nan"), float("nan")
    mask = motion["t"] >= segment.end
    times = motion["t"][mask]
    if len(times) < MIN_STEADY_SAMPLES:
        return float("nan"), float("nan")
    stopped = (np.abs(motion["vx"][mask]) < MOVE_SPEED) & (np.abs(motion["w"][mask]) < MOVE_RATE)
    stop_index = int(np.argmax(stopped)) if stopped.any() else len(times) - 1
    if abs(segment.linear) < 1e-9:
        travelled = abs(motion["yaw"][mask][stop_index] - motion["yaw"][mask][0])
    else:
        travelled = float(np.hypot(motion["x"][mask][stop_index] - motion["x"][mask][0],
                                   motion["y"][mask][stop_index] - motion["y"][mask][0]))
    return float(times[stop_index] - segment.end), float(travelled)


# Transition between two moving commands: time for the main signal to cover half of the
# change from its value at the switch to its new steady value.
def transition_lag(motion, segment, steady_value):
    signal, _ = main_signal(segment)
    start_value = window_median(motion, signal, segment.start - 0.15, segment.start)
    if not (np.isfinite(start_value) and np.isfinite(steady_value)) or abs(steady_value - start_value) < 1e-3:
        return float("nan")
    mask = (motion["t"] >= segment.start) & (motion["t"] < segment.end)
    progress = (motion[signal][mask] - start_value) / (steady_value - start_value)
    reached = np.nonzero(progress >= 0.5)[0]
    return float(motion["t"][mask][reached[0]] - segment.start) if len(reached) else float("nan")


# Ramped command: the time shift (0-0.8 s) that best aligns the measured main signal with
# the commanded profile, and the gain during the hold.
def ramp_lag(motion, segment):
    signal = "w" if abs(segment.linear) < 1e-9 else "vx"
    command_t = np.concatenate([[piece[0], piece[1] - 1e-6] for piece in segment.pieces])
    command_v = np.concatenate([[piece[3] if signal == "w" else piece[2]] * 2 for piece in segment.pieces])
    mask = (motion["t"] >= segment.start) & (motion["t"] < segment.end + 0.8)
    times, measured = motion["t"][mask], motion[signal][mask]
    if len(times) < 10:
        return float("nan")
    errors = []
    for shift in np.arange(0.0, 0.81, 0.02):
        expected = np.interp(times - shift, command_t, command_v, left=0.0, right=0.0)
        errors.append((float(np.mean((measured - expected) ** 2)), shift))
    return float(min(errors)[1])


# Pulse: distance (translation) or angle (rotation) from the pulse start until the rover
# has stopped again, divided by what the command alone would give.
def pulse_ratio(motion, segment):
    _, travelled = stop_response(motion, segment)
    mask = (motion["t"] >= segment.start) & (motion["t"] <= segment.end)
    if mask.sum() < 2 or not np.isfinite(travelled):
        return float("nan")
    if abs(segment.linear) < 1e-9:
        during = abs(motion["yaw"][mask][-1] - motion["yaw"][mask][0])
        commanded = abs(segment.angular) * (segment.end - segment.start)
    else:
        during = float(np.hypot(motion["x"][mask][-1] - motion["x"][mask][0], motion["y"][mask][-1] - motion["y"][mask][0]))
        commanded = abs(segment.linear) * (segment.end - segment.start)
    return float((during + travelled) / commanded) if commanded > 0 else float("nan")


# ───────────────────────────── ICR model ─────────────────────────────
# Commanded track speeds (V_L, V_R) for a body command with the physical track.
def track_speeds(linear, angular, track=TRACK_M):
    return linear - angular * track / 2.0, linear + angular * track / 2.0


# Least-squares turning-centre fit over rows (V_L, V_R, vx, vy, w). Returns dict with
# y_l, y_r, x_v, chi, offset, residual (rms yaw-rate error), n - or None.
def fit_icr(rows, track=TRACK_M):
    rows = [row for row in rows if all(np.isfinite(row)) and abs(row[4]) > MOVE_RATE / 2]
    if len(rows) < 2:
        return None
    left_speed, right_speed, forward, sideways, yaw_rate = (np.array(column) for column in zip(*rows))
    # w * y_L - w * y_R = V_R - V_L   and   (vx - V_R) * y_L + (V_L - vx) * y_R = 0
    design = np.vstack([np.column_stack([yaw_rate, -yaw_rate]),
                        np.column_stack([forward - right_speed, left_speed - forward])])
    target = np.concatenate([right_speed - left_speed, np.zeros(len(rows))])
    (y_left, y_right), *_ = np.linalg.lstsq(design, target, rcond=None)
    if abs(y_left - y_right) < 1e-6:
        return None
    predicted_rate = (right_speed - left_speed) / (y_left - y_right)
    slip = float(np.sum(sideways * yaw_rate) / np.sum(yaw_rate ** 2))
    return {"y_l": float(y_left), "y_r": float(y_right), "x_v": slip,
            "chi": float((y_left - y_right) / track), "offset": float((y_left + y_right) / 2),
            "residual": float(np.sqrt(np.mean((predicted_rate - yaw_rate) ** 2))), "n": len(rows)}


# ───────────────────────────── descriptors ─────────────────────────────
# Mean over the directions of one group (nan-safe) and the + minus - difference.
def combine_directions(values_by_direction):
    finite = {direction: values for direction, values in values_by_direction.items()
              if values and np.isfinite(np.nanmean(values))}
    mean = float(np.nanmean([np.nanmean(values) for values in finite.values()])) if finite else float("nan")
    if +1 in finite and -1 in finite:
        return mean, float(np.nanmean(finite[+1]) - np.nanmean(finite[-1]))
    return mean, float("nan")


# Every kinematic descriptor of one track (module docstring). Returns {name: value} with
# finite values only.
def descriptors(t, x, y, yaw, steps, t_offset=0.0, track=TRACK_M):
    if len(t) < 10:
        return {}
    motion = smoothed_motion(t, x, y, yaw)
    collected = {}                               # (quantity, group) -> {direction: [values]}
    icr_rows = []

    # Append one value to the collection of a (quantity, group, direction).
    def add(quantity, group, direction, value):
        if value is not None and np.isfinite(value):
            collected.setdefault((quantity, group), {}).setdefault(direction, []).append(float(value))

    for segment in segments_of(steps, t_offset):
        group, direction = segment.group or segment.regime, segment.direction
        if segment.regime == "ramp":
            add("ramplag", group, direction, ramp_lag(motion, segment))
            continue
        if segment.regime not in MOVING_REGIMES:
            continue
        steady = steady_response(motion, segment)
        if segment.regime == "pulse":
            add("pulse", group, direction, pulse_ratio(motion, segment))
            continue
        if segment.regime == "transition":
            signal, _ = main_signal(segment)
            add("lag", group, 1, transition_lag(motion, segment, steady[signal]))
            continue
        if abs(segment.linear) > 1e-9:
            add("vgain", group, direction, steady["vx"] / segment.linear)
        if abs(segment.angular) > 1e-9:
            add("wgain", group, int(np.sign(segment.angular)), steady["w"] / segment.angular)
        if segment.regime in ("translation", "crawl") and abs(segment.angular) < 1e-9:
            add("veer", group, direction, steady["w"])
        if segment.regime == "rotation":
            add("walk", group, direction, math.hypot(steady["vx"], steady["vy"]))
        if segment.regime == "arc" and abs(steady["w"]) > MOVE_RATE / 2:
            add("slip", group, direction, steady["vy"] / steady["w"])
        signal, _ = main_signal(segment)
        delay, rise = delay_and_rise(motion, segment, steady[signal])
        add("delay", group, direction, delay)
        add("rise", group, direction, rise)
        stop_time, stop_amount = stop_response(motion, segment)
        add("stop", group, direction, stop_time)
        add("stopd", group, direction, stop_amount)
        if segment.regime in ("rotation", "arc") and abs(segment.angular) > 1e-9:
            left_speed, right_speed = track_speeds(segment.linear, segment.angular, track)
            icr_rows.append((left_speed, right_speed, steady["vx"], steady["vy"], steady["w"]))

    result = {}
    for (quantity, group), by_direction in collected.items():
        mean, difference = combine_directions(by_direction)
        if np.isfinite(mean):
            result[f"k_{quantity}@{group}"] = mean
        if quantity in ("vgain", "wgain") and np.isfinite(difference):
            result[f"k_{quantity[0]}asym@{group}"] = difference
    icr = fit_icr(icr_rows, track)
    if icr:
        result.update({"k_icr_yl": icr["y_l"], "k_icr_yr": icr["y_r"], "k_icr_chi": icr["chi"],
                       "k_icr_off": icr["offset"], "k_icr_xv": icr["x_v"], "k_icr_res": icr["residual"]})
    return result
