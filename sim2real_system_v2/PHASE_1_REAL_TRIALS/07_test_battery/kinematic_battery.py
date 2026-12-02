#!/usr/bin/env python3
"""Generate the KINEMATIC test battery: command sequences that sweep every movement the
rover can make, each step labelled with the kinematic quantity it measures.

Why a generator: the battery has to cover the whole command plane (forward/back speed x
turn rate, all four quadrants, up to the saturation edges) plus the transient behaviours
(steps from rest, stops, direct reversals, ramps, short pulses, crawl speeds), and every
sequence must stay inside the workspace. Writing ~300 steps by hand is error-prone, so
they are generated, footprint-checked and written as parallel/sequences/K*.yaml.

Naming: K<NN>_<kinematic movement>. Each step carries labels that optimize/kinematics.py
reads to build per-trial kinematic descriptors (identical on the real and the sim side):

    regime     translation | rotation | arc | transition | ramp | pulse | crawl
               (plus marker: the alignment spin every test opens with, see MARKER_RATE)
    group      descriptor key shared by the + and - direction of one command level,
               e.g. "tr0.30" (translation 0.30 m/s), "rot0.80", "arc0.26k1.0"
    direction  +1 / -1 (forward/left vs back/right) - gains average both, asymmetry
               is their difference
    ramp       true on the 0.1 s pieces of a ramped command (no per-step features)

Command-path facts the battery respects (not physics):
  * the real driver raises in-place turn rates 0 < |w| < 0.2 to 0.2 (ugv_driver.py), so
    pure rotations start at 0.2 rad/s;
  * every move is followed by its negation (out and back) so the rover ends near its
    start; idle gaps let each move start from rest and expose the stop.

    python3 parallel/kinematic_battery.py            # check + write the K*.yaml files
    python3 parallel/kinematic_battery.py --check    # footprint / timing report only
    python3 parallel/kinematic_battery.py --update-config loop/loop_config.yaml rig_profiles/*/loop_config.yaml
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/parallel/kinematic_battery.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import math
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
SEQUENCE_DIR = HERE / "sequences"
CONFIG = HERE.parent / "loop" / "loop_config.yaml"

IDLE_GAP_S = 0.8         # rest between moves: every move starts from rest, every stop is seen
LEAD_IN_S = 1.0          # stationary start (camera pre-roll, gyro bias)
GRID_CALIB = HERE.parent / "calib" / "grid_calib.json"
# Every path stays on the taped grid (2026-12-01: a test that left the 1 m grid drove the
# rover out of the camera view and two trials failed). The rover centre keeps this far
# inside the grid edges - its stickers sit up to 6.5 cm from the centre and the camera
# view ends just past the tape - and the homing pre-goal (run_in_m behind the start)
# must be on the grid too. The trial abort fence is the grid inset by FENCE_INSET_M.
GRID_MARGIN_M = 0.15
PRE_GOAL_MARGIN_M = 0.10
FENCE_INSET_M = 0.05
STOP_DECEL = 3.0         # m/s^2, real stopping deceleration (T5 coast ~6 mm from 0.2 m/s) for
                         # the stopping allowance after each move
RAMP_PIECE_S = 0.1       # ramped commands are sent as 0.1 s pieces (the smoother runs at 20 Hz)
# The command envelope = every value the rover's own software can send to /cmd_vel, from
# the fresh Waveshare source ugv_ws-ros2-humble-develop (command handling identical in the
# desktop ugv_ws and the rover overlay; where the desktop params differ - teb.yaml's 0.8
# rad/s rotation shim - the fresh default is used):
MAX_LINEAR = 1.0         # ugv_tools/keyboard_ctrl.py linear_speed_limit (joy_ctrl 0.5, Nav2 0.26)
MAX_ANGULAR = 1.8        # ugv_nav/param/*.yaml rotate_to_heading_angular_vel (keyboard / joy 1.0)
MAX_ARC = (1.0, 1.0)     # keyboard_ctrl arc keys at both limits (joy_ctrl: 0.5 m/s with 1.0 rad/s)
MIN_SPIN = 0.05          # ugv_nav/param/*_teb.yaml spin min_rotational_vel; ugv_driver.py raises
                         #   in-place |w| < 0.2 to 0.2 (applied on both rovers)
SMOOTHER_ACCEL = (2.5, 3.2)   # ugv_nav/param velocity_smoother max_accel [m/s^2, rad/s^2]
GENTLE_ACCEL = (0.4, 1.0)     # the smoother limits used on this project's Nav2 runs (params/teb.yaml)
# Alignment marker: the recorder times a trial by matching the first motion seen by the
# camera to the first commanded move (build_targets.aligned_offset), so the first move
# must move the rover on every surface - a crawl (K09) or a 0.25 s pulse (K08) may not.
# Every test therefore opens with this in-place spin out and back; regime "marker" is
# skipped by the kinematic descriptors.
MARKER_RATE = 0.8        # rad/s (spins reliably on carpet, concrete and foam)
MARKER_S = 0.6


# ───────────────────────────── step builders ─────────────────────────────
# One labelled command step.
def step(linear, angular, duration, regime="idle", group=None, direction=None, **extra):
    entry = {"linear": round(float(linear), 4), "angular": round(float(angular), 4),
             "duration": round(float(duration), 3), "regime": regime}
    if group is not None:
        entry["group"] = group
    if direction is not None:
        entry["direction"] = int(direction)
    entry.update(extra)
    return entry


# Lead-in rest, then the alignment marker (see MARKER_RATE) and a rest before the test.
def opening():
    return [step(0, 0, LEAD_IN_S),
            step(0, MARKER_RATE, MARKER_S, "marker", "marker", +1), step(0, 0, 0.5),
            step(0, -MARKER_RATE, MARKER_S, "marker", "marker", -1), step(0, 0, IDLE_GAP_S)]


# A move, then the idle gap.
def move_then_rest(linear, angular, duration, regime, group, direction, rest_s=IDLE_GAP_S):
    return [step(linear, angular, duration, regime, group, direction), step(0, 0, rest_s)]


# A move and its exact negation (out and back), each followed by a rest.
def out_and_back(linear, angular, duration, regime, group, rest_s=IDLE_GAP_S):
    return (move_then_rest(linear, angular, duration, regime, group, +1, rest_s)
            + move_then_rest(-linear, -angular, duration, regime, group, -1, rest_s))


# A command ramped up from rest to (linear, angular) at the given accelerations, held,
# and ramped back down - sent as RAMP_PIECE_S pieces, like Nav2's velocity smoother.
def ramp_profile(linear, angular, linear_accel, angular_accel, hold_s, group, direction):
    ramp_s = max(abs(linear) / linear_accel if linear_accel else 0.0,
                 abs(angular) / angular_accel if angular_accel else 0.0)
    piece_count = max(1, round(ramp_s / RAMP_PIECE_S))
    pieces = []
    for index in range(1, piece_count + 1):            # ramp up
        fraction = index / piece_count
        pieces.append(step(linear * fraction, angular * fraction, RAMP_PIECE_S, "ramp", group, direction,
                           ramp=True, phase="up"))
    pieces.append(step(linear, angular, hold_s, "ramp", group, direction, phase="hold"))
    for index in range(piece_count - 1, -1, -1):        # ramp down (ends at zero)
        fraction = index / piece_count
        pieces.append(step(linear * fraction, angular * fraction, RAMP_PIECE_S, "ramp", group, direction,
                           ramp=True, phase="down"))
    return pieces


# ───────────────────────────── the battery ─────────────────────────────
# Every test: name -> (description, start yaw in degrees, steps). Start positions are
# chosen afterwards by centring each path in the workspace (start_pose()).
def build_battery():
    battery = {}

    # K01: forward/back speed sweep up to MAX_LINEAR. Each step drives out at most 0.40 m,
    # less at high speed so out + back + both stopping distances fit the 0.70 m of room;
    # above ~0.7 m/s the step is a burst that may not reach a steady speed (the same burst
    # is driven by both rovers, so it still compares).
    steps = opening()
    for speed in (0.10, 0.20, 0.26, 0.35, 0.45, 0.60, 0.70, 0.85, MAX_LINEAR):
        out_distance = min(0.40, 0.68 - speed * speed / STOP_DECEL)
        duration = min(2.5, max(0.30, out_distance / speed))
        steps += out_and_back(speed, 0.0, duration, "translation", f"tr{speed:.2f}")
    battery["K01_translation_sweep"] = (
        f"Pure translation, forward and back, 0.10-{MAX_LINEAR:.2f} m/s (keyboard_ctrl limit). Measures: "
        "speed gain and saturation (achieved vs commanded), forward/back asymmetry, straight-line "
        "heading drift, rise from rest and stopping at every speed.", 90, steps)

    # K02: in-place rotation from MIN_SPIN (below ugv_driver's 0.2 rad/s floor, which both
    # rovers apply) to MAX_ANGULAR (the Nav2 rotation shim default).
    steps = opening()
    for rate in (MIN_SPIN, 0.10, 0.20, 0.40, 0.60, 0.80, 1.00, 1.30, MAX_ANGULAR):
        steps += out_and_back(0.0, rate, 1.5 if rate < 0.2 else 2.0, "rotation", f"rot{rate:.2f}")
    battery["K02_rotation_sweep"] = (
        f"Pure rotation in place, left and right, {MIN_SPIN:.2f}-{MAX_ANGULAR:.1f} rad/s (Nav2 spin minimum to "
        "the rotation shim default; < 0.2 is raised to 0.2 by ugv_driver on both rovers). Measures: yaw "
        "gain and saturation, deadband, left/right asymmetry, spin-up and stop, scrub walk, stick-slip.",
        90, steps)

    # K03-K05: arcs - a curvature sweep at three speeds; curvature k = w / v in 1/m.
    # K05 reaches the arc corners of the envelope: joy_ctrl (0.5 m/s with 1.0 rad/s) and
    # keyboard_ctrl at both limits (MAX_ARC, a short burst on the 1 m grid).
    for test_name, speed_blocks in (
            ("K03_arc_sweep_slow", [(0.12, (0.5, 1.5, 3.0, 5.0), 2.0)]),
            ("K04_arc_sweep_mid", [(0.26, (0.2, 0.5, 1.0, 2.0), 1.5)]),
            ("K05_arc_sweep_fast", [(0.50, (1.0, 2.0), 0.8),
                                    (MAX_ARC[0], (0.5, MAX_ARC[1] / MAX_ARC[0]), 0.35)])):
        steps = opening()
        for speed, curvatures, duration in speed_blocks:
            for curvature in curvatures:
                for turn_sign in (+1, -1):              # left arc, then right arc
                    group = f"arc{speed:.2f}k{turn_sign * curvature:+.1f}"
                    steps += out_and_back(speed, turn_sign * curvature * speed, duration, "arc", group)
        described = "; ".join(f"{speed:.2f} m/s at turn radius " + ", ".join(f"{1 / curvature:.2g}" for curvature in curvatures)
                              + " m" for speed, curvatures, _ in speed_blocks)
        battery[test_name] = (
            f"Arcs: {described}; left and right, each driven out and retraced backward. Measures: yaw and "
            "speed gain vs curvature, the turning-centre (ICR) positions, sideways slip, left/right "
            "asymmetry.", 90, steps)

    # K06: direct transitions between moving states (no rest in between), as short chains
    # that each drive out and come straight back (reverse), so the rover stays mid-grid.
    steps = opening()
    chain = [(0.20, 0.0, 0.6, "trans_fwd"), (0.20, 0.5, 0.6, "trans_fwd_to_arc_left"),
             (0.20, 0.0, 0.5, "trans_arc_to_fwd"), (-0.20, 0.0, 1.7, "trans_reverse_from_fwd"),
             (0.0, 0.0, IDLE_GAP_S, None),
             (0.20, 0.0, 0.6, "trans_fwd"), (0.20, -0.5, 0.6, "trans_fwd_to_arc_right"),
             (-0.20, 0.0, 1.2, "trans_reverse_from_arc"), (0.0, 0.0, IDLE_GAP_S, None),
             (0.0, 0.8, 1.0, "trans_spin_left"), (0.0, -0.8, 1.0, "trans_spin_reversal"),
             (0.0, 0.0, IDLE_GAP_S, None),
             (0.30, 0.0, 0.5, "trans_fwd_fast"), (-0.30, 0.0, 0.5, "trans_direct_reversal"),
             (0.0, 0.0, IDLE_GAP_S, None),
             (0.20, 0.5, 0.8, "trans_arc_left"), (0.20, -0.5, 0.8, "trans_arc_left_to_right"),
             (-0.20, 0.0, 1.6, "trans_reverse_after_arcs"), (0.0, 0.0, IDLE_GAP_S, None)]
    for linear, angular, duration, group in chain:
        steps.append(step(linear, angular, duration, "transition" if group else "idle", group))
    battery["K06_direction_transitions"] = (
        "Changes between moving states with no stop: straight to arc, arc to straight, arc "
        "left to right, forward to reverse, spin left to right. Measures: transient lag and "
        "overshoot between two non-zero commands, reversal deceleration.", 90, steps)

    # K07: ramped commands (velocity-smoother style) at the smoother's default limits
    # (SMOOTHER_ACCEL) and at the gentle limits used on this project (GENTLE_ACCEL):
    # linear, angular and combined.
    steps = opening()
    for rate_name, (linear_accel, angular_accel) in (("fast", SMOOTHER_ACCEL), ("slow", GENTLE_ACCEL)):
        for direction in (+1, -1):
            steps += ramp_profile(direction * 0.26, 0.0, linear_accel, 0.0, 0.8, f"ramp_lin_{rate_name}", direction)
            steps.append(step(0, 0, IDLE_GAP_S))
        for direction in (+1, -1):
            steps += ramp_profile(0.0, direction * 1.0, 0.0, angular_accel, 0.8, f"ramp_yaw_{rate_name}", direction)
            steps.append(step(0, 0, IDLE_GAP_S))
        for direction in (+1, -1):
            steps += ramp_profile(direction * 0.20, direction * 0.4, linear_accel, angular_accel, 0.8,
                                  f"ramp_arc_{rate_name}", direction)
            steps.append(step(0, 0, IDLE_GAP_S))
    battery["K07_acceleration_ramps"] = (
        f"Commands ramped up to a hold and back to zero (0.1 s pieces) at the Nav2 velocity-smoother "
        f"default {SMOOTHER_ACCEL[0]} m/s^2 / {SMOOTHER_ACCEL[1]} rad/s^2 and at the gentle "
        f"{GENTLE_ACCEL[0]} / {GENTLE_ACCEL[1]}: linear, angular and combined. Measures: tracking lag of a "
        "ramped command, acceleration limits, response without step shocks.", 90, steps)

    # K08: short pulses - how far a brief command actually moves the rover.
    steps = opening()
    for rate, durations in ((0.5, (0.25, 0.5, 1.0)), (0.8, (0.25, 0.5, 1.0)), (MAX_ANGULAR, (0.25, 0.5))):
        for duration in durations:
            group = f"pulse_rot{rate:.1f}x{duration:.2f}"
            steps += out_and_back(0.0, rate, duration, "pulse", group, rest_s=1.0)
    for speed in (0.2,):
        for duration in (0.25, 0.5):
            group = f"pulse_tr{speed:.1f}x{duration:.2f}"
            steps += out_and_back(speed, 0.0, duration, "pulse", group, rest_s=1.0)
    battery["K08_short_pulses"] = (
        f"Short rotation pulses (0.5 and 0.8 rad/s for 0.25/0.5/1.0 s, {MAX_ANGULAR} rad/s for 0.25/0.5 s) and translation pulses "
        "(0.2 m/s for 0.25/0.5 s), both directions. Measures: start-of-motion delay, "
        "breakaway (static friction), angle/distance per pulse, overrun after the pulse.", 90, steps)

    # K09: the low-command corner - crawl speeds and very gentle turning while driving.
    steps = opening()
    for speed in (0.02, 0.04, 0.06, 0.08):
        steps += out_and_back(speed, 0.0, 2.0, "crawl", f"crawl{speed:.2f}")
    for turn_rate in (0.03, 0.06):
        steps += out_and_back(0.20, turn_rate, 1.5, "crawl", f"crawl_arc0.20w{turn_rate:.2f}")
        steps += out_and_back(0.20, -turn_rate, 1.5, "crawl", f"crawl_arc0.20w{-turn_rate:.2f}")
    battery["K09_low_speed_deadband"] = (
        "Crawl speeds 0.02-0.08 m/s and 0.20 m/s with turn rates of only +/-0.03 and 0.06 rad/s. "
        "Measures: motion deadband (smallest command that moves the rover), turning deadband "
        "while driving (does a small heading correction turn at all).", 90, steps)
    return battery


# ───────────────────────────── checks ─────────────────────────────
# Ideal (no-slip unicycle) path of the rover centre for a sequence, starting at the origin
# heading +x. Returns [(x, y)] including a stopping allowance v^2 / (2 STOP_DECEL) after
# every step that moves.
def ideal_path(steps, sample_s=0.02):
    x = y = heading = 0.0
    points = [(x, y)]
    for entry in steps:
        linear, angular, duration = entry["linear"], entry["angular"], entry["duration"]
        sample_count = max(1, int(round(duration / sample_s)))
        for _ in range(sample_count):
            heading += angular * duration / sample_count
            x += linear * math.cos(heading) * duration / sample_count
            y += linear * math.sin(heading) * duration / sample_count
            points.append((x, y))
        if abs(linear) > 1e-9:
            overrun = linear * abs(linear) / (2 * STOP_DECEL)
            points.append((x + overrun * math.cos(heading), y + overrun * math.sin(heading)))
    return points


# The taped grid as a region {x: [0, width], y: [0, height]} (grid metres), from the
# grid calibration (calibrate_grid.py --size); 1 x 1 m when there is none.
def grid_region():
    try:
        import json
        calibration = json.loads(GRID_CALIB.read_text())
        width, height = float(calibration["grid_width_m"]), float(calibration["grid_height_m"])
    except (OSError, KeyError, ValueError):
        width = height = 1.0
    return {"x": [0.0, width], "y": [0.0, height]}


# Start pose (x, y, yaw in degrees) that centres a sequence's ideal path on the grid, and
# whether it fits: the path within GRID_MARGIN_M of the grid edges and the homing
# pre-goal (run_in_m behind the start) within PRE_GOAL_MARGIN_M. Returns (pose, fits, extent).
def start_pose(steps, yaw_deg, grid, run_in_m=0.15):
    yaw = math.radians(yaw_deg)
    path = [(px * math.cos(yaw) - py * math.sin(yaw), px * math.sin(yaw) + py * math.cos(yaw))
            for px, py in ideal_path(steps)]
    xs, ys = [p[0] for p in path], [p[1] for p in path]
    grid_x, grid_y = grid["x"], grid["y"]
    start_x = round((grid_x[0] + grid_x[1]) / 2 - (min(xs) + max(xs)) / 2, 2)
    start_y = round((grid_y[0] + grid_y[1]) / 2 - (min(ys) + max(ys)) / 2, 2)
    path_fits = (min(xs) + start_x >= grid_x[0] + GRID_MARGIN_M - 1e-6
                 and max(xs) + start_x <= grid_x[1] - GRID_MARGIN_M + 1e-6
                 and min(ys) + start_y >= grid_y[0] + GRID_MARGIN_M - 1e-6
                 and max(ys) + start_y <= grid_y[1] - GRID_MARGIN_M + 1e-6)
    pre_goal_x, pre_goal_y = start_x - run_in_m * math.cos(yaw), start_y - run_in_m * math.sin(yaw)
    pre_goal_fits = (grid_x[0] + PRE_GOAL_MARGIN_M <= pre_goal_x <= grid_x[1] - PRE_GOAL_MARGIN_M
                     and grid_y[0] + PRE_GOAL_MARGIN_M <= pre_goal_y <= grid_y[1] - PRE_GOAL_MARGIN_M)
    return ({"x": start_x, "y": start_y, "yaw": yaw_deg}, path_fits and pre_goal_fits,
            (max(xs) - min(xs), max(ys) - min(ys)))


# ───────────────────────────── output ─────────────────────────────
# Write one test as a sequence yaml (header comment + flow-style labelled steps).
def write_sequence(name, description, steps, pose):
    duration = sum(entry["duration"] for entry in steps)
    lines = [f"name: {name}", f"# {description}",
             f"# Kinematic battery (parallel/kinematic_battery.py - edit there, not here). "
             f"{len(steps)} steps, {duration:.1f} s. Start pose {pose}.", "steps:"]
    for entry in steps:
        lines.append("  - " + yaml.safe_dump(entry, default_flow_style=True, sort_keys=False).strip())
    (SEQUENCE_DIR / f"{name}.yaml").write_text("\n".join(lines) + "\n")


# Insert (or replace) the kinematic battery's entries in one loop_config.yaml, keeping
# every other line and comment: the workspace fence = the grid inset by FENCE_INSET_M
# (the trial abort fence: the rover stops before it can leave the camera view), a start
# pose per K test (centred on the grid) before 'default:' in start_poses, a 'k_*' scoring
# entry per K test at the end of 'scoring', and the resting / sag battery limits.
def update_config(config_path, battery):
    config_path = Path(config_path)
    lines = config_path.read_text().splitlines()
    config = yaml.safe_load("\n".join(lines))
    run_in_m = float((config.get("homing") or {}).get("run_in_m", 0.15))
    grid = grid_region()
    lines = [line for line in lines if not line.lstrip().startswith(tuple(battery))
             and "kinematic battery (parallel/kinematic_battery.py" not in line]
    workspace_index = next(index for index, line in enumerate(lines) if line.startswith("workspace:"))
    for offset, axis in ((1, "x"), (2, "y")):
        low, high = grid[axis][0] + FENCE_INSET_M, grid[axis][1] - FENCE_INSET_M
        lines[workspace_index + offset] = (f"  {axis}: [{low:.2f}, {high:.2f}]"
                                           "   # = the taped grid inset 5 cm (kinematic_battery.py --update-config)")
    pose_lines = ["  # kinematic battery (parallel/kinematic_battery.py --update-config): each path centred "
                  "on the grid, >= 15 cm inside its edges"]
    for name, (_, yaw_deg, steps) in battery.items():
        pose, fits, _ = start_pose(steps, yaw_deg, grid, run_in_m)
        if not fits:
            raise SystemExit(f"{name} does not fit on the grid ({config_path})")
        pose_lines.append(f"  {name + ':':28s} {{x: {pose['x']:.2f}, y: {pose['y']:.2f}, yaw: {pose['yaw']}}}")
    default_index = next(index for index, line in enumerate(lines) if line.startswith("  default:"))
    lines[default_index:default_index] = pose_lines
    scoring_start = next(index for index, line in enumerate(lines) if line.startswith("scoring:"))
    scoring_end = next((index for index in range(scoring_start + 1, len(lines))
                        if lines[index].strip() == "" or not lines[index].startswith(" ")), len(lines))
    lines[scoring_end:scoring_end] = (["  # kinematic battery (parallel/kinematic_battery.py): the kinematic "
                                       "descriptors (optimize/kinematics.py)"]
                                      + [f"  {name + ':':28s} [\"k_*\"]" for name in battery])
    if not any(line.startswith("battery_rest_min_v:") for line in lines):
        floor_index = next(index for index, line in enumerate(lines) if line.startswith("battery_min_v:"))
        lines[floor_index + 1:floor_index + 1] = [
            "battery_rest_min_v: 10.6   # v2 recorder: floor on the RESTING voltage measured before each trial",
            "battery_sag_abort_v: 10.25 # v2 recorder: stop mid-trial if the LOADED voltage drops below (brownout 10.17)"]
    config_path.write_text("\n".join(lines) + "\n")
    print(f"updated {config_path}")


# Check every test, print the report, write the yaml files (unless --check) and print
# the start_poses block for loop_config.yaml; --update-config writes them into configs.
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="report only, write nothing")
    parser.add_argument("--update-config", nargs="+", metavar="LOOP_CONFIG",
                        help="insert the K tests' start poses, scoring and battery limits into these configs")
    args = parser.parse_args()
    if args.update_config:
        battery = build_battery()
        for config_path in args.update_config:
            update_config(config_path, battery)
        return 0
    grid = grid_region()
    battery = build_battery()
    total_s, all_fit, poses = 0.0, True, {}
    print(f"grid x {grid['x']} y {grid['y']}: rover centre >= {GRID_MARGIN_M} m inside the edges "
          f"(room {grid['x'][1] - grid['x'][0] - 2 * GRID_MARGIN_M:.2f} x "
          f"{grid['y'][1] - grid['y'][0] - 2 * GRID_MARGIN_M:.2f} m)\n")
    for name, (description, yaw_deg, steps) in battery.items():
        pose, fits, (extent_x, extent_y) = start_pose(steps, yaw_deg, grid)
        duration = sum(entry["duration"] for entry in steps)
        total_s += duration
        all_fit &= fits
        poses[name] = pose
        print(f"{name:28s} {duration:6.1f} s  {len(steps):3d} steps  path extent {extent_x:.2f} x "
              f"{extent_y:.2f} m  start {pose}  {'OK' if fits else 'DOES NOT FIT'}")
        if not args.check:
            write_sequence(name, description, steps, pose)
    print(f"\ntotal driving {total_s:.0f} s over {len(battery)} tests")
    print("\nstart_poses for loop_config.yaml:")
    for name, pose in poses.items():
        print(f"  {name + ':':28s} {{x: {pose['x']:.2f}, y: {pose['y']:.2f}, yaw: {pose['yaw']}}}")
    return 0 if all_fit else 1


if __name__ == "__main__":
    raise SystemExit(main())
