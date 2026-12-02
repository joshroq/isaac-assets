#!/usr/bin/env python3
"""REAL-TRIAL PHASE runner: set up the rig, then record the real test battery.

Phase 1 of the decoupled sim2real system. Everything that needs the real rover, the
overhead camera or the taped grid happens here, once, and ends in a stored dataset
(real_runs/<surface>_<stamp>/, see dataset.py). The offline simulation / optimisation
phase then works from that dataset alone - no rover, no camera, nothing has to run at
the same time.

Every step is its own process (the project tool it runs) and can be run on its own, or
all in order:

    cd ~/projects/isaac-assets/sim2real_calib
    python3 real_trials/run_real.py --surface concrete                 # every step, in order
    python3 real_trials/run_real.py --surface concrete grid stickers   # just these steps
    python3 real_trials/run_real.py --surface concrete --from stations # continue the full run
    python3 real_trials/run_real.py --surface concrete --skip rig      # leave a step out
    python3 real_trials/run_real.py --surface concrete --list          # steps + what's done

Steps (** = the rover moves):
  profile      make this surface's rig profile active (stations / config / calibration
               files are per surface; a new surface starts from a homing preset)
  preflight    Pi camera service + saved exposure, overhead frames on UDP 5000, rover
               link + battery
  grid         grid calibration: click the 4 outer corners, then verify it against the
               tape (<= 10 mm); a failed verify asks to calibrate again (--grid verify:
               check the saved calibration only)
  stickers     sticker calibration: exposure sweep + sticker colours at the 3 clicked
               stickers + camera-guard reference, then the sticker check (detection rate,
               jitter, edge lengths) - rover parked in view; a failed check asks to
               calibrate again (--stickers verify: check the saved one only)
  rig       ** rig measurements: camera latency + lidar convention (selfcheck --motion),
               wheel-odometry scale on this floor
  workspace    draw the fence + every test's start pose on the camera image; fails if a
               start pose is outside the fence
  stations  ** teach a start station for every test (camera pose + lidar fingerprint);
               only untaught or stale ones (taught before the last grid / sticker
               calibration) unless --reteach; --verify-stations N checks repeatability
  record    ** the full test battery on the real rover -> the dataset (resumes the
               newest unfinished dataset with the same tests)
  save         save the active rig as this surface's profile

The equivalent individual commands are printed as each step runs. When a step fails the
runner stops and prints the --from command that continues from it.
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/real_trials/run_real.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SC = HERE.parent
REPO = SC.parent
PY = sys.executable
PROFILES = SC / "rig_profiles"
sys.path.insert(0, str(HERE))

import dataset as D                     # noqa: E402

STEPS = ["profile", "preflight", "grid", "stickers", "rig", "workspace", "stations", "record", "save"]
MOVES = {"rig", "stations", "record"}
RUNTIME = {"stickers": "~2 min", "rig": "~2 min", "stations": "~1 min per station",
           "record": "full battery x 2 sets: ~2 h + charging; quick x 1 set: ~10 min"}
PRESET_FOR = {"light_carpet": "carpet", "carpet": "carpet", "heavy_carpet": "carpet",
              "concrete": "concrete", "padded": "foam", "foam": "foam", "eva_foam": "foam"}


# ───────────────────────────── helpers ─────────────────────────────
# Print one status line; kind = ok / warn / fail / step picks a coloured prefix.
def say(message="", kind=None):
    prefix = {"ok": "\033[32m[ ok ]\033[0m ", "warn": "\033[33m[WARN]\033[0m ",
              "fail": "\033[31m[FAIL]\033[0m ", "step": "\n\033[1;36m==> \033[0m"}.get(kind, "")
    print(prefix + message, flush=True)


# A step could not finish; main prints the message and the --from command.
class StepFailed(Exception):
    pass


# Run a project tool as a child process in sim2real_calib/ (its output and windows show
# live). check=True turns a non-zero exit into StepFailed.
def run(args, check=False):
    say("$ " + " ".join(str(arg) for arg in args))
    result = subprocess.run([str(arg) for arg in args], cwd=SC)
    if check and result.returncode != 0:
        raise StepFailed(f"{Path(str(args[1])).name} exited with code {result.returncode}")
    return result.returncode


# rig_profiles/<surface>/real_state.json: which steps finished, when, and how.
def state_path(surface):
    return PROFILES / surface / "real_state.json"


def load_state(surface):
    path = state_path(surface)
    return json.loads(path.read_text()) if path.exists() else {}


# Record a step's outcome (ok / failed, time, info).
def mark(surface, step, ok, info=""):
    path = state_path(surface)
    path.parent.mkdir(parents=True, exist_ok=True)
    state = load_state(surface)
    state[step] = dict(ok=ok, at=time.strftime("%Y-%m-%d %H:%M:%S"), info=info)
    path.write_text(json.dumps(state, indent=2) + "\n")


# Rover link check (also proves the rover is reachable): False below hard_min, a
# warning between hard_min and minimum (the recorder's own battery stop + resume
# handle a pack that runs down part-way).
def battery_ok(minimum=10.8, hard_min=10.5):
    link_check = subprocess.run([PY, "loop/rover_link.py", "--check", "--keep-bringup"], cwd=SC,
                                capture_output=True, text=True)
    status_lines = [line for line in link_check.stdout.splitlines() if line.startswith("route=")]
    if link_check.returncode != 0 or not status_lines:
        say("rover link check failed:\n" + (link_check.stdout + link_check.stderr)[-800:], "fail")
        return False
    battery_v = float(status_lines[0].split("battery=")[1].split("V")[0])
    say(f"rover reachable, battery {battery_v:.2f} V", "ok" if battery_v >= minimum else "warn")
    if battery_v < hard_min:
        say(f"battery below {hard_min} V - charge the rover first", "fail")
        return False
    if battery_v < minimum:
        say(f"battery below {minimum} V: recording may stop part-way (charge, then re-run `record`: "
            "it resumes)", "warn")
    return True


# Was this step asked for by name (so a saved calibration is redone, not reused)?
def named(options, step):
    return step in options.steps


# ───────────────────────────── steps ─────────────────────────────
# Make this surface's rig profile the active one: already active -> nothing; saved
# before -> activate it; new -> rig_profile.py new with the preset for the surface.
def step_profile(options):
    active_file = PROFILES / "ACTIVE"
    active_surface = active_file.read_text().strip() if active_file.exists() else None
    if active_surface == options.surface:
        say(f"profile '{options.surface}' is already active", "ok")
        return
    if (PROFILES / options.surface / "loop_config.yaml").exists():
        say(f"activating the saved profile '{options.surface}' (the current rig '{active_surface}' is auto-saved)")
        run([PY, "rig_profile.py", "activate", options.surface], check=True)
        return
    preset = options.preset or PRESET_FOR.get(options.surface)
    if not preset:
        raise StepFailed(f"no homing preset known for '{options.surface}': pass --preset carpet|concrete|foam")
    say(f"new surface '{options.surface}' with the {preset} preset; the current rig ('{active_surface}') is "
        "saved first")
    run([PY, "rig_profile.py", "new", options.surface, "--preset", preset], check=True)


# Everything recording needs, checked without moving the rover: Pi reachable + camera
# service running (started if not) + saved exposure re-applied, frames on UDP 5000,
# rover link + battery. (No Isaac / GPU check: the simulator is not part of this phase.)
def step_preflight(options):
    sys.path.insert(0, str(SC / "calib"))
    sys.path.insert(0, str(SC / "capture"))
    import camera_exposure as CE
    from stream import LatestFrame
    failed_checks = 0
    try:
        if CE.pi("systemctl is-active sim2real-camera.service || true").strip() != "active":
            say("Pi camera stream is off - starting it")
            CE.pi("sudo -n systemctl start sim2real-camera.service")
            time.sleep(6)
        say(f"Pi reachable ({CE._host}), camera stream service running", "ok")
        saved_settings = CE.apply_saved(log=lambda message: None)
        say(f"camera exposure: {CE.describe(saved_settings) if saved_settings else 'no saved setting (auto)'}", "ok")
    except RuntimeError as exc:
        failed_checks += 1
        say(f"Pi: {exc} - power the Pi and check its network; the stream must reach this desktop on "
            "UDP 5000", "fail")
    camera_stream = LatestFrame()
    try:
        frame = camera_stream.wait_first(15) if camera_stream.opened() else None
    finally:
        camera_stream.release()
    if frame is None:
        failed_checks += 1
        say("no overhead frames on UDP 5000 (stream down, or another viewer is open - close "
            "live_tracking.py / receive.py)", "fail")
    else:
        say(f"overhead frames arriving ({frame.shape[1]}x{frame.shape[0]})", "ok")
    if not battery_ok():
        failed_checks += 1
    if failed_checks:
        raise StepFailed(f"{failed_checks} preflight check(s) failed")


# Grid: calibrate (default: click the 4 corners) then verify against the tape; a failed
# verify offers to calibrate again instead of stopping the run. --grid verify reuses
# the saved calibration.
def step_grid(options):
    grid_file = SC / "calib" / "grid_calib.json"
    calibrate_first = (options.grid == "calibrate" or options.recalibrate or not grid_file.is_file()
                       or (options.grid == "auto" and named(options, "grid")))
    verify_image = PROFILES / options.surface / "grid_verify.png"
    verify_image.parent.mkdir(parents=True, exist_ok=True)
    if not calibrate_first:
        say("using the saved calib/grid_calib.json - verifying it against the tape")
    while True:
        if calibrate_first:
            calibrate_grid(options)
        if run([PY, "calib/calibrate_grid.py", "--verify", "--source", "stream", "--save", verify_image]) == 0:
            say(f"grid verified ({verify_image.relative_to(SC)})", "ok")
            return
        say(f"grid verify failed - see {verify_image.relative_to(SC)} (camera bumped? tape moved? "
            "grid partly hidden?)", "warn")
        if not ask("Calibrate the grid again now?"):
            raise StepFailed(f"grid verify failed - see {verify_image}")
        calibrate_first = True


# The interactive grid calibration: click the 4 outer corners on a clean still.
def calibrate_grid(options):
    say("The tape grid must be EXACTLY the given size (outer edge to outer edge), 1-inch tape, "
        "border tape INSIDE the square.")
    say("Click the 4 outer corners: bottom-left, bottom-right, top-right, top-left (U undo). "
        "Review window: Enter/S save, U re-click, Q quit.")
    say("The image is a clean still (median of ~0.5 s of frames). If it still looks smeared or "
        "blocky, press R in either window for a new frame - your clicks are kept.")
    run([PY, "calib/calibrate_grid.py", "--source", "stream", "--size", options.grid_size,
         "--spacing", options.grid_spacing], check=True)


# Ask a yes/no question on the terminal (Enter = yes). No terminal -> no.
def ask(question):
    if not sys.stdin.isatty():
        return False
    try:
        answer = input(f"\033[1m{question} [Y/n] \033[0m").strip().lower()
    except EOFError:
        return False
    return answer in ("", "y", "yes")


# Stickers: calibrate (default: exposure at the 3 clicked stickers, their colours, the
# camera-guard reference) then check tracking with the rover parked in view; a failed
# check offers to calibrate again instead of stopping the run.
def step_stickers(options):
    sticker_file = SC / "calib" / "sticker_config.json"
    calibrate_first = (options.stickers == "calibrate" or options.recalibrate or not sticker_file.is_file()
                       or (options.stickers == "auto" and named(options, "stickers")))
    report_path = PROFILES / options.surface / "stickers_verify.json"
    report_path.parent.mkdir(parents=True, exist_ok=True)
    if not calibrate_first:
        say("using the saved calib/sticker_config.json - checking tracking (rover parked in view)")
    while True:
        if calibrate_first:
            calibrate_stickers()
        exit_code = run([PY, "calib/verify_stickers.py", "--duration", "10", "--no-pi", "--report", report_path,
                         "--save", report_path.with_suffix(".png")])
        if exit_code == 0:
            say("sticker tracking verified", "ok")
            return
        say(f"sticker check failed (see {report_path.name}): rover in view with all three stickers visible? "
            "lighting changed?", "warn")
        if not ask("Calibrate the stickers again now?"):
            raise StepFailed(f"sticker check failed (see {report_path.name})")
        calibrate_first = True


# The interactive sticker calibration: exposure sweep at the 3 clicked stickers, their
# colours at the same points, and a new camera-guard reference (it depends on the exposure).
def calibrate_stickers():
    say("Park the rover near the grid centre, front facing UP the image, all three stickers "
        "(green front-left, orange-red front-right, pink rear) visible, lighting as it will stay.")
    say("Click the sticker centres in order: green, orange-red, pink. Enter to finish (R = new frame "
        "if the image is smeared; clicks are kept). The camera then sweeps 28 exposure/gain "
        "settings (~1 min, progress bar in the 'exposure sweep' window - it is working, don't stop it); "
        "the sticker colours are then sampled at the same points from a clean still at the new "
        "exposure (no second click; keep the rover still).")
    run([PY, "calib/camera_exposure.py", "--tune"], check=True)
    click_points = json.loads((SC / "calib" / "camera_settings.json").read_text())["points_px"]
    run([PY, "calib/calibrate_stickers.py", "--points-px",
         " ".join(f"{px:.0f},{py:.0f}" for px, py in click_points)], check=True)
    run([PY, "loop/camera_guard.py", "--save-reference"], check=True)


# Rover-moving rig measurements: camera latency + lidar convention, then the
# wheel-odometry scale on this floor (written into loop_config.yaml).
def step_rig(options):
    if not battery_ok():
        raise StepFailed("battery")
    say("The rover rocks in place, drives ~9 cm and turns ~25 deg (latency + lidar check), then drives "
        "4 x 30 cm straight legs (odometry scale).")
    if run([PY, "loop/selfcheck.py", "--motion", "--keep-bringup"]) != 0:
        say("selfcheck reported a FAIL (see above) - fix it before recording", "warn")
    run([PY, "loop/measure_odom_scale.py", "--write", "--keep-bringup"], check=True)


# Fence + start poses on the camera image (no motion).
def step_workspace(options):
    run([PY, "real_trials/check_workspace.py", "--surface", options.surface, "--tests", options.tests],
        check=True)


# Stations that need (re)teaching: untaught ones, ones taught before the current grid /
# sticker calibration (their camera pose is in the old metric frame), or all (--reteach).
def stations_to_teach(options, tests):
    sys.path.insert(0, str(SC / "loop"))
    import stations as ST
    calibration_time = max((path.stat().st_mtime for path in
                            (SC / "calib" / "grid_calib.json", SC / "calib" / "sticker_config.json")
                            if path.exists()), default=0.0)
    import yaml
    config = yaml.safe_load((SC / "loop" / "loop_config.yaml").read_text())
    to_teach, reasons = [], {}
    for test in tests:
        station_file = ST.ST_DIR / f"{test}.json"
        moved = station_moved(station_file, (config.get("start_poses") or {}).get(test))
        if options.reteach:
            reasons[test] = "--reteach"
        elif not station_file.exists():
            reasons[test] = "not taught"
        elif station_file.stat().st_mtime < calibration_time:
            reasons[test] = "taught before the current grid/sticker calibration"
        elif moved:
            reasons[test] = moved
        else:
            continue
        to_teach.append(test)
    return to_teach, reasons


# Reason text when a taught station is > 5 cm / 10 deg from the test's configured start
# pose (the start poses were moved, e.g. onto the 1 m grid on 2026-12-01), else None.
def station_moved(station_file, start_pose):
    if not start_pose or not station_file.exists():
        return None
    try:
        taught_x, taught_y, taught_yaw = json.loads(station_file.read_text())["camera_pose"]
    except (KeyError, ValueError, TypeError):
        return None
    distance = math.hypot(taught_x - start_pose["x"], taught_y - start_pose["y"])
    yaw_error = abs((math.degrees(taught_yaw) - start_pose["yaw"] + 180) % 360 - 180)
    if distance > 0.05 or yaw_error > 10:
        return f"taught {distance * 100:.0f} cm / {yaw_error:.0f} deg from its start pose in loop_config.yaml"
    return None


# Teach the stations that need it (the rover drives to each configured start pose and
# records camera pose + lidar fingerprint), list them, optionally verify repeatability.
def step_stations(options):
    tests = list(D.resolve_tests(options.tests))
    to_teach, reasons = stations_to_teach(options, tests)
    if to_teach:
        if not battery_ok():
            raise StepFailed("battery")
        for test in to_teach:
            say(f"{test}: {reasons[test]}")
        run([PY, "loop/stations.py", "teach", *to_teach, "--keep-bringup"], check=True)
    else:
        say(f"all {len(tests)} stations taught after the current calibration (use --reteach to redo)", "ok")
    run([PY, "loop/stations.py", "list"])
    if options.verify_stations:
        run([PY, "loop/stations.py", "verify", *tests, "--reps", options.verify_stations, "--keep-bringup"],
            check=True)


# The newest unfinished dataset of this surface with the same tests / sets / repeats.
# Only when it still drives the CURRENT command sequences: a dataset replays the copies
# in its rig/sequences/, so one recorded before the battery changed (e.g. the 2026-12-01
# K06 that left the grid) must not be resumed - a new dataset is started instead.
def unfinished_dataset(options):
    wanted_tests = D.resolve_tests(options.tests)
    wanted_sets = [name.strip() for name in options.sets.split(",") if name.strip()]
    for session_dir, manifest in D.list_sessions(options.surface):
        if (manifest.get("status") != "complete" and manifest.get("tests") == list(wanted_tests)
                and manifest.get("sets") == wanted_sets and manifest.get("repeats") == int(options.repeats)):
            changed = [test for test, sequence_path in wanted_tests.items()
                       if not sequences_match(session_dir / "rig" / "sequences" / f"{test}.yaml", sequence_path)]
            if changed:
                say(f"not resuming {session_dir.name}: its command sequences differ from the current battery "
                    f"({', '.join(changed)}) - starting a new dataset", "warn")
                return None, None
            return session_dir, manifest
    return None, None


# Do two sequence yamls command the same steps (comments / formatting ignored)?
def sequences_match(recorded_path, current_path):
    try:
        return D.load_steps(recorded_path) == D.load_steps(current_path)
    except (OSError, KeyError, TypeError, ValueError):
        return False


# Record the battery (resumes an unfinished dataset with the same plan).
def step_record(options):
    if not battery_ok(11.0):
        raise StepFailed("battery")
    session_dir, manifest = (None, None) if options.new_dataset else unfinished_dataset(options)
    if session_dir is not None:
        say(f"resuming {session_dir.name}: {manifest.get('trials_recorded')}/{manifest.get('trials_planned')} "
            "trials recorded (finished trials kept; --new-dataset to start over)")
        command = [PY, "real_trials/record_battery.py", "--resume", session_dir]
    else:
        command = [PY, "real_trials/record_battery.py", "--surface", options.surface, "--tests", options.tests,
                   "--repeats", options.repeats, "--sets", options.sets]
    command += ["--keep-bringup", "--no-hold"] + (["--no-show"] if options.no_show else [])
    if run(command) != 0:
        raise StepFailed("recording stopped early (battery? link?) - charge / fix, then re-run `record`: "
                         "it resumes the same dataset and records only the missing trials")
    latest_dir, latest = D.list_sessions(options.surface)[0]
    say(f"dataset {D.display_path(latest_dir)}: {latest.get('status')}, "
        f"{latest.get('trials_recorded')}/{latest.get('trials_planned')} trials -> {latest_dir / 'README.md'}",
        "ok" if latest.get("status") == "complete" else "warn")


# Save the active rig as this surface's profile.
def step_save(options):
    run([PY, "rig_profile.py", "save", options.surface, "--note", "saved by real_trials/run_real.py"], check=True)


# ───────────────────────────── main ─────────────────────────────
# Re-exec inside ros2env.sh if needed, parse options, run the chosen steps in order;
# stop at the first failure and print the command that continues from it.
def main():
    if "ROS_DISTRO" not in os.environ and os.environ.get("RUN_REAL_REEXEC") != "1":
        child_env = dict(os.environ, RUN_REAL_REEXEC="1")
        shell_command = f"source {REPO / 'ros2env.sh'} >/dev/null 2>&1; exec {PY} " + " ".join(
            f"'{part}'" for part in [__file__, *sys.argv[1:]])
        os.execvpe("bash", ["bash", "-c", shell_command], child_env)
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("steps", nargs="*", choices=STEPS + [[]], metavar="STEP",
                        help="run only these steps (default: all, in order)")
    parser.add_argument("--surface", required=True, help="e.g. concrete, light_carpet")
    parser.add_argument("--from", dest="start", choices=STEPS, help="continue the full run from this step")
    parser.add_argument("--skip", default="", help="comma list of steps to leave out")
    parser.add_argument("--list", action="store_true", help="list the steps and what's done")
    parser.add_argument("--preset", choices=["carpet", "concrete", "foam"], help="homing preset for a new surface")
    parser.add_argument("--tests", default="full",
                        help="full (the 9 kinematic tests K01-K09, default) | quick | legacy | comma list")
    parser.add_argument("--repeats", default="5", help="repeats per test per set")
    parser.add_argument("--sets", default="fit,holdout", help="sets to record, in order")
    parser.add_argument("--new-dataset", action="store_true", help="record: start a new dataset, don't resume")
    parser.add_argument("--no-show", action="store_true", help="record: no window (live.jpg still written)")
    parser.add_argument("--grid", choices=["calibrate", "verify", "auto"], default="calibrate",
                        help="calibrate (default): click the grid corners, then verify; verify: check "
                             "the saved calibration (offers to calibrate if it fails); auto: calibrate "
                             "only if missing or the step is named")
    parser.add_argument("--stickers", choices=["calibrate", "verify", "auto"], default="calibrate",
                        help="calibrate (default): exposure sweep + sticker colours + camera-guard "
                             "reference, then the tracking check; verify: check the saved one only")
    parser.add_argument("--grid-size", default="1", help="grid size in metres, e.g. 1 or 2x1")
    parser.add_argument("--grid-spacing", default="0.25")
    parser.add_argument("--recalibrate", action="store_true", help="redo grid + sticker calibration")
    parser.add_argument("--reteach", action="store_true", help="stations: reteach every station")
    parser.add_argument("--verify-stations", default=None, metavar="N",
                        help="stations: then check repeatability, N returns per station")
    options = parser.parse_args()
    if options.list:
        state = load_state(options.surface)
        for step in STEPS:
            step_state = state.get(step)
            done_text = ("done " + step_state["at"] if step_state and step_state["ok"] else
                         "FAILED " + step_state["at"] + f" ({step_state['info']})" if step_state else "")
            say(f"  {step:10s} {'** rover moves ** ' if step in MOVES else '                  '}{done_text}")
        for session_dir, manifest in D.list_sessions(options.surface)[:5]:
            say(f"  dataset {session_dir.name}: {manifest.get('status')} "
                f"{manifest.get('trials_recorded')}/{manifest.get('trials_planned')} trials")
        return 0
    steps_to_run = options.steps or STEPS[STEPS.index(options.start) if options.start else 0:]
    skipped = {step.strip() for step in options.skip.split(",") if step.strip()}
    steps_to_run = [step for step in steps_to_run if step not in skipped]
    say(f"surface '{options.surface}': " + " -> ".join(steps_to_run))
    run_start = time.time()
    for step in steps_to_run:
        hint = f" [{RUNTIME[step]}]" if step in RUNTIME else ""
        say(f"{step}{hint}{'  ** rover moves **' if step in MOVES else ''}", "step")
        step_start = time.time()
        try:
            globals()[f"step_{step}"](options)
            mark(options.surface, step, True, f"{time.time() - step_start:.0f} s")
            say(f"{step} done in {(time.time() - step_start) / 60:.1f} min", "ok")
        except StepFailed as exc:
            mark(options.surface, step, False, str(exc))
            say(f"{step}: {exc}", "fail")
            if not options.steps:
                say(f"fix it, then continue with:  python3 real_trials/run_real.py --surface {options.surface} "
                    f"--from {step}")
            return 1
        except KeyboardInterrupt:
            mark(options.surface, step, False, "interrupted")
            say(f"{step} interrupted (the tools stop the rover on Ctrl-C). Continue with:  python3 "
                f"real_trials/run_real.py --surface {options.surface} --from {step}", "warn")
            return 130
    say(f"all done in {(time.time() - run_start) / 60:.1f} min", "ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
