#!/usr/bin/env python3
"""Offline tests of the real-trial phase (no rover, no camera, no ROS):

    cd sim2real_calib && python3 -m pytest -q real_trials/test_real_trials.py
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import dataset as D             # noqa: E402
import trial_view as V          # noqa: E402
import trial_video as TV        # noqa: E402
import record_battery as RB     # noqa: E402

ARC_STEPS = [{"linear": 0.0, "angular": 0.0, "duration": 1.0},
             {"linear": 0.12, "angular": 0.4, "duration": 6.0},
             {"linear": 0.0, "angular": 0.0, "duration": 2.0}]


# Unicycle track of a sequence from (x0, y0, yaw0), sampled at 30 Hz, with the response
# scaled by `gain` (a rover that achieves gain x the command).
def synthetic_track(steps, start=(0.3, 0.2, 0.0), gain=0.9, rate=30.0):
    rows = V.commanded_path([{**step, "linear": step["linear"] * gain, "angular": step["angular"] * gain}
                             for step in steps], start, dt=1.0 / rate)
    return rows


# A dataset folder with a rig snapshot (synthetic camera) and `reps` recorded trials.
def make_dataset(tmp_path, monkeypatch, reps=2):
    monkeypatch.setattr(D, "RUNS", tmp_path / "real_runs")
    session_dir = D.new_session_dir("testfloor")
    sequence_path = tmp_path / "T4_arc.yaml"
    sequence_path.write_text("name: T4_arc\nsteps:\n" + "".join(
        f"  - {{linear: {s['linear']}, angular: {s['angular']}, duration: {s['duration']}}}\n" for s in ARC_STEPS))
    config_path = tmp_path / "loop_config.yaml"
    config_path.write_text("workspace: {x: [-0.15, 1.15], y: [0.0, 1.3]}\n")
    stations_dir = tmp_path / "stations"
    stations_dir.mkdir()
    rig_name = D.snapshot_rig(session_dir, config_path, V.synthetic_homography(), {"T4_arc": sequence_path},
                              stations_dir, synthetic_camera=True)
    manifest = {"schema": D.SCHEMA, "surface": "testfloor", "tests": ["T4_arc"], "sets": ["fit"],
                "repeats": reps, "order": "round-robin", "scoring": {"T4_arc": ["arc_radius", "v_k*"]}}
    for rep in range(1, reps + 1):
        files = D.trial_files(session_dir, "fit", "T4_arc", rep)
        files["dir"].mkdir(parents=True, exist_ok=True)
        track = synthetic_track(ARC_STEPS, gain=0.85 + 0.05 * rep)
        D.write_csv(files["csv"], track)
        raw = track.copy()
        raw[:, 0] += 0.8
        D.write_csv(files["raw"], raw)
        files["meta"].write_text(json.dumps({"test": "T4_arc", "set": "fit", "rep": rep, "rig": rig_name,
                                             "onset_offset_s": 0.8, "alignment": "onset", "battery_v": 11.5,
                                             "start": {"method": "lidar", "camera_pose": [0.3, 0.2, 0.0],
                                                       "camera_err_m": 0.01}}))
    return session_dir, manifest, {"T4_arc": D.load_steps(sequence_path)}


# ───────────────────────────── dataset ─────────────────────────────
def test_resolve_tests_battery_and_prefixes():
    assert list(D.resolve_tests("quick")) == ["K01_translation_sweep", "K02_rotation_sweep", "K04_arc_sweep_mid"]
    assert len(D.resolve_tests("full")) == 9 and all(name.startswith("K") for name in D.resolve_tests("full"))
    assert len(D.resolve_tests("legacy")) == 12
    assert list(D.resolve_tests("T1,R5")) == ["T1_straight", "R5_nav_pattern"]


def test_csv_round_trip(tmp_path):
    rows = np.array([[0.0, 1.0, 2.0, 0.5], [0.1, 1.1, 2.1, 0.6]])
    D.write_csv(tmp_path / "a.csv", rows)
    assert np.allclose(D.load_track(tmp_path / "a.csv"), rows)
    assert D.load_track(tmp_path / "missing.csv").shape == (0, 4)


def test_feature_units_and_order():
    assert D.feature_unit("v_k3") == "m/s" and D.feature_unit("w_k3") == "rad/s"
    assert D.feature_unit("dyaw") == "rad" and D.feature_unit("coast_dist") == "m"
    ordered = sorted(["v_k10", "v_k2", "dist", "v_ss"], key=D.feature_sort_key)
    assert ordered == ["v_ss", "dist", "v_k2", "v_k10"]


def test_v1_compatible_rep_glob(tmp_path, monkeypatch):
    # v1's load_real_from keeps rep<digits>.csv only; the dataset's extra files must not match
    session_dir, _, _ = make_dataset(tmp_path, monkeypatch)
    test_dir = session_dir / "fit" / "T4_arc"
    v1_selected = [path for path in test_dir.glob("rep*.csv") if path.stem[3:].isdigit()]
    assert sorted(path.name for path in v1_selected) == ["rep1.csv", "rep2.csv"]


def test_summary_manifest_and_readme(tmp_path, monkeypatch):
    session_dir, manifest, plan = make_dataset(tmp_path, monkeypatch)
    summary = D.summarize_test(session_dir, "fit", "T4_arc", plan["T4_arc"], ["arc_radius", "v_k*"])
    assert summary["arc_radius"]["n"] == 2 and summary["arc_radius"]["scored"]
    assert summary["v_k1"]["scored"] and not summary["coast_time"]["scored"]
    # the arc radius of a unicycle is v / w regardless of the gain: 0.12 / 0.4 = 0.3 m
    assert summary["arc_radius"]["mean"] == pytest.approx(0.3, abs=0.02)
    manifest = D.write_manifest(session_dir, manifest)
    assert manifest["status"] == "complete" and manifest["trials_recorded"] == 2
    D.write_readme(session_dir, manifest, plan, manifest["scoring"])
    assert "arc_radius *" in (session_dir / "README.md").read_text()
    assert D.write_features_csv(session_dir, plan, ["fit"]) > 0


def test_rig_snapshot_reused_or_new_on_change(tmp_path, monkeypatch):
    session_dir, _, _ = make_dataset(tmp_path, monkeypatch)
    config_path = tmp_path / "loop_config.yaml"
    tests = {"T4_arc": tmp_path / "T4_arc.yaml"}
    same = D.snapshot_rig(session_dir, config_path, V.synthetic_homography(), tests, tmp_path / "stations", True)
    assert same == "rig"
    config_path.write_text("workspace: {x: [0, 1], y: [0, 1]}\n")
    changed = D.snapshot_rig(session_dir, config_path, V.synthetic_homography(), tests, tmp_path / "stations", True)
    assert changed.startswith("rig_resume_")


# ───────────────────────────── drawing ─────────────────────────────
def test_commanded_path_geometry():
    straight = V.commanded_path([{"linear": 0.1, "angular": 0.0, "duration": 5.0}], (0, 0, math.pi / 2))
    assert straight[-1, 1:3] == pytest.approx([0.0, 0.5], abs=1e-6)
    spin = V.commanded_path([{"linear": 0.0, "angular": 0.5, "duration": 2.0}], (0, 0, 0))
    assert spin[-1, 3] == pytest.approx(1.0, abs=1e-6) and spin[-1, 1] == pytest.approx(0.0)
    assert V.command_at(ARC_STEPS, 3.0) == (0.12, 0.4, 1)
    assert V.command_at(ARC_STEPS, 99.0)[2] is None


def test_synthetic_homography_keeps_grid_in_view():
    H = V.synthetic_homography((1.0, 1.0), (1280, 720))
    corners = V.to_pixels(H, [[0, 0], [1, 1]])
    assert (corners >= 0).all() and (corners[:, 0] < 1280).all() and (corners[:, 1] < 720).all()
    assert corners[1, 1] < corners[0, 1]           # +Y is up on the image


def test_panels_have_requested_size():
    features = {"v_k1": 0.11, "w_k1": 0.35, "arc_radius": 0.31}
    assert V.feature_panel((540, 278), "f", features).shape == (278, 540, 3)
    track = synthetic_track(ARC_STEPS)
    assert V.response_panel((520, 278), ARC_STEPS, track, cursor_t=3.0).shape == (278, 520, 3)
    assert V.progress_panel((540, 278), ["T4_arc"], ["fit", "holdout"], 3,
                            {("fit", "T4_arc", 1): "ok"}, ["log line"]).shape == (278, 540, 3)


# ───────────────────────────── rendering ─────────────────────────────
def test_render_trial_without_raw_video(tmp_path, monkeypatch):
    session_dir, manifest, plan = make_dataset(tmp_path, monkeypatch, reps=2)
    D.summarize_test(session_dir, "fit", "T4_arc", plan["T4_arc"], [])
    outputs = TV.render_trial(session_dir, "fit", "T4_arc", 2, plan["T4_arc"])
    files = D.trial_files(session_dir, "fit", "T4_arc", 2)
    assert files["card"] in outputs and files["annotated"] in outputs
    capture = cv2.VideoCapture(str(files["annotated"]))
    frame_count, width = int(capture.get(cv2.CAP_PROP_FRAME_COUNT)), int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    capture.release()
    expected = 9.0 * TV.FPS + TV.HOLD_S * TV.FPS     # the 9 s sequence + the hold
    assert width == TV.CAMERA_SIZE[0] + TV.SIDE_W
    assert abs(frame_count - expected) < TV.FPS
    assert TV.render_paths(session_dir, "fit", "T4_arc", plan["T4_arc"]).exists()


# ───────────────────────────── recorder helpers ─────────────────────────────
def test_trial_order_round_robin_and_by_test():
    assert RB.trial_order(["A", "B"], 2, "round-robin") == [("A", 1), ("B", 1), ("A", 2), ("B", 2)]
    shuffled = RB.trial_order(["A", "B", "C", "D"], 3, "shuffled", seed=7)
    assert [rep for _, rep in shuffled] == [1] * 4 + [2] * 4 + [3] * 4          # still round by round
    assert all(sorted(test for test, rep in shuffled if rep == r) == ["A", "B", "C", "D"] for r in (1, 2, 3))
    assert shuffled == RB.trial_order(["A", "B", "C", "D"], 3, "shuffled", seed=7)   # reproducible
    assert len({tuple(test for test, rep in shuffled if rep == r) for r in (1, 2, 3)}) > 1


def test_battery_summary_separates_rest_from_load():
    volts = [(t, 11.4) for t in np.arange(-0.6, 1.0, 0.1)] + [(t, 11.0 if t < 3 else 10.9) for t in np.arange(1.0, 5.0, 0.1)]
    summary = RB.battery_summary(volts, lead_in_s=1.0, sequence_s=5.0)
    assert summary["rest_v"] == 11.4 and summary["min_v"] == 10.9 and summary["end_v"] == 10.9
    assert RB.battery_summary([], 1.0, 5.0) is None
    assert RB.trial_order(["A", "B"], 2, "test") == [("A", 1), ("A", 2), ("B", 1), ("B", 2)]


def test_recording_problem_detects_gaps():
    smooth = np.arange(-0.5, 10.0, 1 / 30)
    assert RB.recording_problem(smooth, 9.0) is None
    gappy = smooth[(smooth < 4.0) | (smooth > 5.0)]
    assert "camera gap" in RB.recording_problem(gappy, 9.0)


def test_alignment_falls_back_to_nominal_latency():
    config = {"fusion": {"cam_latency_s": 0.71}, "timing": {"link_latency_s": 0.15}}
    track = synthetic_track(ARC_STEPS)
    late = track.copy()
    late[:, 0] += 3.0                               # motion seen 3 s late: onset disagrees
    offset_s, method, _ = RB.alignment_offset(late, ARC_STEPS, config)
    assert method == "nominal" and offset_s == pytest.approx(0.86)


def test_lost_rover_is_waited_for_without_spending_attempts(monkeypatch):
    # camera: rover invisible for the first 3 polls, then tracked inside the fence
    class Camera:
        polls = 0

        def pose(self, max_age):
            Camera.polls += 1
            return None if Camera.polls <= 3 else (0.0, 0.5, 0.5, 1.57)

    class Rover:
        voltage, last_rest_v = 11.5, 11.4

        def stop(self):
            pass

    class View:
        def update_live(self, pose):
            pass

        def status(self, text):
            pass

        def mark(self, *args):
            pass

    calls = []

    def fake_trial(*args):
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("could not reach start pose: camera lost the rover (missing: green)")
        return "track"

    monkeypatch.setattr(RB, "record_trial", fake_trial)
    monkeypatch.setattr(RB.time, "sleep", lambda seconds: None)
    config = {"workspace": {"x": [0.05, 0.95], "y": [0.05, 0.95]}}
    clock = iter(range(0, 10000))
    monkeypatch.setattr(RB.time, "time", lambda: float(next(clock)))
    result = RB.record_with_retries((Camera(), Rover(), None), config, None, "rig", "fit", "K02", 1, [],
                                    View(), None, lambda *a: None, retries=0, resume_hint="resume")
    assert result == "track" and len(calls) == 2           # retries=0: the lost-camera retry was free


def test_high_load_tests_are_the_fast_bursts():
    sequences = {name: D.load_steps(D.SEQ_DIR / f"{name}.yaml") for name in D.resolve_tests("full")}
    high_load = sorted(name for name, steps in sequences.items() if RB.is_high_load(steps))
    assert high_load == ["K01_translation_sweep", "K05_arc_sweep_fast"]
