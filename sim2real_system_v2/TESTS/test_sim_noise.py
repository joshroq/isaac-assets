"""sim_batch repeats + sim_noise analysis on synthetic tracks - no Isaac, no hardware.

    python3 -m pytest -q sim2real_calib/loop/tests/test_sim_noise.py
"""
import argparse
import csv
import json
import math
import random
import sys
import tempfile
from pathlib import Path

import numpy as np

LOOP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LOOP))
import sim_batch as SB  # noqa: E402
import sim_noise as SN  # noqa: E402

PLAN = {"A": [{"linear": 0.1, "angular": 0.0, "duration": 2.0}],
        "B": [{"linear": 0.0, "angular": 0.5, "duration": 1.0}, {"linear": 0.0, "angular": 0.0, "duration": 1.0}],
        "C": [{"linear": 0.2, "angular": 0.0, "duration": 3.0}]}


# Integrate a command sequence into a (t, x, y, yaw) track with fixed speed / turn gains.
def synthetic_track(steps, speed_gain=1.0, turn_gain=1.0, dt=0.02):
    time_s, x, y, yaw = 0.0, 0.0, 0.0, 0.0
    rows = [(time_s, x, y, yaw)]
    for step in steps:
        for _ in range(int(round(step["duration"] / dt))):
            yaw += turn_gain * step["angular"] * dt
            x += speed_gain * step["linear"] * math.cos(yaw) * dt
            y += speed_gain * step["linear"] * math.sin(yaw) * dt
            time_s += dt
            rows.append((time_s, x, y, math.atan2(math.sin(yaw), math.cos(yaw))))
    return rows


# Write a track as the t,x,y,yaw CSV every loader in the loop reads.
def write_track(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(("t", "x", "y", "yaw"))
        writer.writerows(rows)


def test_concat_single_repeat_matches_plan_order_and_times():
    steps, spans = SB.concat(PLAN)
    assert [span[0] for span in spans] == ["A", "B", "C"]
    assert all(span[1] == 1 for span in spans)
    assert spans[1][2] == 2.0 + SB.GAP_S and spans[1][3] == spans[1][2] + 2.0
    assert len(steps) == 4 + 3                       # 4 command steps + one gap per test


def test_concat_repeats_shuffle_later_blocks_only():
    _, spans = SB.concat(PLAN, repeats=6, shuffle_seed=3)
    blocks = [[span[0] for span in spans if span[1] == repeat] for repeat in range(1, 7)]
    assert blocks[0] == ["A", "B", "C"]
    assert all(sorted(block) == ["A", "B", "C"] for block in blocks)
    assert any(block != ["A", "B", "C"] for block in blocks[1:])
    end_times = [span[3] for span in spans]
    assert end_times == sorted(end_times)          # blocks laid down back to back


def test_split_names_and_order():
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        for repeats, shuffle_seed in ((1, None), (3, 5)):
            steps, spans = SB.concat(PLAN, repeats, shuffle_seed)
            track = synthetic_track(steps)
            battery_csv = tmp / f"battery_{repeats}.csv"
            write_track(battery_csv, track)
            out_dir = tmp / f"out_{repeats}"
            out_dir.mkdir()
            csv_lists = SB.split(battery_csv, spans, out_dir)
            assert list(csv_lists) == ["A", "B", "C"]
            if repeats == 1:
                assert [Path(paths[0]).name for paths in csv_lists.values()] == ["A.csv", "B.csv", "C.csv"]
            else:
                assert [Path(path).name for path in csv_lists["B"]] == ["B_r01.csv", "B_r02.csv", "B_r03.csv"]
            # every piece is re-timed to start at t = 0 and covers its test's duration
            for name, paths in csv_lists.items():
                for path in paths:
                    times = np.loadtxt(path, delimiter=",", skiprows=1)[:, 0]
                    duration = sum(step["duration"] for step in PLAN[name])
                    assert abs(times[0]) < 0.03 and abs(times[-1] - duration) < 0.03


def test_mode_split_finds_two_modes_and_ignores_one():
    rng = random.Random(0)
    two_modes = [0.20 + rng.gauss(0, 0.005) for _ in range(6)] + [0.41 + rng.gauss(0, 0.005) for _ in range(4)]
    split = SN.mode_split(two_modes, "omega_mean")
    assert split is not None
    assert abs(split["low_mean"] - 0.20) < 0.01 and abs(split["high_mean"] - 0.41) < 0.01
    assert abs(split["low_share"] - 0.6) < 1e-9
    one_mode = [0.30 + rng.gauss(0, 0.01) for _ in range(10)]
    assert SN.mode_split(one_mode, "omega_mean") is None
    assert SN.mode_split([0.2, 0.2, 0.4, 0.4], "omega_mean") is None      # too few draws
    lone_outlier = [0.30] * 9 + [0.60]
    assert SN.mode_split(lone_outlier, "omega_mean") is None               # 1 draw is not a mode


def test_analyse_end_to_end_on_synthetic_draws():
    plan = {"T2_spin": SN.F.load_sequence(str(SN.CLP.SEQ_DIR / "T2_spin.yaml")),
            "T1_straight": SN.F.load_sequence(str(SN.CLP.SEQ_DIR / "T1_straight.yaml"))}
    scoring = {"T2_spin": ["omega_mean", "dyaw"], "T1_straight": ["v_ss", "dist"]}
    with tempfile.TemporaryDirectory() as tmp:
        out_dir = Path(tmp) / "noise"
        real_dir = Path(tmp) / "real"
        for rep in range(1, 4):                    # real: turn gain ~0.5, speed gain ~0.95
            for test in plan:
                write_track(real_dir / test / f"rep{rep}.csv",
                            synthetic_track(plan[test], 0.95 + 0.01 * rep, 0.5 + 0.01 * rep))
        # baseline sim: bistable spin (gain 0.4 or 0.8); calibrated: steady 0.5
        for set_name, turn_gains in (("baseline", [0.4] * 6 + [0.8] * 4), ("calibrated", [0.5] * 10)):
            for launch_number, turn_gain in enumerate(turn_gains, start=1):
                for test in plan:
                    write_track(out_dir / f"sim_{set_name}" / f"launch_{launch_number:02d}" / f"{test}.csv",
                                synthetic_track(plan[test], 1.0, turn_gain))
            for repeat_number in range(1, 4):
                for test in plan:
                    write_track(out_dir / f"sim_{set_name}" / "inlaunch" / f"{test}_r{repeat_number:02d}.csv",
                                synthetic_track(plan[test], 1.0, turn_gains[repeat_number]))
        args = argparse.Namespace(surface="test", real_from=[str(real_dir)], verify_results=None)
        sets = {"baseline": ({}, "min"), "calibrated": ({}, "average")}
        SN.analyse(out_dir, args, sets, plan, scoring, lambda *a: None)
        result = json.loads((out_dir / "noise.json").read_text())
        report = (out_dir / "report.md").read_text()
        assert (out_dir / "rms_per_draw.png").exists() and (out_dir / "feature_draws.png").exists()
    baseline_rms = result["rms"]["baseline"]["launch"]["per_draw"]
    calibrated_rms = result["rms"]["calibrated"]["launch"]["per_draw"]
    assert len(baseline_rms) == 10 and len(result["rms"]["calibrated"]["inlaunch"]["per_draw"]) == 3
    assert max(baseline_rms) - min(baseline_rms) > 1.0          # bistable spin moves the headline
    assert max(calibrated_rms) - min(calibrated_rms) < 1e-6      # deterministic set does not
    omega_row = next(row for row in result["features"]
                     if row["test"] == "T2_spin" and row["feature"] == "omega_mean")
    assert omega_row["sets"]["baseline"]["launch"]["modes"] is not None
    assert omega_row["sets"]["calibrated"]["launch"]["modes"] is None
    assert "T2_spin.omega_mean" in report and "Two-mode" in report
    assert "All draws scored as distributions" in report
    # the bistable baseline spin is penalised by the spread term, the steady set is not
    baseline_spread = result["rms"]["baseline"]["launch"]["distribution"]["parts_spread"]["T2_spin.omega_mean"]
    calibrated_spread = result["rms"]["calibrated"]["launch"]["distribution"]["parts_spread"]["T2_spin.omega_mean"]
    assert baseline_spread > 2.0 and baseline_spread > calibrated_spread
