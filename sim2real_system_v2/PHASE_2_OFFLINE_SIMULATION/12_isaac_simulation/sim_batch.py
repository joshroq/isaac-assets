#!/usr/bin/env python3
"""Evaluate a whole test battery in ONE Isaac launch (wraps optimize/sim_eval.run_trial).

A headless Isaac launch costs ~50 s before the first command; a test sequence is
~10 s. The loop evaluates several tests per parameter set, so it concatenates every
sequence of the battery (with a short idle gap between them), runs that once, and
splits the recorded track back into one CSV per test, re-timed to t=0 at the test's
own start. Features and path comparisons are start-relative, so the carried-over
position between tests does not matter.

    from sim_batch import run_battery
    csvs = run_battery(theta, {"T1_straight": steps1, "T2_spin": steps2}, workdir)

Isaac does not repeat itself (ROS command timing, stick-slip spins), so one run per test
is one draw from a distribution. run_battery_repeats drives the battery K times in the
same launch (test order shuffled per block so no test always follows the same one) and
returns K tracks per test:

    from sim_batch import run_battery_repeats
    csv_lists = run_battery_repeats(theta, plan, workdir, repeats=10)   # {test: [csv, ...]}
"""
from __future__ import annotations

import csv
import random
import sys
from pathlib import Path

SC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SC / "optimize"))

GAP_S = 1.5          # extra zero-command time between tests (sequences already end idle)


# Join the battery's command steps into one sequence with a GAP_S idle step after each
# test. With repeats > 1 the battery is laid down `repeats` times; when shuffle_seed is
# given, every block after the first uses its own shuffled test order. Returns
# (all steps, [(test name, repeat number from 1, start time, end time)]).
def concat(plan, repeats=1, shuffle_seed=None):
    """plan: {name: steps}. Returns (steps, [(name, repeat, t_start, t_end)])."""
    order_rng = random.Random(shuffle_seed)
    steps, test_spans, elapsed_s = [], [], 0.0
    for repeat_number in range(1, repeats + 1):
        test_names = list(plan)
        if shuffle_seed is not None and repeat_number > 1:
            order_rng.shuffle(test_names)
        for name in test_names:
            test_steps = plan[name]
            test_duration = sum(float(step["duration"]) for step in test_steps)
            test_spans.append((name, repeat_number, elapsed_s, elapsed_s + test_duration))
            steps.extend(dict(step) for step in test_steps)
            steps.append({"linear": 0.0, "angular": 0.0, "duration": GAP_S})
            elapsed_s += test_duration + GAP_S
    return steps, test_spans


# Cut the battery's (t, x, y, yaw) track CSV back into one CSV per test and repeat, each
# re-timed so the test starts at t = 0. A single-repeat battery keeps the historical file
# name <test>.csv; repeats are <test>_r01.csv, <test>_r02.csv, ...
# Returns {test name: [csv path per repeat, in repeat order]}.
def split(csv_path, spans, outdir):
    track_rows = []
    with open(csv_path) as csv_file:
        for row in csv.DictReader(csv_file):
            track_rows.append((float(row["t"]), float(row["x"]), float(row["y"]), float(row["yaw"])))
    is_repeated = any(repeat_number > 1 for _, repeat_number, _, _ in spans)
    test_csvs = {}
    # spans run block by block and the first block is in plan order, so the dict keeps the
    # plan's test order and each list comes out in repeat order
    for name, repeat_number, test_start, test_end in spans:
        file_name = f"{name}_r{repeat_number:02d}.csv" if is_repeated else f"{name}.csv"
        test_csv = Path(outdir) / file_name
        with open(test_csv, "w", newline="") as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(("t", "x", "y", "yaw"))
            for time_s, x, y, yaw in track_rows:
                if test_start - 1e-6 <= time_s <= test_end + 1e-6:
                    writer.writerow((f"{time_s - test_start:.4f}", x, y, yaw))
        test_csvs.setdefault(name, []).append(str(test_csv))
    return test_csvs


# One Isaac launch that drives the battery `repeats` times: concat -> sim_eval.run_trial
# -> split. The timeout allows 240 s of start-up plus 3x the total sequence time.
# Returns {test name: [csv path per repeat]}.
def run_battery_repeats(theta, plan, workdir, combine_mode="min", repeats=1, shuffle_seed=None,
                        timeout=None):
    """Run every sequence in `plan` `repeats` times under `theta` in one Isaac launch."""
    import sim_eval
    if repeats < 1:
        raise ValueError("repeats must be >= 1")
    workdir = Path(workdir)
    workdir.mkdir(parents=True, exist_ok=True)
    steps, test_spans = concat(plan, repeats, shuffle_seed)
    total_duration = sum(step["duration"] for step in steps)
    timeout = timeout or 240.0 + 3.0 * total_duration      # startup + (possibly slow) sim time
    battery_csv = sim_eval.run_trial(theta, steps, surface="battery", combine_mode=combine_mode,
                                     workdir=str(workdir), startup_timeout=timeout)
    return split(battery_csv, test_spans, workdir)


# One Isaac launch for the whole battery, run once. Returns {test name: csv path}
# (unchanged interface used by the closed loop and verify_params).
def run_battery(theta, plan, workdir, combine_mode="min", timeout=None):
    """Run every sequence in `plan` under `theta` in one Isaac launch -> {name: csv}."""
    csv_lists = run_battery_repeats(theta, plan, workdir, combine_mode, repeats=1, timeout=timeout)
    return {name: csv_paths[0] for name, csv_paths in csv_lists.items()}
