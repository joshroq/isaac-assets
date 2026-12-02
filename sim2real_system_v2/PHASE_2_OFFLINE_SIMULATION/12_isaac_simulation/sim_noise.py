#!/usr/bin/env python3
"""How much does Isaac disagree with ITSELF? (improvement plan item A1)

Every score the loop and verify_params report compares ONE Isaac run per test with the
mean of the real repeats. Isaac is not deterministic (ROS command timing, stick-slip
spins that land in one of two modes), so a single run is one draw from a distribution.
This script measures that distribution at fixed parameters:

  * K separate Isaac launches of the full battery per parameter set (the honest
    "independent draws"), and
  * one launch that drives the battery K times back to back (sim_batch.run_battery_repeats,
    test order shuffled per block) - the cheap way to get repeats, if it turns out to
    scatter like separate launches.

For every feature it reports the sim mean, sd, relative sd, a two-mode (bistability)
check and, against real trials, the rms z that EACH single draw would have reported -
i.e. how much the headline number moves from draw to draw. It also sets the measured sd
next to the fixed SIM_NOISE_REL guess the scorer uses today.

    source ros2env.sh
    python3 sim2real_calib/loop/sim_noise.py --surface concrete \\
        --calibrated sim2real_calib/surfaces/concrete_physics.yaml --combine-mode average \\
        --real-from sim2real_calib/real_runs/concrete_20261111_140923_from_v1/holdout \\
        --verify-results sim2real_calib/loop/runs/verify_20261112_082754/results.json
    # default parameters only, compared with every real repeat of the surface (pooled):
    python3 sim2real_calib/loop/sim_noise.py --surface concrete --sets baseline --in-launch 0 \\
        --real-from sim2real_calib/real_runs/concrete_20261111_140923_from_v1/fit \\
                    sim2real_calib/real_runs/concrete_20261111_140923_from_v1/holdout
    # long (~45 min per set for 10 launches; +~40 min for 10 in-launch repeats): run detached.
    # Re-running with --out <dir> resumes; --analyse-only rebuilds the report from disk.

The report scores the draws two ways: every SINGLE draw the way the loop always has
(closed_loop.score, one run vs the real mean), and all draws together as distributions
(optimize/dist_score.py: mean term + spread term).

Output (the sim side of the v2 split, a reusable "sim dataset" next to real_runs/):
sim_runs/<surface>_<stamp>/ with sim_<set>/launch_NN/, sim_<set>/inlaunch/, noise.json,
report.md, rms_per_draw.png, feature_draws.png, simnoise.log.
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/loop/sim_noise.py"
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
import statistics
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import closed_loop as CLP            # noqa: E402  (shares the loop's machinery)
from closed_loop import F, CAL, DS   # noqa: E402
import sim_batch                     # noqa: E402
import verify_params as VP           # noqa: E402

ALL_TESTS = ["T1_straight", "T2_spin", "T3_speed_sweep", "T3b_top_speed", "T4_arc", "T5_stop",
             "T6_spin_sweep", "R1_straight_fb", "R2_spin_rates", "R3_arcs_slow", "R4_arcs_fast",
             "R5_nav_pattern"]
SET_COLORS = {"baseline": "#257de0", "calibrated": "#f47230"}   # validated pair (dataviz)
SET_MARKERS = {"baseline": "o", "calibrated": "s"}             # second encoding besides colour
REAL_INK = "#4a4a4a"
MIN_MODE_FRACTION = 0.2      # a "mode" needs at least this share of the draws (and >= 2)
MODE_GAP_FACTOR = 3.0        # gap between modes must exceed this x the within-mode sd


# ───────────────────────────── running the draws ─────────────────────────────
# The parameter sets to measure: name -> (full theta, friction combine mode). Same
# loading rules as verify_params, so the numbers are comparable with its reports.
def parameter_sets(args, measured):
    sets = {}
    if "baseline" in args.sets:
        sets["baseline"] = (VP.load_theta(args.baseline, args.surface, measured), args.baseline_combine)
    if "calibrated" in args.sets:
        sets["calibrated"] = (VP.load_theta(args.calibrated, args.surface, measured), args.combine_mode)
    return sets


# True when a launch directory already holds every test's track (so a resumed run
# skips it). Single-repeat launches write <test>.csv, repeated ones <test>_rNN.csv.
def launch_complete(run_dir, plan, repeats):
    if repeats == 1:
        expected = [run_dir / f"{test}.csv" for test in plan]
    else:
        expected = [run_dir / f"{test}_r{repeat:02d}.csv" for test in plan for repeat in range(1, repeats + 1)]
    return all(path.exists() and path.stat().st_size > 20 for path in expected)


# Run one battery launch into run_dir unless it is already there; one retry on a
# failed launch. Returns True when the launch's tracks are on disk.
def run_launch(theta, combine_mode, plan, run_dir, repeats, shuffle_seed, log):
    if launch_complete(run_dir, plan, repeats):
        log(f"[sim] {run_dir.relative_to(run_dir.parents[1])}: already complete, skipped")
        return True
    for attempt in (1, 2):
        try:
            log(f"[sim] {run_dir.relative_to(run_dir.parents[1])}: launching "
                f"({repeats} battery repeat(s), attempt {attempt})")
            sim_batch.run_battery_repeats(theta, plan, run_dir, combine_mode, repeats=repeats,
                                          shuffle_seed=shuffle_seed)
            return True
        except Exception as exc:
            log(f"[sim] launch failed: {exc}")
    return False


# All Isaac work: per set, K separate launches, then one launch with K in-launch repeats.
def run_all_draws(sets, plan, args, out_dir, log):
    for set_name, (theta, combine_mode) in sets.items():
        set_dir = out_dir / f"sim_{set_name}"
        for launch_number in range(1, args.launches + 1):
            run_launch(theta, combine_mode, plan, set_dir / f"launch_{launch_number:02d}", 1, None, log)
        if args.in_launch > 1:                         # blocks: a crash late on loses one block only
            for block in range(1, args.in_launch_blocks + 1):
                block_dir = set_dir / ("inlaunch" if args.in_launch_blocks == 1 else f"inlaunch_{block:02d}")
                run_launch(theta, combine_mode, plan, block_dir, args.in_launch, args.shuffle_seed + block - 1, log)


# ───────────────────────────── features per draw ─────────────────────────────
# Features of every draw found on disk for one set, as two lists of draws
# (separate launches, in-launch repeats); each draw is {test: {feature: value}}.
def load_draws(set_dir, plan):
    launch_draws = []
    for launch_dir in sorted(set_dir.glob("launch_*")):
        if launch_complete(launch_dir, plan, 1):
            launch_draws.append({test: F.extract(*F.load_csv(str(launch_dir / f"{test}.csv")), plan[test])
                                 for test in plan})
    in_launch_draws = []
    for in_launch_dir in sorted(set_dir.glob("inlaunch*")):          # inlaunch/ or inlaunch_NN/ blocks
        repeat_number = 1
        while all((in_launch_dir / f"{test}_r{repeat_number:02d}.csv").exists() for test in plan):
            in_launch_draws.append({test: F.extract(*F.load_csv(str(in_launch_dir / f"{test}_r{repeat_number:02d}.csv")),
                                                    plan[test]) for test in plan})
            repeat_number += 1
    return launch_draws, in_launch_draws


# Values of one test.feature across a list of draws (draws missing it are skipped).
def feature_values(draws, test, feature):
    values = [draw.get(test, {}).get(feature) for draw in draws]
    return [float(value) for value in values if value is not None and np.isfinite(value)]


# The noise floor features.aggregate puts under a feature's sigma (2 % of the mean or
# the absolute floor for signed per-step features): differences below it are noise.
def sigma_floor(feature, mean):
    floor_key = feature.split("_k")[0] + "_k" if "_k" in feature else feature
    return max(0.02 * abs(mean), F.ABS_SIGMA_FLOOR.get(floor_key, 1e-3))


# Two-mode check: split the sorted values at their widest gap; call it bistable when
# both sides hold >= MIN_MODE_FRACTION of the draws (and >= 2) and the gap is wider
# than MODE_GAP_FACTOR x the larger within-side sd (and the feature's noise floor).
# Returns None (one mode / too few draws) or the two modes' means and shares.
def mode_split(values, feature):
    if len(values) < 5:
        return None
    sorted_values = sorted(values)
    minimum_side = max(2, math.ceil(MIN_MODE_FRACTION * len(values)))
    best_split = None
    for split_index in range(minimum_side - 1, len(values) - minimum_side):
        low_side, high_side = sorted_values[:split_index + 1], sorted_values[split_index + 1:]
        gap = high_side[0] - low_side[-1]
        within_sd = max(statistics.stdev(low_side), statistics.stdev(high_side),
                        sigma_floor(feature, statistics.mean(values)))
        if gap > MODE_GAP_FACTOR * within_sd and (best_split is None or gap > best_split["gap"]):
            best_split = {"gap": gap, "low_mean": statistics.mean(low_side),
                          "high_mean": statistics.mean(high_side),
                          "low_share": len(low_side) / len(values), "high_share": len(high_side) / len(values)}
    return best_split


# Summary numbers of one feature's draws: n, mean, sd, relative sd and the mode check.
def describe(values, feature):
    if not values:
        return None
    mean = statistics.mean(values)
    sd = statistics.stdev(values) if len(values) > 1 else 0.0
    return {"n": len(values), "mean": mean, "sd": sd,
            "rel_sd": sd / abs(mean) if abs(mean) > 1e-9 else None,
            "min": min(values), "max": max(values), "modes": mode_split(values, feature),
            "values": values}


# Real targets (mean / sigma / n per scored feature) from one or more recorded real
# trial folders (<dir>/<test>/rep*.csv); the repeats of every folder are pooled. None
# when no folder is given.
def real_targets(real_dirs, plan, scoring, log):
    if not real_dirs:
        return None
    pooled_trials = {test: [] for test in plan}
    for real_dir in real_dirs:
        for test, trials in CLP.load_real_from(real_dir, plan).items():
            pooled_trials[test] += trials
    for test, trials in pooled_trials.items():
        log(f"[real] {test}: {len(trials)} repeat(s)")
    return CLP.build_targets({test: trials for test, trials in pooled_trials.items() if trials}, plan, scoring, log)


# The loop_config.yaml a real folder was recorded with: a v2 dataset keeps it in
# <dataset>/rig/, a v1 session in <session>/ (two levels above iter_NN/real). None if absent.
def recorded_config(real_dir):
    real_path = Path(real_dir).resolve()
    for candidate in (real_path.parent / "rig" / "loop_config.yaml", real_path.parents[1] / "loop_config.yaml"):
        if candidate.exists():
            return candidate
    return None


# rms z of every single draw, scored exactly like the loop does today (closed_loop.score),
# the rms z of the draws' MEAN features, and all draws scored together as distributions
# (dist_score). Returns {"per_draw": [...], "of_mean": x, "distribution": {...}}.
def rms_of_draws(draws, targets):
    if not draws or not targets:
        return None
    per_draw = []
    for draw in draws:
        loss, feature_count, _ = CLP.score(draw, targets)
        per_draw.append(math.sqrt(loss / max(feature_count, 1)))
    mean_features = {}
    for test in targets:
        names = set().union(*[set(draw.get(test, {})) for draw in draws])
        mean_features[test] = {}
        for name in names:
            values = feature_values(draws, test, name)
            if values:
                mean_features[test][name] = statistics.mean(values)
    loss, feature_count, _ = CLP.score(mean_features, targets)
    distribution = DS.score({test: [draw.get(test, {}) for draw in draws] for test in targets}, targets)
    return {"per_draw": per_draw, "of_mean": math.sqrt(loss / max(feature_count, 1)),
            "distribution": {key: distribution[key] for key in
                             ("rms", "rms_mean", "rms_spread", "rms_spread_penalised", "spread_sides",
                              "per_test", "parts_mean", "parts_spread", "parts_welch", "missing")}}


# Per scored feature and set: sim stats over separate launches and in-launch repeats,
# the real target, and the sd the scorer currently ASSUMES (SIM_NOISE_REL x |real mean|).
def feature_table(all_draws, plan, scoring, targets):
    rows = []
    every_draw = [draw for launch_draws, in_launch_draws in all_draws.values()
                  for draw in launch_draws + in_launch_draws]
    for test in plan:
        names = sorted(set().union(set(), *[set(draw.get(test, {})) for draw in every_draw]))
        for feature in names:
            if not CLP.is_scored(feature, scoring.get(test, [])):
                continue
            real = (targets or {}).get(test, {}).get("features", {}).get(feature)
            row = {"test": test, "feature": feature, "real": real,
                   "assumed_sim_sd": CAL._sim_noise(feature) * abs(real["mean"]) if real else None,
                   "sets": {}}
            for set_name, (launch_draws, in_launch_draws) in all_draws.items():
                row["sets"][set_name] = {"launch": describe(feature_values(launch_draws, test, feature), feature),
                                         "inlaunch": describe(feature_values(in_launch_draws, test, feature), feature)}
            rows.append(row)
    return rows


# ───────────────────────────── report ─────────────────────────────
# Number formatting helpers for the report tables.
def fmt(value, digits=4):
    return "–" if value is None or (isinstance(value, float) and not np.isfinite(value)) else f"{value:.{digits}g}"


# Text for a mode split ("0.21 (60 %) | 0.41 (40 %)") or "" for one mode.
def modes_text(stats):
    if not stats or not stats["modes"]:
        return ""
    modes = stats["modes"]
    return (f"{modes['low_mean']:.3g} ({modes['low_share']:.0%}) / "
            f"{modes['high_mean']:.3g} ({modes['high_share']:.0%})")


# report.md: what was run, rms z spread per set, bistable features, and the full
# per-feature table (measured sim sd vs real sd vs the sd the scorer assumes).
def write_report(out_dir, args, sets, rms, rows, verify_rms):
    lines = [f"# Isaac run-to-run noise — {args.surface}", "",
             f"{datetime.datetime.now():%Y-%m-%d %H:%M} · improvement plan item A1 "
             f"(`docs/IMPROVEMENT_PLAN.md`)", "",
             "Per parameter set: separate launches of the full battery, plus one launch that "
             "drives the battery repeatedly (shuffled test order per block). Real targets "
             "(repeats pooled): " + (", ".join(f"`{path}`" for path in args.real_from) if args.real_from else "none")
             + ".", ""]
    lines += ["## How much the headline rms z moves between single sim runs", "",
              "Each sim draw scored exactly like `closed_loop.score` (one run vs the real mean).", "",
              "| set | combine | draws | rms z min | median | max | rms z of the draws' mean | "
              "verify report (single run) |", "|---|---|---|---|---|---|---|---|"]
    for set_name, (_, combine_mode) in sets.items():
        for kind in ("launch", "inlaunch"):
            entry = (rms.get(set_name) or {}).get(kind)
            if not entry:
                continue
            per_draw = entry["per_draw"]
            label = "separate launches" if kind == "launch" else "in-launch repeats"
            lines.append(f"| {set_name} ({label}) | {combine_mode} | {len(per_draw)} | {min(per_draw):.2f} | "
                         f"{statistics.median(per_draw):.2f} | {max(per_draw):.2f} | {entry['of_mean']:.2f} | "
                         f"{fmt((verify_rms or {}).get(set_name), 3)} |")
    lines += ["", "## All draws scored as distributions (optimize/dist_score.py)", "",
              "mean z = (sim mean − real mean) / pooled sd; spread z = log(sim sd / real sd) over its "
              "sampling error (needs ≥ 2 real repeats), signed: > 0 the sim varies MORE than the rover, "
              "< 0 it is more consistent. The loss penalises spread one-sided (only > 0; "
              "`dist_score` spread_sides='upper'); rms (loss) is over all terms incl. missing features at 5σ.", "",
              "| set | draws | rms (loss) | rms mean z | rms spread z (both directions) | "
              "rms spread z (penalised: sim more variable) | missing |", "|---|---|---|---|---|---|---|"]
    for set_name in sets:
        for kind, label in (("launch", "separate launches"), ("inlaunch", "in-launch repeats")):
            entry = (rms.get(set_name) or {}).get(kind)
            if not entry:
                continue
            distribution = entry["distribution"]
            lines.append(f"| {set_name} ({label}) | {len(entry['per_draw'])} | {distribution['rms']:.2f} | "
                         f"{distribution['rms_mean']:.2f} | {fmt(distribution['rms_spread'], 3)} | "
                         f"{fmt(distribution.get('rms_spread_penalised'), 3)} | {len(distribution['missing'])} |")
    per_test_sets = [(set_name, (rms.get(set_name) or {}).get("launch")) for set_name in sets]
    per_test_sets = [(set_name, entry) for set_name, entry in per_test_sets if entry]
    if per_test_sets:
        lines += ["", "Per test (separate launches): rms mean z / rms spread z (both directions) / "
                  "rms spread z (penalised)", "",
                  "| test | " + " | ".join(set_name for set_name, _ in per_test_sets) + " |",
                  "|---|" + "---|" * len(per_test_sets)]
        for test in per_test_sets[0][1]["distribution"]["per_test"]:
            cells = []
            for _, entry in per_test_sets:
                per_test = entry["distribution"]["per_test"].get(test, {})
                cells.append(f"{fmt(per_test.get('rms_mean'), 3)} / {fmt(per_test.get('rms_spread'), 3)} / "
                             f"{fmt(per_test.get('rms_spread_penalised'), 3)}")
            lines.append(f"| {test} | " + " | ".join(cells) + " |")
    bistable = [(row, set_name) for row in rows for set_name, by_kind in row["sets"].items()
                if (by_kind["launch"] and by_kind["launch"]["modes"]) or (by_kind["inlaunch"] and by_kind["inlaunch"]["modes"])]
    lines += ["", "## Two-mode (bistable) features", "",
              f"Widest gap between sorted draws > {MODE_GAP_FACTOR:g}× the within-mode sd, each mode "
              f"≥ {MIN_MODE_FRACTION:.0%} of draws. A single run of these lands in either mode.", ""]
    if bistable:
        lines += ["| feature | set | separate launches: mode means (share) | in-launch: mode means (share) | real mean |",
                  "|---|---|---|---|---|"]
        for row, set_name in bistable:
            by_kind = row["sets"][set_name]
            lines.append(f"| {row['test']}.{row['feature']} | {set_name} | {modes_text(by_kind['launch'])} | "
                         f"{modes_text(by_kind['inlaunch'])} | {fmt(row['real']['mean'] if row['real'] else None)} |")
    else:
        lines.append("None found.")
    lines += ["", "## Per feature", "",
              "sd L = sd over separate launches, sd I = sd over in-launch repeats, "
              "assumed = the sim sd today's scorer assumes (`SIM_NOISE_REL` × |real mean|; "
              "0 = not in the table).", ""]
    header = "| test.feature | real mean ± sd (n) | assumed sim sd |"
    divider = "|---|---|---|"
    for set_name in sets:
        header += f" {set_name} mean | sd L | sd I |"
        divider += "---|---|---|"
    lines += [header, divider]
    for row in rows:
        real = row["real"]
        line = (f"| {row['test']}.{row['feature']} | "
                + (f"{real['mean']:.4g} ± {real['sigma']:.3g} ({real['n']})" if real else "–")
                + f" | {fmt(row['assumed_sim_sd'], 3)} |")
        for set_name in sets:
            launch_stats, in_launch_stats = row["sets"][set_name]["launch"], row["sets"][set_name]["inlaunch"]
            line += (f" {fmt(launch_stats['mean'] if launch_stats else None)} | "
                     f"{fmt(launch_stats['sd'] if launch_stats else None, 3)} | "
                     f"{fmt(in_launch_stats['sd'] if in_launch_stats else None, 3)} |")
        lines.append(line)
    lines += ["", "Figures: `rms_per_draw.png` (rms z of every single draw), "
              "`feature_draws.png` (draws of the noisiest / bistable features vs the real spread)."]
    (out_dir / "report.md").write_text("\n".join(lines) + "\n")


# rms_per_draw.png: one dot per single-draw rms z, per set and draw kind, with the
# rms z of the draws' mean and the old single-run verify value marked.
def plot_rms(out_dir, rms, verify_rms):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axis = plt.subplots(figsize=(7, 4.2), dpi=140)
    rng = np.random.default_rng(0)
    tick_positions, tick_labels = [], []
    for position, (set_name, by_kind) in enumerate(rms.items()):
        for offset, kind, label in ((-0.17, "launch", "separate launches"), (0.17, "inlaunch", "in-launch repeats")):
            entry = by_kind.get(kind)
            if not entry:
                continue
            x_center = position + offset
            jitter = rng.uniform(-0.05, 0.05, len(entry["per_draw"]))
            axis.scatter(x_center + jitter, entry["per_draw"], s=28, color=SET_COLORS.get(set_name, REAL_INK),
                         marker=SET_MARKERS.get(set_name, "o"), edgecolor="white", linewidth=0.8, zorder=3)
            axis.hlines(entry["of_mean"], x_center - 0.12, x_center + 0.12, color=REAL_INK, linewidth=2, zorder=4)
            tick_positions.append(x_center)
            tick_labels.append(f"{set_name}\n{label}")
        if verify_rms and set_name in verify_rms:
            axis.scatter([position], [verify_rms[set_name]], marker="x", s=60, color=REAL_INK, zorder=5)
            axis.annotate("verify report", (position, verify_rms[set_name]), xytext=(6, 4),
                          textcoords="offset points", fontsize=8, color=REAL_INK)
    axis.set_xticks(tick_positions, tick_labels, fontsize=8)
    axis.set_ylabel("rms z of one sim draw vs real mean")
    axis.set_title("How much the rms z headline moves between single Isaac runs\n"
                   "(dots = draws, bar = rms z of the draws' mean, × = value in the verify report)", fontsize=9)
    axis.grid(axis="y", color="#e6e6e6", linewidth=0.8)
    axis.set_axisbelow(True)
    for spine in ("top", "right"):
        axis.spines[spine].set_visible(False)
    figure.tight_layout()
    figure.savefig(out_dir / "rms_per_draw.png")
    plt.close(figure)


# feature_draws.png: small multiples of the features that matter most for the noise
# question - bistable ones first, then the largest sim sd relative to the real sd. Each
# panel: every draw (both kinds pooled) per set, and the real mean ± sd as a grey band.
def plot_features(out_dir, rows, sets, max_panels=12):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # rank: bistable first, then sim sd / real sd
    def priority(row):
        is_bistable = any(stats and stats["modes"] for by_kind in row["sets"].values() for stats in by_kind.values())
        ratios = [stats["sd"] / row["real"]["sigma"] for by_kind in row["sets"].values() for stats in by_kind.values()
                  if stats and row["real"] and row["real"]["sigma"] > 0]
        return (is_bistable, max(ratios) if ratios else 0.0)

    chosen = sorted(rows, key=priority, reverse=True)[:max_panels]
    if not chosen:
        return
    columns = 4
    row_count = math.ceil(len(chosen) / columns)
    figure, axes = plt.subplots(row_count, columns, figsize=(3.0 * columns, 2.5 * row_count), dpi=130, squeeze=False)
    rng = np.random.default_rng(1)
    for panel_axis, row in zip(axes.flat, chosen):
        if row["real"]:
            real_mean, real_sd = row["real"]["mean"], row["real"]["sigma"]
            panel_axis.axhspan(real_mean - real_sd, real_mean + real_sd, color="#d9d9d9", zorder=1)
            panel_axis.axhline(real_mean, color=REAL_INK, linewidth=1.2, zorder=2)
        for position, set_name in enumerate(sets):
            values = []
            for stats in row["sets"][set_name].values():
                if stats:
                    values += stats["values"]
            jitter = rng.uniform(-0.12, 0.12, len(values))
            panel_axis.scatter(position + jitter, values, s=18, color=SET_COLORS.get(set_name, REAL_INK),
                               marker=SET_MARKERS.get(set_name, "o"), edgecolor="white", linewidth=0.6, zorder=3)
        panel_axis.set_xticks(range(len(sets)), list(sets), fontsize=7)
        panel_axis.set_xlim(-0.6, len(sets) - 0.4)
        panel_axis.set_title(f"{row['test']}.{row['feature']}", fontsize=8)
        panel_axis.tick_params(axis="y", labelsize=7)
        for spine in ("top", "right"):
            panel_axis.spines[spine].set_visible(False)
    for unused_axis in list(axes.flat)[len(chosen):]:
        unused_axis.axis("off")
    figure.suptitle("Sim draws per feature (dots) vs real mean ± sd (grey band); "
                    "bistable and noisiest features first", fontsize=9)
    figure.tight_layout()
    figure.savefig(out_dir / "feature_draws.png")
    plt.close(figure)


# Rebuild noise.json, report.md and both figures from the draws on disk.
def analyse(out_dir, args, sets, plan, scoring, log):
    targets = real_targets(args.real_from, plan, scoring, log)
    draws_root = Path(getattr(args, "sim_from", None) or out_dir)
    all_draws = {set_name: load_draws(draws_root / f"sim_{set_name}", plan) for set_name in sets}
    if draws_root != out_dir:
        log(f"[analyse] sim draws read from {draws_root}")
    for set_name, (launch_draws, in_launch_draws) in all_draws.items():
        log(f"[analyse] {set_name}: {len(launch_draws)} separate-launch draws, {len(in_launch_draws)} in-launch draws")
    rms = {set_name: {"launch": rms_of_draws(launch_draws, targets), "inlaunch": rms_of_draws(in_launch_draws, targets)}
           for set_name, (launch_draws, in_launch_draws) in all_draws.items()}
    rows = feature_table(all_draws, plan, scoring, targets)
    verify_rms = None
    if args.verify_results:
        verify_doc = json.loads(Path(args.verify_results).read_text())
        verify_rms = {set_name: verify_doc[set_name]["rms_z"] for set_name in sets if set_name in verify_doc}
    (out_dir / "noise.json").write_text(json.dumps(
        {"surface": args.surface, "real_from": args.real_from, "rms": rms, "features": rows,
         "verify_rms": verify_rms}, indent=1, default=float))
    write_report(out_dir, args, sets, rms, rows, verify_rms)
    if targets:
        plot_rms(out_dir, rms, verify_rms)
    plot_features(out_dir, rows, sets)
    log(f"[analyse] report {out_dir / 'report.md'}")


# Parse arguments, run (or resume) every Isaac draw, then analyse.
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--surface", default="concrete")
    parser.add_argument("--sets", default="baseline,calibrated", help="comma list of baseline,calibrated")
    parser.add_argument("--baseline", default="baseline", help="'baseline' (schema start) or a yaml")
    parser.add_argument("--calibrated", help="calibrated surfaces/*.yaml (needed for the calibrated set)")
    parser.add_argument("--combine-mode", default="min", choices=["min", "average", "multiply"],
                        help="friction combine mode of the CALIBRATED set (the one it was fitted with)")
    parser.add_argument("--baseline-combine", default="min", choices=["min", "average", "multiply"])
    parser.add_argument("--tests", default=",".join(ALL_TESTS))
    parser.add_argument("--launches", type=int, default=10, help="separate Isaac launches per set")
    parser.add_argument("--in-launch", type=int, default=10, help="battery repeats inside one launch (0/1 = skip)")
    parser.add_argument("--in-launch-blocks", type=int, default=1,
                        help="that many launches of --in-launch repeats each (e.g. 4 x 5 = 20 draws)")
    parser.add_argument("--shuffle-seed", type=int, default=0, help="test-order shuffle for in-launch blocks")
    parser.add_argument("--real-from", nargs="+", help="recorded real trial folder(s) (<dataset>/fit, "
                                                    "<dataset>/holdout, <iter>/real); repeats are pooled")
    parser.add_argument("--config", help="loop_config.yaml whose scoring to use (default: the real "
                                         "session's snapshot, else the live loop_config.yaml)")
    parser.add_argument("--verify-results", help="a verify_*/results.json to mark its single-run rms z")
    parser.add_argument("--out", help="output dir (an existing one resumes)")
    parser.add_argument("--analyse-only", action="store_true", help="no Isaac: rebuild the report from disk")
    parser.add_argument("--sim-from", help="score the draws of an EXISTING sim dataset (sim_runs/<dir>) "
                                           "against these real trials; implies --analyse-only. E.g. "
                                           "light_carpet real vs the carpet default-parameter draws")
    args = parser.parse_args()
    args.sets = [name.strip() for name in args.sets.split(",") if name.strip()]
    if "calibrated" in args.sets and not args.calibrated:
        parser.error("--calibrated is required for the calibrated set")

    out_dir = (Path(args.out) if args.out else
               CLP.SC / "sim_runs" / f"{args.surface}_{'_'.join(args.sets)}_{datetime.datetime.now():%Y%m%d_%H%M%S}")
    out_dir.mkdir(parents=True, exist_ok=True)
    log = CLP.Log(out_dir / "simnoise.log")
    (out_dir / "args.json").write_text(json.dumps(vars(args), indent=1))

    config_path = Path(args.config) if args.config else None
    if config_path is None and args.real_from:
        config_path = recorded_config(args.real_from[0])
    config = CLP.load_config(str(config_path or CLP.CONFIG))
    log(f"[noise] scoring from {config_path or CLP.CONFIG}")
    plan = {stem: F.load_sequence(str(path)) for stem, path in
            (CLP.resolve_test(name.strip()) for name in args.tests.split(",") if name.strip())}
    scoring = {test: config["scoring"].get(test, []) for test in plan}
    measured = CAL.load_measured(str(CLP.SC / "optimize" / "measured.yaml"))
    sets = parameter_sets(args, measured)
    for set_name, (theta, combine_mode) in sets.items():
        log(f"[noise] set {set_name}: combine {combine_mode}, "
            + ", ".join(f"{key}={theta[key]:.4g}" for key in CLP.C.OPTIMISABLE))

    if args.sim_from:
        args.analyse_only = True
    if not args.analyse_only:
        run_all_draws(sets, plan, args, out_dir, log)
    analyse(out_dir, args, sets, plan, scoring, log)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
