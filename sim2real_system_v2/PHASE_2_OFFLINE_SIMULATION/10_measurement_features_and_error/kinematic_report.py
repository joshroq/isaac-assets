#!/usr/bin/env python3
"""Real vs sim in KINEMATIC terms (PHASE2_PLAN.md P2-2 "the gap before calibration", and the
before / after comparison of P2-7). No rover, no Isaac: it reads stored tracks.

For every K test and every sim set given: the k_* descriptors (optimize/kinematics.py) of
every real trial and every sim run, scored as distributions (optimize/dist_score.py):

  * per descriptor: real mean +- sd (n), sim mean +- sd (n), mean z (sim - real in pooled sd),
    spread z (log sd ratio, > 0 = sim more variable), Welch z (|z| < 2: not distinguishable)
  * the turning-centre (ICR) fit per test: chi = (y_L - y_R) / track, offset, sideways slip
  * figures: speed gain vs commanded speed and yaw gain vs commanded turn rate (K01, K02),
    yaw / speed gain vs arc curvature at three speeds (K03-K05), start delays and stops,
    and the rms mean z of every test
  * tests whose recorded command sequence differs from the current one are listed, not
    compared (the sim drives the current sequences)

    python3 optimize/kinematic_report.py --real real_runs/<dataset> \\
        --sim default=sim_runs/<surface>_defaults_K_<stamp>/sim_baseline \\
        [--sim calibrated=sim_runs/<...>/sim_baseline] [--sets fit,holdout] [--out DIR]

Output: <out>/report.md, kinematic_report.json, gains.png, arcs.png, transients.png, z_by_test.png
(default <out> = <dataset>/kinematic_report).
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/optimize/kinematic_report.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import datetime
import glob
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SC = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(SC / "real_trials"))
import dataset as D          # noqa: E402
import dist_score as DS      # noqa: E402
import features as F         # noqa: E402
import kinematics as K       # noqa: E402

REAL_INK = "#4a4a4a"
SET_COLOURS = ["#257de0", "#f47230"]      # validated categorical pair (dataviz): sim set 1, 2
SET_MARKERS = ["o", "s"]
GRID = "#e6e6e6"
ICR_KEYS = ["k_icr_chi", "k_icr_off", "k_icr_xv", "k_icr_yl", "k_icr_yr", "k_icr_res"]


# ───────────────────────────── loading ─────────────────────────────
# Descriptors (k_* only) of one track CSV driven with `steps`.
def track_descriptors(csv_path, steps):
    t, x, y, yaw = F.load_csv(str(csv_path))
    return {name: value for name, value in K.descriptors(t, x, y, yaw, steps).items() if np.isfinite(value)}


# Real trials of a dataset: {test: [descriptors per trial]} for the given sets, plus the
# tests whose recorded sequence differs from the current one ({test: reason}).
def real_descriptors(session_dir, sets):
    manifest = D.load_manifest(session_dir)
    by_test, skipped = {}, {}
    for test in manifest["tests"]:
        recorded_path = session_dir / "rig" / "sequences" / f"{test}.yaml"
        current_path = D.SEQ_DIR / f"{test}.yaml"
        recorded = D.load_steps(recorded_path if recorded_path.exists() else current_path)
        if current_path.exists() and D.load_steps(current_path) != recorded:
            skipped[test] = "recorded with an older command sequence than the sim drives"
            continue
        for set_name in sets:
            for rep in D.recorded_reps(session_dir, set_name, test):
                by_test.setdefault(test, []).append(
                    track_descriptors(D.trial_files(session_dir, set_name, test, rep)["csv"], recorded))
    return by_test, skipped


# Sim runs under a folder: {test: [descriptors per run]} (<test>.csv / <test>_rNN.csv,
# searched recursively: sim_noise launch_NN/ and inlaunch*/ layouts, verify dirs).
def sim_descriptors(sim_dir, tests):
    by_test = {}
    for test in tests:
        steps = D.load_steps(D.SEQ_DIR / f"{test}.yaml")
        paths = sorted(set(glob.glob(f"{sim_dir}/**/{test}.csv", recursive=True)
                           + glob.glob(f"{sim_dir}/**/{test}_r[0-9][0-9].csv", recursive=True)))
        by_test[test] = [track_descriptors(path, steps) for path in paths]
    return by_test


# ───────────────────────────── statistics ─────────────────────────────
# {descriptor: (mean, sd, n)} of a list of descriptor dicts.
def summary(runs):
    return {name: stats for name, stats in DS.summarize(runs).items()}


# Real targets in the closed_loop format, for dist_score.
def targets_of(real_by_test):
    targets = {}
    for test, runs in real_by_test.items():
        stats = summary(runs)
        targets[test] = {"features": {name: {"mean": mean, "sigma": sd, "n": count}
                                      for name, (mean, sd, count) in stats.items()}}
    return targets


# Command level of a descriptor group label -> (kind, speed, rate_or_curvature) or None.
#   tr0.30 -> ("tr", 0.30, None)   rot0.80 -> ("rot", None, 0.80)   arc0.12k+1.5 -> ("arc", 0.12, 1.5)
def parse_group(group):
    match = re.fullmatch(r"(tr|crawl)(\d+\.\d+)", group)
    if match:
        return ("tr", float(match.group(2)), None)
    match = re.fullmatch(r"rot(\d+\.\d+)", group)
    if match:
        return ("rot", None, float(match.group(1)))
    match = re.fullmatch(r"arc(\d+\.\d+)k([+-]\d+\.\d+)", group)
    if match:
        return ("arc", float(match.group(1)), float(match.group(2)))
    return None


# ───────────────────────────── figures ─────────────────────────────
# Shared axis styling (recessive grid, no top/right spines).
def style(axis, xlabel, ylabel, title):
    axis.set_xlabel(xlabel)
    axis.set_ylabel(ylabel)
    axis.set_title(title, fontsize=10)
    axis.grid(color=GRID, linewidth=0.8)
    axis.set_axisbelow(True)
    for spine in ("top", "right"):
        axis.spines[spine].set_visible(False)


# Legend with each label once (series drawn in two calls share their names).
def legend_unique(axis):
    handles, labels = axis.get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    if unique:
        axis.legend(unique.values(), unique.keys(), fontsize=8, frameon=False)


# Mean +- sd of one descriptor in a test, per data source, as error-bar points over x.
def plot_series(axis, test, quantity, real_by_test, sims, x_of_group, offset=0.0, real_label="real"):
    sources = [(real_label, real_by_test, REAL_INK, "D")] + [
        (name, runs, SET_COLOURS[index % 2], SET_MARKERS[index % 2]) for index, (name, runs) in enumerate(sims.items())]
    for source_index, (label, by_test, colour, marker) in enumerate(sources):
        points = []
        for name, (mean, sd, count) in summary(by_test.get(test, [])).items():
            if not name.startswith(f"{quantity}@"):
                continue
            x_value = x_of_group(name.split("@", 1)[1])
            if x_value is not None:
                points.append((x_value, mean, sd))
        if not points:
            continue
        points.sort()
        xs, means, sds = (np.array(column) for column in zip(*points))
        shift = (source_index - (len(sources) - 1) / 2) * offset
        axis.errorbar(xs + shift, means, yerr=sds, color=colour, marker=marker, markersize=6,
                      linewidth=1.6, capsize=3, label=label, markeredgecolor="white")


# gains.png: K01 speed gain vs commanded speed, K02 yaw gain vs commanded turn rate.
def plot_gains(out_path, real_by_test, sims):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(1, 2, figsize=(11, 4.2), dpi=140)

    # x of a translation / rotation group (command level), else None.
    def speed_of(group):
        parsed = parse_group(group)
        return parsed[1] if parsed and parsed[0] == "tr" else None

    def rate_of(group):
        parsed = parse_group(group)
        return parsed[2] if parsed and parsed[0] == "rot" else None

    plot_series(axes[0], "K01_translation_sweep", "k_vgain", real_by_test, sims, speed_of, 0.006)
    plot_series(axes[0], "K09_low_speed_deadband", "k_vgain", real_by_test, sims, speed_of, 0.006,
                real_label="real (crawl, K09)")
    axes[0].axhline(1.0, color=GRID, linewidth=1.5, zorder=0)
    style(axes[0], "commanded speed [m/s]", "achieved / commanded speed", "Straight driving (K01; crawl < 0.1 m/s: K09)")
    plot_series(axes[1], "K02_rotation_sweep", "k_wgain", real_by_test, sims, rate_of, 0.015)
    axes[1].axhline(1.0, color=GRID, linewidth=1.5, zorder=0)
    style(axes[1], "commanded turn rate [rad/s]", "achieved / commanded yaw rate", "Turning in place (K02)")
    for axis in axes:
        legend_unique(axis)
    figure.suptitle("Command -> response gains: real (mean +- sd over trials) vs sim (over runs)", fontsize=10)
    figure.tight_layout()
    figure.savefig(out_path)
    plt.close(figure)


# arcs.png: yaw gain (top) and speed gain (bottom) vs signed curvature, K03 / K04 / K05.
def plot_arcs(out_path, real_by_test, sims):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tests = [("K03_arc_sweep_slow", "0.12 m/s"), ("K04_arc_sweep_mid", "0.26 m/s"), ("K05_arc_sweep_fast", "0.50 m/s")]
    figure, axes = plt.subplots(2, 3, figsize=(13, 6.4), dpi=140, sharey="row")

    # Signed curvature of an arc group, else None.
    def curvature_of(group):
        parsed = parse_group(group)
        return parsed[2] if parsed and parsed[0] == "arc" else None

    for column, (test, speed_label) in enumerate(tests):
        plot_series(axes[0, column], test, "k_wgain", real_by_test, sims, curvature_of, 0.06)
        plot_series(axes[1, column], test, "k_vgain", real_by_test, sims, curvature_of, 0.06)
        for row in (0, 1):
            axes[row, column].axhline(1.0, color=GRID, linewidth=1.5, zorder=0)
        style(axes[0, column], "", "yaw gain" if column == 0 else "", f"{test.split('_', 1)[0]} arcs at {speed_label}")
        style(axes[1, column], "curvature w/v [1/m] (+ left)", "speed gain" if column == 0 else "", "")
    legend_unique(axes[0, 0])
    figure.suptitle("Arcs: achieved / commanded yaw rate and speed vs curvature", fontsize=10)
    figure.tight_layout()
    figure.savefig(out_path)
    plt.close(figure)


# transients.png: start delay vs command level for K01 (speed) and K02 (turn rate).
def plot_transients(out_path, real_by_test, sims):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(1, 2, figsize=(11, 4.0), dpi=140)

    def speed_of(group):
        parsed = parse_group(group)
        return parsed[1] if parsed and parsed[0] == "tr" else None

    def rate_of(group):
        parsed = parse_group(group)
        return parsed[2] if parsed and parsed[0] == "rot" else None

    plot_series(axes[0], "K01_translation_sweep", "k_delay", real_by_test, sims, speed_of, 0.006)
    style(axes[0], "commanded speed [m/s]", "command -> 10 % of response [s]", "Start delay, straight (K01)")
    plot_series(axes[1], "K02_rotation_sweep", "k_delay", real_by_test, sims, rate_of, 0.015)
    style(axes[1], "commanded turn rate [rad/s]", "command -> 10 % of response [s]", "Start delay, turning in place (K02)")
    for axis in axes:
        legend_unique(axis)
    figure.tight_layout()
    figure.savefig(out_path)
    plt.close(figure)


# z_by_test.png: rms mean z per test, one bar per sim set.
def plot_z_by_test(out_path, scores):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tests = sorted({test for score in scores.values() for test in score["per_test"]})
    figure, axis = plt.subplots(figsize=(10, 4.0), dpi=140)
    width = 0.8 / max(len(scores), 1)
    for index, (name, score) in enumerate(scores.items()):
        values = [score["per_test"].get(test, {}).get("rms_mean", np.nan) for test in tests]
        positions = np.arange(len(tests)) + (index - (len(scores) - 1) / 2) * width
        axis.bar(positions, values, width * 0.92, color=SET_COLOURS[index % 2], label=name)
    axis.axhline(1.0, color=REAL_INK, linewidth=1, linestyle="--", label="1 sd (real scatter)")
    axis.set_xticks(range(len(tests)), [test.split("_", 1)[0] for test in tests])
    style(axis, "test", "rms mean z (sim vs real, in real sd)", "How far the sim is from the real rover, per test")
    axis.legend(fontsize=8, frameon=False)
    figure.tight_layout()
    figure.savefig(out_path)
    plt.close(figure)


# ───────────────────────────── report ─────────────────────────────
# Number formatting ("-" for missing).
def fmt(value, digits=3):
    return "-" if value is None or (isinstance(value, float) and not math.isfinite(value)) else f"{value:.{digits}g}"


# report.md: overview, ICR table, per-test descriptor tables.
def write_report(out_dir, args, real_by_test, skipped, sims, scores, figures):
    tests = sorted(real_by_test)
    lines = [f"# Kinematic comparison - real vs sim", "",
             f"{datetime.datetime.now():%Y-%m-%d %H:%M} · real `{args.real}` (sets {args.sets}) · "
             + " · ".join(f"{name} `{path}`" for name, path in args.sim_pairs), "",
             "Scored with `optimize/dist_score.py` on the k_* descriptors (`optimize/kinematics.py`). mean z = "
             "(sim - real) / pooled sd; spread z > 0 = the sim varies more than the rover; Welch z: |z| < 2 = not "
             "distinguishable with these trial counts.", ""]
    if skipped:
        lines += ["**Not compared** (recorded with an older sequence than the sim drives): "
                  + ", ".join(f"`{test}`" for test in skipped), ""]
    lines += ["## Overview", "", "| sim set | runs per test | rms (loss) | rms mean z | rms spread z (both ways) |",
              "|---|---|---|---|---|"]
    for name, score in scores.items():
        runs = sorted({len(sims[name].get(test, [])) for test in tests})
        lines.append(f"| {name} | {runs[0] if len(runs) == 1 else runs} | {fmt(score['rms'])} | {fmt(score['rms_mean'])} | "
                     f"{fmt(score['rms_spread'])} |")
    lines += ["", "| test | real trials | " + " | ".join(f"{name} rms mean z" for name in scores) + " |",
              "|---|---|" + "---|" * len(scores)]
    for test in tests:
        lines.append(f"| {test} | {len(real_by_test[test])} | "
                     + " | ".join(fmt(score["per_test"].get(test, {}).get("rms_mean")) for score in scores.values()) + " |")
    lines += ["", "## Turning centre (ICR) per test", "",
              "chi = (y_L - y_R) / track (1 = ideal differential drive; larger = the rover turns less than its wheels "
              "say); offset = left/right asymmetry [m]; x_v = sideways slip [m].", "",
              "| test | quantity | real | " + " | ".join(sims) + " |", "|---|---|---|" + "---|" * len(sims)]
    for test in tests:
        real_stats = summary(real_by_test[test])
        for key in ICR_KEYS[:3]:
            if key not in real_stats:
                continue
            cells = []
            for name in sims:
                stats = summary(sims[name].get(test, [])).get(key)
                cells.append(f"{stats[0]:.3f} +- {stats[1]:.3f}" if stats else "-")
            real_mean, real_sd, _ = real_stats[key]
            lines.append(f"| {test} | {key.replace('k_icr_', '')} | {real_mean:.3f} +- {real_sd:.3f} | " + " | ".join(cells) + " |")
    lines += ["", "## Per descriptor", ""]
    for test in tests:
        real_stats = summary(real_by_test[test])
        lines += [f"### {test}", "", "| descriptor | real mean +- sd (n) | "
                  + " | ".join(f"{name} mean +- sd (n) | mean z | spread z | Welch z" for name in sims) + " |",
                  "|---|---|" + "---|---|---|---|" * len(sims)]
        for key in sorted(real_stats, key=D.feature_sort_key):
            real_mean, real_sd, real_n = real_stats[key]
            cells = []
            for name in sims:
                stats = summary(sims[name].get(test, [])).get(key)
                parts = scores[name]
                full_key = f"{test}.{key}"
                cells += [f"{stats[0]:.3g} +- {stats[1]:.2g} ({stats[2]})" if stats else "-",
                          fmt(parts["parts_mean"].get(full_key), 2), fmt(parts["parts_spread"].get(full_key), 2),
                          fmt(parts["parts_welch"].get(full_key), 2)]
            lines.append(f"| {key} | {real_mean:.3g} +- {real_sd:.2g} ({real_n}) | " + " | ".join(cells) + " |")
        lines.append("")
    lines += ["Figures: " + ", ".join(f"`{name}`" for name in figures)]
    (out_dir / "report.md").write_text("\n".join(lines) + "\n")


# Parse arguments, load real and sim descriptors, score, plot and write the report.
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--real", required=True, help="real_runs/<dataset>")
    parser.add_argument("--sets", default="fit,holdout", help="real sets to pool")
    parser.add_argument("--sim", action="append", required=True, metavar="NAME=DIR",
                        help="a sim set: name and folder of runs (repeatable, at most 2 shown in figures)")
    parser.add_argument("--out", help="output folder (default <dataset>/kinematic_report)")
    args = parser.parse_args()
    session_dir = D.find_session(args.real)
    sets = [name.strip() for name in args.sets.split(",") if name.strip()]
    args.sim_pairs = [entry.split("=", 1) if "=" in entry else (Path(entry).name, entry) for entry in args.sim]
    real_by_test, skipped = real_descriptors(session_dir, sets)
    real_by_test = {test: runs for test, runs in real_by_test.items() if runs}
    if not real_by_test:
        raise SystemExit("no comparable real trials")
    sims = {name: sim_descriptors(path, list(real_by_test)) for name, path in args.sim_pairs}
    targets = targets_of(real_by_test)
    scores = {name: DS.score(runs, targets) for name, runs in sims.items()}
    out_dir = Path(args.out) if args.out else session_dir / "kinematic_report"
    out_dir.mkdir(parents=True, exist_ok=True)
    figures = ["gains.png", "arcs.png", "transients.png", "z_by_test.png"]
    plot_gains(out_dir / "gains.png", real_by_test, sims)
    plot_arcs(out_dir / "arcs.png", real_by_test, sims)
    plot_transients(out_dir / "transients.png", real_by_test, sims)
    plot_z_by_test(out_dir / "z_by_test.png", scores)
    (out_dir / "kinematic_report.json").write_text(json.dumps(
        {"real": str(D.display_path(session_dir)), "sets": sets, "sims": dict(args.sim_pairs), "skipped": skipped,
         "scores": {name: {key: score[key] for key in ("rms", "rms_mean", "rms_spread", "per_test", "parts_mean",
                                                       "parts_spread", "parts_welch", "missing")}
                    for name, score in scores.items()}}, indent=1, default=float))
    write_report(out_dir, args, real_by_test, skipped, sims, scores, figures)
    for name, score in scores.items():
        print(f"{name:12s} rms mean z {score['rms_mean']:.2f}  rms spread z {score['rms_spread']:.2f}")
    print(f"report: {out_dir / 'report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
