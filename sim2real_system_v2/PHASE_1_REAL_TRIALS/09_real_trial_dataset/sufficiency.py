#!/usr/bin/env python3
"""Are there ENOUGH real trials? - the statistical sufficiency report for one real dataset.

The real rover does not repeat itself (arc yaw gains vary 30-70 % between runs on concrete),
so the thesis compares DISTRIBUTIONS: the sim's spread of runs against the real one, in
units of the real scatter. This tool shows - with criteria fixed BEFORE looking at any sim
result - that the recorded trials pin those real distributions down well enough. Six checks,
each on every scored kinematic descriptor (k_*, optimize/kinematics.py) of every test:

  1 PRECISION      95 % CI of the real mean within +-PRECISION_MEAN_SD sd, and the sd itself
                   known within +-PRECISION_SD_REL (relative standard error 1/sqrt(2(n-1)))
  2 SATURATION     subsample the trials at n = 3..N: with 2 trials fewer, the mean moves by
                   < SATURATION_MEAN_SD sd and the sd by < SATURATION_SD_REL (median over
                   subsamples) - adding trials no longer changes the answer
  3 DECISION       bootstrap the real trials (resample whole trials within each test) and
     STABILITY     recompute everything the thesis concludes from them: the bootstrap CI of
                   each descriptor mean and, given sim runs (--sim), whether each descriptor's
                   sim-vs-real verdict (|mean z| <= --match-z, optimize/dist_score.py) holds
                   in >= STABILITY_REQUIRED of the resamples
  4 SESSION        one-way random-effects ANOVA per descriptor with the recording session as
     EFFECT        the factor: intraclass correlation (ICC), design effect and the EFFECTIVE
                   number of independent trials n_eff = N / (1 + (m - 1) ICC). Passes when
                   n_eff >= SESSION_NEFF_SHARE x N (the sessions do not dominate). A large ICC
                   means more SESSIONS are needed, not more repeats within one; the report
                   also gives the precision achieved with n_eff
  5 REPRESENT-     fit vs holdout: the 90 % CI of the difference of means (Welch) must lie
     ATIVENESS     inside +-EQUIVALENCE_MARGIN_SD pooled sd (two one-sided tests at 5 %)
  6 COVARIATES     correlation of every descriptor with the resting battery voltage and with
                   the time into the session (drift); count significant ones vs the 5 %
                   expected by chance

Stopping rule (pre-registered): record fit + holdout in two sessions; run this; add a session
only if check 1, 2 or 4 fails. Deciding on PRECISION (never on whether the sim matches)
keeps the sim-vs-real conclusions unbiased.

    python3 real_trials/sufficiency.py real_runs/<dataset>
    python3 real_trials/sufficiency.py real_runs/<dataset> --sim sim_runs/<runs>/<surface>/sim_baseline
    python3 real_trials/sufficiency.py real_runs/<dataset> --features "k_wgain@*,k_vgain@*,k_icr_*"

Output: <dataset>/sufficiency/report.md, sufficiency.json, saturation.png, session_icc.png
(+ stability.png with --sim).
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/real_trials/sufficiency.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import datetime
import fnmatch
import glob
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dataset as D          # noqa: E402  (puts optimize/ and loop/ on the path)
import features as F         # noqa: E402
import dist_score as DS      # noqa: E402

PRECISION_MEAN_SD = 0.75     # 1: 95 % CI half-width of the mean, in sd
PRECISION_SD_REL = 0.25      # 1: relative standard error of the sd
SATURATION_MEAN_SD = 0.25    # 2: mean change with 2 fewer trials, in sd
SATURATION_SD_REL = 0.15     # 2: relative sd change with 2 fewer trials
STABILITY_REQUIRED = 0.95    # 3: share of bootstrap resamples keeping the full-data verdict
EQUIVALENCE_MARGIN_SD = 1.0  # 5: fit/holdout equivalence margin, in pooled sd
SESSION_NEFF_SHARE = 0.8     # 4: effective trials must stay >= this share of the trials
PASS_SHARE = 0.90            # a check passes when this share of descriptors pass
MIN_TRIALS = 4               # descriptors with fewer trials are not assessed
SUBSAMPLES = 200             # 2: subsamples per n
BLUE, ORANGE, INK, GRID = "#257de0", "#f47230", "#4a4a4a", "#e6e6e6"   # validated pair (dataviz)


# ───────────────────────────── data ─────────────────────────────
# Sequence a test was recorded with: the dataset's rig snapshot, else the live one.
def sequence_steps(session_dir, test):
    for path in (session_dir / "rig" / "sequences" / f"{test}.yaml", D.SEQ_DIR / f"{test}.yaml"):
        if path.exists():
            return D.load_steps(path)
    raise SystemExit(f"no command sequence for {test}")


# Recording session of each trial: the manifest's session start times matched to the
# trial's recorded_at; datasets without them (v1 imports) fall back to the set name.
def trial_session(manifest, record, set_name):
    started = [session.get("started") for session in manifest.get("sessions", []) if session.get("started")]
    recorded_at = record.get("recorded_at")
    if not started or not recorded_at:
        return set_name
    index = max([i for i, start in enumerate(started) if start <= recorded_at] or [0])
    return f"session{index + 1}"


# Every recorded trial with its descriptors and covariates:
# [{test, set, rep, session, rest_v, elapsed_s, features}].
def load_trials(session_dir, patterns):
    manifest = D.load_manifest(session_dir)
    trials = []
    for set_name in manifest["sets"]:
        for test in manifest["tests"]:
            steps = sequence_steps(session_dir, test)
            for rep in D.recorded_reps(session_dir, set_name, test):
                files = D.trial_files(session_dir, set_name, test, rep)
                record = json.loads(files["meta"].read_text())
                values = D.extract_features(files["csv"], steps)
                battery = record.get("battery") or {}
                trials.append({"test": test, "set": set_name, "rep": rep,
                               "session": trial_session(manifest, record, set_name),
                               "rest_v": battery.get("rest_v") or record.get("battery_v"),
                               "elapsed_s": record.get("session_elapsed_s"),
                               "features": {name: value for name, value in values.items()
                                            if any(fnmatch.fnmatchcase(name, pattern) for pattern in patterns)}})
    return manifest, trials


# Per descriptor ("test.feature"): aligned arrays of values, sessions, sets and covariates.
def descriptor_table(trials):
    table = {}
    for trial in trials:
        for name, value in trial["features"].items():
            entry = table.setdefault(f"{trial['test']}.{name}", {"values": [], "session": [], "set": [],
                                                                 "rest_v": [], "elapsed_s": [], "trial": []})
            entry["values"].append(value)
            entry["session"].append(trial["session"])
            entry["set"].append(trial["set"])
            entry["rest_v"].append(trial["rest_v"])
            entry["elapsed_s"].append(trial["elapsed_s"])
            entry["trial"].append(trial)
    return {key: entry for key, entry in table.items()
            if len(entry["values"]) >= MIN_TRIALS and np.std(entry["values"], ddof=1) > 1e-12}


# Sim runs under a folder, per test: every <test>.csv / <test>_rNN.csv / <test>__rep*.csv
# found recursively (sim_noise / verify_params / run_isaac_battery layouts).
def load_sim_draws(sim_dir, tests, session_dir, patterns):
    draws = {}
    for test in tests:
        steps = sequence_steps(session_dir, test)
        paths = sorted(set(glob.glob(f"{sim_dir}/**/{test}.csv", recursive=True)
                           + glob.glob(f"{sim_dir}/**/{test}_r[0-9][0-9].csv", recursive=True)
                           + glob.glob(f"{sim_dir}/**/{test}__rep*.csv", recursive=True)))
        for path in paths:
            values = F.extract(*F.load_csv(path), steps)
            draws.setdefault(test, []).append({name: value for name, value in values.items()
                                               if any(fnmatch.fnmatchcase(name, pattern) for pattern in patterns)
                                               and value is not None and np.isfinite(value)})
    return draws


# ───────────────────────────── the six checks ─────────────────────────────
# Student-t factor of a 95 % two-sided interval with n - 1 degrees of freedom.
def t95(n):
    from scipy import stats
    return float(stats.t.ppf(0.975, max(n - 1, 1)))


# 1: precision of the mean (CI half-width in sd) and of the sd (relative SE) for n trials.
def precision(n):
    return t95(n) / math.sqrt(n), 1.0 / math.sqrt(2 * max(n - 1, 1))


# 2: median standardized change of the mean and relative change of the sd when only n of
# the N trials are kept (random subsets without replacement), for n = 3..N.
def saturation_curve(values, rng):
    values = np.asarray(values, float)
    full_mean, full_sd = values.mean(), values.std(ddof=1)
    curve = {}
    for size in range(3, len(values) + 1):
        mean_shift, sd_shift = [], []
        for _ in range(SUBSAMPLES if size < len(values) else 1):
            subset = rng.choice(values, size, replace=False)
            mean_shift.append(abs(subset.mean() - full_mean) / full_sd)
            sd_shift.append(abs(subset.std(ddof=1) / full_sd - 1.0))
        curve[size] = (float(np.median(mean_shift)), float(np.median(sd_shift)))
    return curve


# 4: one-way random-effects ANOVA over sessions -> (ICC, p value, design effect, n_eff).
# None when fewer than 2 sessions hold >= 2 trials.
def session_effect(values, sessions):
    from scipy import stats
    groups = {}
    for value, session in zip(values, sessions):
        groups.setdefault(session, []).append(value)
    groups = [np.asarray(group, float) for group in groups.values() if len(group) >= 2]
    if len(groups) < 2:
        return None
    total = sum(len(group) for group in groups)
    grand_mean = np.mean(np.concatenate(groups))
    between = sum(len(group) * (group.mean() - grand_mean) ** 2 for group in groups) / (len(groups) - 1)
    within = sum(((group - group.mean()) ** 2).sum() for group in groups) / (total - len(groups))
    size_factor = (total - sum(len(group) ** 2 for group in groups) / total) / (len(groups) - 1)
    icc = max(0.0, (between - within) / (between + (size_factor - 1) * within)) if between + within > 0 else 0.0
    p_value = float(stats.f_oneway(*groups).pvalue)
    design_effect = 1.0 + (total / len(groups) - 1.0) * icc
    return {"icc": float(icc), "p": p_value, "design_effect": float(design_effect),
            "n_eff": float(total / design_effect), "sessions": len(groups)}


# 5: fit vs holdout - 90 % Welch CI of the difference of means in pooled-sd units, and
# whether it lies inside +-margin (TOST at 5 %). None without two sets of >= 2 trials.
def equivalence(values, sets, margin):
    from scipy import stats
    by_set = {}
    for value, set_name in zip(values, sets):
        by_set.setdefault(set_name, []).append(value)
    if "fit" not in by_set or "holdout" not in by_set or min(len(by_set["fit"]), len(by_set["holdout"])) < 2:
        return None
    fit, holdout = np.asarray(by_set["fit"]), np.asarray(by_set["holdout"])
    pooled_sd = math.sqrt((fit.var(ddof=1) + holdout.var(ddof=1)) / 2)
    if pooled_sd <= 0:
        return None
    standard_error = math.sqrt(fit.var(ddof=1) / len(fit) + holdout.var(ddof=1) / len(holdout))
    dof = standard_error ** 4 / ((fit.var(ddof=1) / len(fit)) ** 2 / (len(fit) - 1)
                                 + (holdout.var(ddof=1) / len(holdout)) ** 2 / (len(holdout) - 1))
    difference = holdout.mean() - fit.mean()
    half_width = float(stats.t.ppf(0.95, dof)) * standard_error
    low, high = (difference - half_width) / pooled_sd, (difference + half_width) / pooled_sd
    return {"ci90_sd": [float(low), float(high)], "equivalent": bool(low > -margin and high < margin),
            "different": bool(low > 0 or high < 0)}


# 6: Pearson r and p of the values against a covariate (None if too few / constant).
def correlation(values, covariate):
    from scipy import stats
    pairs = [(value, other) for value, other in zip(values, covariate) if other is not None]
    if len(pairs) < MIN_TRIALS or np.std([other for _, other in pairs]) < 1e-12:
        return None
    result = stats.pearsonr([value for value, _ in pairs], [other for _, other in pairs])
    return {"r": float(result[0]), "p": float(result[1]), "n": len(pairs)}


# 3: bootstrap the real trials within each test. Returns per descriptor the percentile 95 %
# CI of the mean (and in sd units), and - with sim draws - the share of resamples whose
# verdict |mean z| <= match_z equals the full-data verdict.
def decision_stability(trials, table, sim_draws, match_z, resamples, rng):
    by_test = {}
    for trial in trials:
        by_test.setdefault(trial["test"], []).append(trial)

    # dist_score targets (mean / sigma / n per descriptor) from a list of trials per test.
    def targets_of(trials_by_test):
        import contextlib
        import io
        targets = {}
        for test, test_trials in trials_by_test.items():
            with contextlib.redirect_stderr(io.StringIO()):          # no "few trials" note per resample
                stats = F.aggregate([trial["features"] for trial in test_trials])
            targets[test] = {"features": {name: value for name, value in stats.items()
                                          if f"{test}.{name}" in table}}
        return targets

    # Verdict per descriptor: True = sim matches (|mean z| <= match_z).
    def verdicts(targets):
        if not sim_draws:
            return {}
        parts = DS.score({test: sim_draws.get(test, []) for test in targets}, targets)["parts_mean"]
        return {key: abs(z) <= match_z for key, z in parts.items() if key in table}

    full_verdict = verdicts(targets_of(by_test))
    agree = {key: 0 for key in full_verdict}
    boot_means = {key: [] for key in table}
    for _ in range(resamples):
        resampled = {test: [test_trials[index] for index in rng.integers(0, len(test_trials), len(test_trials))]
                     for test, test_trials in by_test.items()}
        for key in table:
            test, name = key.split(".", 1)
            values = [trial["features"][name] for trial in resampled[test] if name in trial["features"]]
            if values:
                boot_means[key].append(float(np.mean(values)))
        if full_verdict:
            for key, verdict in verdicts(targets_of(resampled)).items():
                agree[key] += verdict == full_verdict[key]
    result = {}
    for key, means in boot_means.items():
        values = np.asarray(table[key]["values"], float)
        low, high = np.percentile(means, [2.5, 97.5])
        result[key] = {"mean_ci95": [float(low), float(high)],
                       "ci95_width_sd": float((high - low) / values.std(ddof=1)),
                       "ci95_width_rel": float((high - low) / abs(values.mean())) if abs(values.mean()) > 1e-9 else None}
        if key in full_verdict:
            result[key]["sim_matches"] = bool(full_verdict[key])
            result[key]["verdict_stability"] = agree[key] / resamples
    return result


# ───────────────────────────── analysis ─────────────────────────────
# Run all six checks on every descriptor; returns (per-descriptor results, summary rows).
def analyse(trials, table, sim_draws, args):
    rng = np.random.default_rng(args.seed)
    stability = decision_stability(trials, table, sim_draws, args.match_z, args.bootstrap, rng)
    results = {}
    for key, entry in table.items():
        values = np.asarray(entry["values"], float)
        count = len(values)
        mean_ci_sd, sd_rel = precision(count)
        curve = saturation_curve(values, rng)
        check_size = count - 2 if count - 2 >= 3 else None
        sessions = session_effect(values, entry["session"])
        effective_n = max(2.0, sessions["n_eff"]) if sessions else float(count)
        effective_mean_ci_sd, _ = precision(int(round(effective_n)))
        results[key] = {
            "n": count, "mean": float(values.mean()), "sd": float(values.std(ddof=1)),
            "cv": float(values.std(ddof=1) / abs(values.mean())) if abs(values.mean()) > 1e-9 else None,
            "precision": {"mean_ci_sd": mean_ci_sd, "sd_rel_se": sd_rel,
                          "pass": mean_ci_sd <= args.mean_ci_sd and sd_rel <= args.sd_rel},
            "saturation": {"curve": curve, "at_n_minus_2": curve.get(check_size) if check_size else None,
                           "pass": bool(check_size and curve[check_size][0] < args.saturation_mean
                                        and curve[check_size][1] < args.saturation_sd)},
            "stability": stability.get(key, {}),
            "session": sessions,
            "effective_precision": {"n_eff": effective_n, "mean_ci_sd": effective_mean_ci_sd,
                                    "pass": effective_mean_ci_sd <= args.mean_ci_sd},
            "equivalence": equivalence(values, entry["set"], args.margin),
            "battery": correlation(values, entry["rest_v"]),
            "drift": correlation(values, entry["elapsed_s"]),
        }

    # Share of descriptors passing a per-descriptor test (None = not assessable).
    def share(test):
        outcomes = [outcome for outcome in (test(result) for result in results.values()) if outcome is not None]
        return (sum(outcomes) / len(outcomes), len(outcomes)) if outcomes else (None, 0)

    rows = [("1 precision", f"mean CI <= +-{args.mean_ci_sd} sd and sd within +-{args.sd_rel:.0%}",
             share(lambda r: r["precision"]["pass"])),
            ("2 saturation", f"2 fewer trials move mean < {args.saturation_mean} sd, sd < {args.saturation_sd:.0%}",
             share(lambda r: r["saturation"]["pass"] if r["saturation"]["at_n_minus_2"] else None)),
            ("3 decision stability", f"sim verdict (|z| <= {args.match_z}) holds in >= {STABILITY_REQUIRED:.0%} of resamples",
             share(lambda r: r["stability"]["verdict_stability"] >= STABILITY_REQUIRED
                   if "verdict_stability" in r["stability"] else None)),
            ("4 session effect", f"effective trials n_eff >= {SESSION_NEFF_SHARE:.0%} of N (ICC small)",
             share(lambda r: r["session"]["n_eff"] >= SESSION_NEFF_SHARE * r["n"] if r["session"] else None)),
            ("5 representativeness", f"fit vs holdout 90 % CI inside +-{args.margin} sd",
             share(lambda r: r["equivalence"]["equivalent"] if r["equivalence"] else None))]
    return results, rows


# ───────────────────────────── outputs ─────────────────────────────
# saturation.png: median (and IQR) over descriptors of the mean / sd change vs trials kept.
def plot_saturation(results, args, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.ticker
    figure, axes = plt.subplots(1, 2, figsize=(10, 3.8), dpi=140)
    for axis, index, limit, label in ((axes[0], 0, args.saturation_mean, "mean change [sd]"),
                                      (axes[1], 1, args.saturation_sd, "relative sd change")):
        sizes = sorted({size for result in results.values() for size in result["saturation"]["curve"]})
        medians, lows, highs = [], [], []
        for size in sizes:
            values = [result["saturation"]["curve"][size][index] for result in results.values()
                      if size in result["saturation"]["curve"]]
            medians.append(np.median(values))
            lows.append(np.percentile(values, 25))
            highs.append(np.percentile(values, 75))
        axis.fill_between(sizes, lows, highs, color=BLUE, alpha=0.18, linewidth=0, label="IQR over descriptors")
        axis.plot(sizes, medians, color=BLUE, linewidth=2, marker="o", markersize=4, label="median")
        axis.axhline(limit, color=ORANGE, linewidth=1.5, linestyle="--", label=f"criterion {limit:g}")
        axis.set_xlabel("trials kept per test")
        axis.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
        axis.set_ylabel(label)
        axis.grid(color=GRID, linewidth=0.8)
        axis.set_axisbelow(True)
        for spine in ("top", "right"):
            axis.spines[spine].set_visible(False)
        axis.legend(fontsize=8, frameon=False)
    figure.suptitle("Saturation: how much the real estimates still move as trials are added", fontsize=10)
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)


# session_icc.png: histogram of the per-descriptor ICC (share of variance between sessions).
def plot_icc(results, path):
    values = [result["session"]["icc"] for result in results.values() if result["session"]]
    if not values:
        return False
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axis = plt.subplots(figsize=(6, 3.6), dpi=140)
    axis.hist(values, bins=np.linspace(0, 1, 21), color=BLUE, edgecolor="white", linewidth=1.5)
    axis.set_xlabel("ICC: share of the variance between recording sessions")
    axis.set_ylabel("descriptors")
    axis.set_title(f"Session effect over {len(values)} descriptors (median ICC {np.median(values):.2f})", fontsize=10)
    axis.grid(axis="y", color=GRID, linewidth=0.8)
    axis.set_axisbelow(True)
    for spine in ("top", "right"):
        axis.spines[spine].set_visible(False)
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)
    return True


# stability.png: histogram of the bootstrap verdict stability (with --sim).
def plot_stability(results, path):
    values = [result["stability"]["verdict_stability"] for result in results.values()
              if "verdict_stability" in result["stability"]]
    if not values:
        return False
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axis = plt.subplots(figsize=(6, 3.6), dpi=140)
    axis.hist(values, bins=np.linspace(0.5, 1.0, 21), color=BLUE, edgecolor="white", linewidth=1.5)
    axis.axvline(STABILITY_REQUIRED, color=ORANGE, linewidth=1.5, linestyle="--",
                 label=f"criterion {STABILITY_REQUIRED:.0%}")
    axis.set_xlabel("share of bootstrap resamples keeping the sim-vs-real verdict")
    axis.set_title(f"Decision stability over {len(values)} descriptors "
                   f"({np.mean(np.asarray(values) >= STABILITY_REQUIRED):.0%} at or above the criterion)", fontsize=10)
    axis.set_ylabel("descriptors")
    axis.legend(fontsize=8, frameon=False)
    axis.grid(axis="y", color=GRID, linewidth=0.8)
    axis.set_axisbelow(True)
    for spine in ("top", "right"):
        axis.spines[spine].set_visible(False)
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)
    return True


# Number formatting for the report ("-" for missing).
def fmt(value, digits=2):
    return "-" if value is None or (isinstance(value, float) and not np.isfinite(value)) else f"{value:.{digits}f}"


# report.md: verdict table, what to do next, and the per-descriptor table.
def write_report(out_dir, session_dir, manifest, trials, results, rows, args, figures):
    passed = {name: (fraction is not None and fraction >= PASS_SHARE) for name, _, (fraction, _) in rows}
    sessions = sorted({trial["session"] for trial in trials})
    lines = [f"# Real-trial sufficiency - {manifest.get('surface')}", "",
             f"{datetime.datetime.now():%Y-%m-%d %H:%M} · dataset `{D.display_path(session_dir)}` · "
             f"{len(trials)} trials, {len(manifest['tests'])} tests, sets {manifest['sets']}, "
             f"recording sessions {sessions} · descriptors `{args.features}`"
             + (f" · sim runs `{args.sim}`" if args.sim else "") + "", "",
             "Criteria fixed before any sim comparison (`real_trials/sufficiency.py`). A check passes when "
             f"at least {PASS_SHARE:.0%} of the assessable descriptors pass.", "",
             "| check | criterion | descriptors passing | assessed | result |", "|---|---|---|---|---|"]
    for name, criterion, (fraction, count) in rows:
        result = "not assessable" if fraction is None else ("PASS" if passed[name] else "FAIL")
        lines.append(f"| {name} | {criterion} | {fmt(fraction * 100 if fraction is not None else None, 0)} % "
                     f"| {count} | {result} |")
    battery_hits = [result["battery"] for result in results.values() if result["battery"]]
    drift_hits = [result["drift"] for result in results.values() if result["drift"]]
    lines += ["", "**6 covariates** (5 % significant expected by chance): "
              + (f"battery resting voltage - {sum(hit['p'] < 0.05 for hit in battery_hits)} of {len(battery_hits)} "
                 f"descriptors significant (p < 0.05); " if battery_hits else "no battery data; ")
              + (f"time into session - {sum(hit['p'] < 0.05 for hit in drift_hits)} of {len(drift_hits)}."
                 if drift_hits else "no session timing (older dataset).")]
    lines += ["", "## What to do", ""]
    if all(passed.get(name) or rows[index][2][0] is None for index, name in enumerate(["1 precision", "2 saturation", "4 session effect"])):
        lines.append("Checks 1, 2 and 4 pass: the recorded trials are sufficient for this surface - stop recording.")
    else:
        if not passed.get("4 session effect") and rows[3][2][0] is not None:
            lines.append("- **Session effect**: much of the variation lies BETWEEN sessions - record another "
                         "SESSION (fresh charge / day), not more repeats in one.")
        if not passed.get("1 precision"):
            lines.append("- **Precision**: more repeats per test are needed (see n in the table below).")
        if not passed.get("2 saturation") and rows[1][2][0] is not None:
            lines.append("- **Saturation**: the estimates still move as trials are added - record more.")
    if rows[4][2][0] is not None and not passed.get("5 representativeness"):
        lines.append("- **Representativeness**: fit and holdout are not shown equivalent at the margin; with "
                     f"{manifest.get('repeats')} trials per set the test has little power - report the CIs, "
                     "and treat holdout differences as part of the real variability.")
    lines += ["", "## Per descriptor", "",
              "CV = sd / |mean|. Precision columns in sd units; n_eff = effective independent trials after the "
              "session effect; boot CI = bootstrap 95 % CI width of the mean.", "",
              "| descriptor | n | mean | sd | CV | mean CI (sd) | sat. mean / sd at n-2 | ICC | n_eff | "
              "fit-holdout 90% CI (sd) | boot CI (sd / %mean) | sim match | verdict stab. | r battery |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for key in sorted(results, key=lambda key: (key.split(".", 1)[0], D.feature_sort_key(key.split(".", 1)[1]))):
        result = results[key]
        saturation = result["saturation"]["at_n_minus_2"]
        session = result["session"]
        equivalent = result["equivalence"]
        stability = result["stability"]
        lines.append(
            f"| {key} | {result['n']} | {fmt(result['mean'], 3)} | {fmt(result['sd'], 3)} | "
            f"{fmt(result['cv'] * 100 if result['cv'] is not None else None, 0)} % | "
            f"{fmt(result['precision']['mean_ci_sd'])} | "
            + (f"{fmt(saturation[0])} / {fmt(saturation[1])}" if saturation else "-") + " | "
            + (f"{fmt(session['icc'])} | {fmt(session['n_eff'], 1)}" if session else "- | -") + " | "
            + (f"[{fmt(equivalent['ci90_sd'][0])}, {fmt(equivalent['ci90_sd'][1])}]" if equivalent else "-") + " | "
            + (f"{fmt(stability.get('ci95_width_sd'))} / {fmt((stability.get('ci95_width_rel') or float('nan')) * 100, 0)} %"
               if stability else "-") + " | "
            + ("yes" if stability.get("sim_matches") else ("no" if "sim_matches" in stability else "-")) + " | "
            + fmt(stability.get("verdict_stability")) + " | "
            + (fmt(result["battery"]["r"]) if result["battery"] else "-") + " |")
    lines += ["", "Figures: " + ", ".join(f"`{name}`" for name in figures)]
    (out_dir / "report.md").write_text("\n".join(lines) + "\n")


# Parse arguments, load the dataset (+ sim runs), run the checks, write the report.
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", help="real_runs/<dataset>")
    parser.add_argument("--features", default="k_*", help="comma list of descriptor glob patterns")
    parser.add_argument("--sim", help="folder of sim runs (sim_runs/<runs>/<surface>/sim_<set>, a verify dir, ...)")
    parser.add_argument("--match-z", type=float, default=1.0, help="3: sim matches when |mean z| <= this")
    parser.add_argument("--bootstrap", type=int, default=1000, help="3: bootstrap resamples")
    parser.add_argument("--mean-ci-sd", type=float, default=PRECISION_MEAN_SD)
    parser.add_argument("--sd-rel", type=float, default=PRECISION_SD_REL)
    parser.add_argument("--saturation-mean", type=float, default=SATURATION_MEAN_SD)
    parser.add_argument("--saturation-sd", type=float, default=SATURATION_SD_REL)
    parser.add_argument("--margin", type=float, default=EQUIVALENCE_MARGIN_SD, help="5: equivalence margin [sd]")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", help="output folder (default <dataset>/sufficiency)")
    args = parser.parse_args()
    session_dir = D.find_session(args.dataset)
    patterns = [pattern.strip() for pattern in args.features.split(",") if pattern.strip()]
    manifest, trials = load_trials(session_dir, patterns)
    table = descriptor_table(trials)
    if not table:
        raise SystemExit(f"no descriptor matching {patterns} has >= {MIN_TRIALS} trials")
    sim_draws = load_sim_draws(args.sim, manifest["tests"], session_dir, patterns) if args.sim else {}
    results, rows = analyse(trials, table, sim_draws, args)
    out_dir = Path(args.out) if args.out else session_dir / "sufficiency"
    out_dir.mkdir(parents=True, exist_ok=True)
    figures = ["saturation.png"]
    plot_saturation(results, args, out_dir / "saturation.png")
    if plot_icc(results, out_dir / "session_icc.png"):
        figures.append("session_icc.png")
    if plot_stability(results, out_dir / "stability.png"):
        figures.append("stability.png")
    (out_dir / "sufficiency.json").write_text(json.dumps(
        {"dataset": str(D.display_path(session_dir)), "args": vars(args),
         "summary": [{"check": name, "criterion": criterion, "share_passing": fraction, "assessed": count}
                     for name, criterion, (fraction, count) in rows],
         "descriptors": results}, indent=1, default=float))
    write_report(out_dir, session_dir, manifest, trials, results, rows, args, figures)
    for name, criterion, (fraction, count) in rows:
        print(f"{name:22s} {('-' if fraction is None else f'{fraction:.0%}'):>5} of {count:3d} descriptors pass   ({criterion})")
    print(f"report: {out_dir / 'report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
