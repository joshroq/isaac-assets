"""Distribution-level sim-vs-real scoring: many sim trials against many real trials.

The real rover does not repeat itself (arcs vary up to 2x between repeats) and neither
does Isaac (ROS command timing, spins that land in one of two modes), so matching ONE sim
run to the real MEAN says little about whether the sim behaves like the rover across
trials. Per feature, with the real repeats (mean m_r, sd s_r, n_r) and the sim draws
(m_s, s_s, n_s):

  mean term    z_mean   = (m_s - m_r) / s_pool,  s_pool = sqrt((s_r^2 + s_s^2) / 2)
               - how far apart the two distributions' centres are, in units of the
                 trial-to-trial scatter (a standardised mean difference, an effect size;
                 this is what the optimiser minimises)
  spread term  z_spread = ln(s_s / s_r) / sqrt(1/(2(n_r-1)) + 1/(2(n_s-1)))
               - is the sim as variable as the rover (log sd ratio over its sampling
                 error); only when both sides have >= 2 trials. A bistable sim feature
                 has a large s_s, so the spread term catches what the mean term hides.
  welch z      z_welch  = (m_s - m_r) / sqrt(s_r^2/n_r + s_s^2/n_s)
               - REPORTING only: is the difference of means distinguishable from zero
                 given how many trials each side has (|z_welch| < 2 = not distinguishable)

Both sides' sds get the same floor as features.aggregate, so a deterministic sim (s_s = 0)
is scored as "far too consistent" rather than dividing by zero.

loss = sum z_mean^2 + spread_weight * sum penalised(z_spread)^2 + MISSING_Z^2 per missing feature.

Spread is penalised ONE-SIDED by default (spread_sides="upper", decided 2026-12-01): only a
sim that varies MORE than the rover (z_spread > 0, e.g. a bistable spin) adds to the loss.
A sim that is more CONSISTENT than the rover (z_spread < 0) is not penalised, because
physics parameters cannot reproduce the real scatter's sources (camera noise, floor
variation, battery sag) - penalising it would push the optimiser toward settings that only
add noise. The signed z_spread is still reported in both directions (parts_spread,
rms_spread). spread_sides="both" restores the two-sided penalty.
A feature the sim never produced costs MISSING_Z (5 sigma, the same as the single-draw
scorer's calibrate.MISSING_PENALTY), so the loss stays finite for the optimiser.
"""
from __future__ import annotations

import math

import numpy as np

import features as F

MISSING_Z = 5.0           # a missing sim feature counts as a 5-sigma miss
SPREAD_SIDES = ("upper", "both")   # spread penalty: sim MORE variable only / either way


# The noise floor features.aggregate puts under every sigma: 2 % of the mean, or the
# absolute floor for signed per-step features (which can legitimately be ~0).
def _floor(feature, mean):
    key = feature.split("_k")[0] + "_k" if "_k" in feature else feature
    return max(0.02 * abs(mean), F.ABS_SIGMA_FLOOR.get(key, 1e-3))


# [feature dict per trial] -> {feature: (mean, sd, n)} (sd with ddof=1, 0 when n == 1).
def summarize(trials):
    """[feature dict per trial] -> {feature: (mean, sd, n)} (sd ddof=1, 0 if n == 1)."""
    feature_names = set().union(*[set(trial) for trial in trials]) if trials else set()
    summary = {}
    for feature in feature_names:
        values = np.array([trial[feature] for trial in trials
                           if feature in trial and np.isfinite(trial[feature])], float)
        if len(values):
            summary[feature] = (float(values.mean()), float(values.std(ddof=1)) if len(values) > 1 else 0.0,
                                int(len(values)))
    return summary


# Root mean square of a list of z values (nan for an empty list).
def _rms(z_values):
    return float(math.sqrt(sum(z * z for z in z_values) / len(z_values))) if z_values else float("nan")


# Spread z as it enters the loss: one-sided ("upper": only a sim more variable than the
# rover is penalised) or two-sided ("both").
def penalised_spread(z_spread, spread_sides="upper"):
    if spread_sides not in SPREAD_SIDES:
        raise ValueError(f"spread_sides must be one of {SPREAD_SIDES}")
    return max(z_spread, 0.0) if spread_sides == "upper" else z_spread


# Score sim draws against real targets (module docstring). Returns a dict:
#   loss, n (terms in the loss), rms (= sqrt(loss / n)), rms_mean,
#   rms_spread (signed spread z, both directions - for reporting),
#   rms_spread_penalised (the spread z's as they enter the loss), spread_sides,
#   parts_mean / parts_spread (signed) / parts_welch ({"test.feature": z}),
#   per_test ({test: {rms_mean, rms_spread, rms_spread_penalised, n_sim, n_features}}),
#   missing (["test.feature"]).
def score(sim, targets, spread_weight=1.0, spread_sides="upper"):
    """sim: {test: [feature dict per sim trial]} (or a single dict for one trial);
    targets: {test: {"features": {feat: {"mean", "sigma", "n"}}}} (closed_loop format)."""
    mean_terms, spread_terms, penalised_terms = [], [], []
    parts_mean, parts_spread, parts_welch, missing, per_test = {}, {}, {}, [], {}
    for test, target in targets.items():
        sim_trials = sim.get(test) or []
        if isinstance(sim_trials, dict):
            sim_trials = [sim_trials]
        sim_summary = summarize(sim_trials)
        test_mean_terms, test_spread_terms, test_penalised_terms = [], [], []
        for feature, real in target["features"].items():
            feature_key = f"{test}.{feature}"
            if feature not in sim_summary:
                missing.append(feature_key)
                continue
            sim_mean, sim_sd, sim_n = sim_summary[feature]
            real_mean, real_sd, real_n = real["mean"], real["sigma"], real.get("n", 2)
            floor = _floor(feature, real_mean)
            real_sd, sim_sd_floored = max(real_sd, floor), max(sim_sd, floor)
            pooled_sd = math.sqrt((real_sd ** 2 + sim_sd_floored ** 2) / 2.0) if sim_n > 1 else real_sd
            z_mean = (sim_mean - real_mean) / pooled_sd
            mean_terms.append(z_mean)
            test_mean_terms.append(z_mean)
            parts_mean[feature_key] = round(float(z_mean), 2)
            standard_error = math.sqrt(real_sd ** 2 / max(real_n, 1) + (sim_sd_floored ** 2 / sim_n if sim_n > 1 else 0.0))
            parts_welch[feature_key] = round(float((sim_mean - real_mean) / standard_error), 2)
            if sim_n >= 2 and real_n >= 2:
                spread_error = math.sqrt(1.0 / (2 * (real_n - 1)) + 1.0 / (2 * (sim_n - 1)))
                z_spread = math.log(sim_sd_floored / real_sd) / spread_error
                spread_terms.append(z_spread)
                test_spread_terms.append(z_spread)
                penalised_terms.append(penalised_spread(z_spread, spread_sides))
                test_penalised_terms.append(penalised_terms[-1])
                parts_spread[feature_key] = round(float(z_spread), 2)
        per_test[test] = {"rms_mean": _rms(test_mean_terms), "rms_spread": _rms(test_spread_terms),
                          "rms_spread_penalised": _rms(test_penalised_terms),
                          "n_sim": len(sim_trials), "n_features": len(target["features"])}
    loss = (float(sum(z * z for z in mean_terms)) + spread_weight * float(sum(z * z for z in penalised_terms))
            + MISSING_Z ** 2 * len(missing))
    term_count = len(mean_terms) + len(spread_terms) + len(missing)
    return dict(loss=loss, n=term_count, rms=math.sqrt(loss / max(term_count, 1)),
                rms_mean=_rms(mean_terms), rms_spread=_rms(spread_terms),
                rms_spread_penalised=_rms(penalised_terms), spread_sides=spread_sides,
                parts_mean=parts_mean, parts_spread=parts_spread, parts_welch=parts_welch,
                per_test=per_test, missing=missing)
