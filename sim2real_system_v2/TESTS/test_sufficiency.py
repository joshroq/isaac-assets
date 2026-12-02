"""real_trials/sufficiency.py checks on synthetic data with KNOWN properties - no hardware.

    python3 -m pytest -q sim2real_calib/real_trials/test_sufficiency.py
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sufficiency as S  # noqa: E402


# Checks' thresholds as the command line would pass them.
def default_args(**overrides):
    values = dict(match_z=1.0, bootstrap=200, mean_ci_sd=S.PRECISION_MEAN_SD, sd_rel=S.PRECISION_SD_REL,
                  saturation_mean=S.SATURATION_MEAN_SD, saturation_sd=S.SATURATION_SD_REL,
                  margin=S.EQUIVALENCE_MARGIN_SD, seed=0, features="k_*", sim=None)
    values.update(overrides)
    return argparse.Namespace(**values)


# Synthetic trials of one test: n per set, an optional offset between the two sessions.
def synthetic_trials(n_per_set, session_offset=0.0, seed=0):
    rng = np.random.default_rng(seed)
    trials = []
    for set_name, offset in (("fit", 0.0), ("holdout", session_offset)):
        for rep in range(1, n_per_set + 1):
            trials.append({"test": "K02", "set": set_name, "rep": rep, "session": set_name,
                           "rest_v": 11.5 - 0.02 * rep, "elapsed_s": 60.0 * rep,
                           "features": {"k_wgain@rot0.80": 0.45 + offset + rng.normal(0, 0.05),
                                        "k_vgain@tr0.20": 0.95 + rng.normal(0, 0.02)}})
    return trials


def test_precision_matches_the_t_interval():
    assert abs(S.precision(10)[0] - 0.715) < 0.005          # 2.262 / sqrt(10)
    assert abs(S.precision(10)[1] - 1 / np.sqrt(18)) < 1e-9
    assert S.precision(18)[0] < 0.5 < S.precision(17)[0]


def test_few_trials_fail_and_many_trials_pass_precision_and_saturation():
    for n_per_set, should_pass in ((3, False), (15, True)):
        trials = synthetic_trials(n_per_set)
        table = S.descriptor_table(trials)
        results, rows = S.analyse(trials, table, {}, default_args())
        summary = {name: fraction for name, _, (fraction, _) in rows}
        assert (summary["1 precision"] == 1.0) is should_pass
        assert (summary["2 saturation"] == 1.0) is should_pass


def test_session_offset_is_found_and_shrinks_the_effective_sample():
    trials = synthetic_trials(10, session_offset=0.15)          # 3 sd between sessions on wgain
    table = S.descriptor_table(trials)
    results, _ = S.analyse(trials, table, {}, default_args())
    shifted, steady = results["K02.k_wgain@rot0.80"], results["K02.k_vgain@tr0.20"]
    assert shifted["session"]["icc"] > 0.5 and shifted["session"]["n_eff"] < 0.5 * shifted["n"]
    assert steady["session"]["n_eff"] >= S.SESSION_NEFF_SHARE * steady["n"]
    assert shifted["equivalence"]["different"] and not shifted["equivalence"]["equivalent"]


def test_decision_stability_with_sim_runs():
    trials = synthetic_trials(10)
    table = S.descriptor_table(trials)
    rng = np.random.default_rng(1)
    matching = {"K02": [{"k_wgain@rot0.80": 0.45 + rng.normal(0, 0.05), "k_vgain@tr0.20": 0.95 + rng.normal(0, 0.02)}
                        for _ in range(20)]}
    far_off = {"K02": [{"k_wgain@rot0.80": 0.80 + rng.normal(0, 0.05), "k_vgain@tr0.20": 0.95 + rng.normal(0, 0.02)}
                       for _ in range(20)]}
    for sim, expected in ((matching, True), (far_off, False)):
        results, _ = S.analyse(trials, table, sim, default_args())
        wgain = results["K02.k_wgain@rot0.80"]["stability"]
        assert wgain["sim_matches"] is expected
        assert wgain["verdict_stability"] >= 0.95 or expected            # a clear mismatch is stable too
    assert results["K02.k_wgain@rot0.80"]["stability"]["verdict_stability"] >= 0.95


def test_battery_covariate_is_detected():
    trials = synthetic_trials(10)
    for trial in trials:                                               # spin gain falls with voltage
        trial["features"]["k_wgain@rot0.80"] = 0.45 + 0.3 * (trial["rest_v"] - 11.4)
    table = S.descriptor_table(trials)
    results, _ = S.analyse(trials, table, {}, default_args())
    assert results["K02.k_wgain@rot0.80"]["battery"]["p"] < 0.01
