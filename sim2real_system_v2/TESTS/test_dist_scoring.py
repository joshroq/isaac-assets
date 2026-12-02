"""dist_score + the loop's score() switch (one draw vs many draws) - no Isaac, no hardware.

    python3 -m pytest -q sim2real_calib/loop/tests/test_dist_scoring.py
"""
import math
import sys
from pathlib import Path

LOOP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LOOP))
import closed_loop as CL  # noqa: E402
import dist_score as DS  # noqa: E402

TARGETS = {"T2_spin": {"features": {"omega_mean": {"mean": 0.26, "sigma": 0.012, "n": 6},
                                    "dyaw": {"mean": 2.09, "sigma": 0.095, "n": 6}}},
           "T1_straight": {"features": {"v_ss": {"mean": 0.141, "sigma": 0.017, "n": 6}}}}


# One sim draw: {test: {feature: value}}.
def single_draw(omega=0.30, dyaw=2.4, v_ss=0.149):
    return {"T2_spin": {"omega_mean": omega, "dyaw": dyaw}, "T1_straight": {"v_ss": v_ss}}


def test_single_draw_score_is_unchanged():
    # the original formula: z = (sim - mean) / hypot(sigma, SIM_NOISE_REL * |mean|)
    loss, count, z_scores = CL.score(single_draw(), TARGETS)
    sigma = math.hypot(0.012, CL.CAL._sim_noise("omega_mean") * 0.26)
    assert count == 3
    assert abs(z_scores["T2_spin.omega_mean"] - round((0.30 - 0.26) / sigma, 2)) < 1e-9
    # a one-element draw list is the same thing
    as_list = {test: [features] for test, features in single_draw().items()}
    assert CL.score(as_list, TARGETS) == (loss, count, z_scores)


def test_many_draws_use_dist_score_with_spread_terms():
    draws = {test: [single_draw(omega=0.26 + 0.004 * k, dyaw=2.09 + 0.03 * k, v_ss=0.141 + 0.002 * k)[test]
                    for k in (-2, -1, 0, 1, 2)] for test in TARGETS}
    loss, count, z_scores = CL.score(draws, TARGETS)
    result = DS.score(draws, TARGETS)
    assert (loss, count) == (result["loss"], result["n"])
    assert "T2_spin.omega_mean:spread" in z_scores                     # spread terms keyed apart
    assert abs(z_scores["T2_spin.omega_mean"]) < 0.5                   # centred on the real mean
    assert set(CL.per_test_rms(z_scores)) == {"T2_spin", "T1_straight"}


def test_bistable_sim_is_caught_by_the_spread_term():
    # draws alternate between two modes whose AVERAGE equals the real mean
    bistable = {"T2_spin": [{"omega_mean": value, "dyaw": 2.09} for value in (0.16, 0.36) * 5],
                "T1_straight": [{"v_ss": 0.141}] * 10}
    result = DS.score(bistable, TARGETS)
    assert abs(result["parts_mean"]["T2_spin.omega_mean"]) < 0.1      # the mean term is fooled
    assert result["parts_spread"]["T2_spin.omega_mean"] > 3.0          # the spread term is not


def test_missing_feature_is_a_finite_five_sigma_miss():
    draws = {"T2_spin": [{"omega_mean": 0.26}] * 3, "T1_straight": [{"v_ss": 0.141}] * 3}
    result = DS.score(draws, TARGETS)
    assert result["missing"] == ["T2_spin.dyaw"]
    assert math.isfinite(result["rms"]) and result["loss"] >= DS.MISSING_Z ** 2
    _, _, z_scores = CL.score(draws, TARGETS)
    assert z_scores["T2_spin.dyaw"] is None


def test_welch_z_shrinks_with_more_trials():
    few = {"T1_straight": [{"v_ss": 0.150}, {"v_ss": 0.152}]}
    many = {"T1_straight": [{"v_ss": 0.150}, {"v_ss": 0.152}] * 10}
    targets_few = {"T1_straight": {"features": {"v_ss": {"mean": 0.141, "sigma": 0.017, "n": 3}}}}
    targets_many = {"T1_straight": {"features": {"v_ss": {"mean": 0.141, "sigma": 0.017, "n": 30}}}}
    welch_few = DS.score(few, targets_few)["parts_welch"]["T1_straight.v_ss"]
    welch_many = DS.score(many, targets_many)["parts_welch"]["T1_straight.v_ss"]
    assert abs(welch_many) > abs(welch_few)                            # same gap, more evidence


def test_verify_distribution_report_and_pair_paths():
    import tempfile
    import verify_params as VP
    from test_sim_noise import synthetic_track, write_track
    plan = {"T2_spin": CL.F.load_sequence(str(CL.SEQ_DIR / "T2_spin.yaml"))}
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        real_trials = {"T2_spin": []}
        for rep in range(1, 4):
            path = tmp / "real" / f"rep{rep}.csv"
            write_track(path, synthetic_track(plan["T2_spin"], 1.0, 0.50 + 0.01 * rep))
            real_trials["T2_spin"].append({"csv": str(path)})
        targets = CL.build_targets(real_trials, plan, {"T2_spin": ["omega_mean", "dyaw"]}, lambda *a: None)
        results = {}
        for set_name, gains in (("baseline", (0.9, 1.0, 0.95)), ("calibrated", (0.5, 0.52, 0.51))):
            csv_draws = {"T2_spin": []}
            for draw, gain in enumerate(gains, start=1):
                path = tmp / set_name / f"T2_spin_r{draw:02d}.csv"
                write_track(path, synthetic_track(plan["T2_spin"], 1.0, gain))
                csv_draws["T2_spin"].append(str(path))
            draws = {"T2_spin": [CL.F.extract(*CL.F.load_csv(p), plan["T2_spin"]) for p in csv_draws["T2_spin"]]}
            results[set_name] = {"sim_repeats": 3, "distribution": DS.score(draws, targets),
                                 "feat_stats": {"T2_spin": {f: {"mean": m, "sd": s, "n": n}
                                                            for f, (m, s, n) in DS.summarize(draws["T2_spin"]).items()}},
                                 "pair_paths": VP.pair_path_errors(real_trials, csv_draws, plan)}
        lines = VP.distribution_report(results, targets, plan, real_trials, ["baseline", "calibrated"])
    text = "\n".join(lines)
    assert "Distribution comparison (3 sim draws per set)" in text and "T2_spin.omega_mean" in text
    baseline_paths = results["baseline"]["pair_paths"]["T2_spin"]
    calibrated_paths = results["calibrated"]["pair_paths"]["T2_spin"]
    assert baseline_paths["sim"]["pairs"] == 9 and baseline_paths["floor"]["pairs"] == 3
    assert calibrated_paths["sim"]["heading_deg"] < baseline_paths["sim"]["heading_deg"]
    assert (results["calibrated"]["distribution"]["rms_mean"] < results["baseline"]["distribution"]["rms_mean"])


def test_spread_penalty_is_one_sided_by_default():
    # a perfectly consistent sim whose mean matches: spread z is strongly negative
    too_consistent = {"T1_straight": [{"v_ss": 0.141}] * 10}
    targets = {"T1_straight": {"features": {"v_ss": {"mean": 0.141, "sigma": 0.017, "n": 6}}}}
    upper = DS.score(too_consistent, targets)
    both = DS.score(too_consistent, targets, spread_sides="both")
    assert upper["spread_sides"] == "upper"
    assert upper["parts_spread"]["T1_straight.v_ss"] < -2.0            # still REPORTED, signed
    assert upper["rms_spread"] > 2.0 and upper["rms_spread_penalised"] == 0.0
    assert upper["loss"] < 1e-9 < both["loss"]                         # but not in the loss
    # a sim MORE variable than the rover is penalised either way
    too_variable = {"T1_straight": [{"v_ss": value} for value in (0.09, 0.19) * 5]}
    assert DS.score(too_variable, targets)["loss"] == DS.score(too_variable, targets, spread_sides="both")["loss"]
    assert DS.score(too_variable, targets)["rms_spread_penalised"] > 2.0


def test_loop_score_passes_spread_sides_through():
    draws = {"T1_straight": [{"v_ss": 0.141}] * 5, "T2_spin": [{"omega_mean": 0.26, "dyaw": 2.09}] * 5}
    upper_loss, _, _ = CL.score(draws, TARGETS)
    both_loss, _, _ = CL.score(draws, TARGETS, spread_sides="both")
    assert upper_loss < both_loss
