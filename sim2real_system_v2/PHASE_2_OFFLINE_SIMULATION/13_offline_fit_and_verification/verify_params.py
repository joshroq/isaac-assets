#!/usr/bin/env python3
"""Held-out check: did the calibration make the sim match the real rover better?

Drives a FRESH real battery (station starts, same as the loop) that the optimiser never
saw, then simulates the same battery under each parameter set (default: the schema
baseline vs a calibrated surfaces/*.yaml) and scores every set against the same real
data: per-feature z, rms z, and start-aligned path error per test. Writes
loop/runs/verify_<stamp>/report.md (+ path maps / compare plots per test and set).

    python3 loop/verify_params.py --calibrated ../surfaces/carpet_loop.yaml
    python3 loop/verify_params.py --calibrated X.yaml --real-from loop/runs/<s>/iter_02/real
    # many sim draws per set, scored as distributions (optimize/dist_score.py):
    python3 loop/verify_params.py --calibrated X.yaml --real-from real_runs/<s>/holdout --sim-repeats 10

With --sim-repeats 1 (default) every set is ONE Isaac draw per test, scored against the
real mean (the original report). With K >= 2 every set is driven K times in one launch;
the report then gives the sim's own mean +- sd per feature, the mean / spread / Welch z
(dist_score), rms per test, and path errors as the median over every sim draw x real
repeat pair next to the real-vs-real floor (optimize/path_errors.py).
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/loop/verify_params.py"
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
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import closed_loop as CLP          # noqa: E402  (shares all the machinery)
from closed_loop import C, F, CAL, ST, DS   # noqa: E402
import path_errors as PE           # noqa: E402  (optimize/, on the path via closed_loop)


# Full simulator parameter set for verification: 'baseline' = the schema start values
# (+ the surface's floor-friction band), otherwise a surfaces/*.yaml file's calibrated
# values layered over that start.
def load_theta(path, surface, measured):
    import yaml
    if path in (None, "baseline"):
        return CAL.start_theta(measured, surface, None)
    surface_doc = yaml.safe_load(Path(path).read_text()) or {}
    seed_params = surface_doc.get("calibrated") or C.flatten(surface_doc.get("sim_calibration_yaml", surface_doc))
    return CAL.start_theta(measured, surface, seed_params)


# Path errors over EVERY (sim draw, real repeat) pair per test, as medians in cm / deg
# (optimize/path_errors.py), next to the real-vs-real floor: how far the real rover's
# own repeats land from each other. Returns {test: {"sim": {...}, "floor": {...}}}.
def pair_path_errors(real_trials, csv_draws, plan):
    import itertools
    errors = {}
    for test in plan:
        real_tracks = [PE.start_frame(*PE.load(trial["csv"])) for trial in real_trials.get(test, [])]
        sim_tracks = [PE.start_frame(*PE.load(csv_path)) for csv_path in csv_draws.get(test, [])]
        if not real_tracks or not sim_tracks:
            continue
        sim_pairs = [PE.pair_errors(real_track, sim_track) for real_track in real_tracks for sim_track in sim_tracks]
        floor_pairs = [PE.pair_errors(first, second) for first, second in itertools.combinations(real_tracks, 2)]
        errors[test] = {"sim": PE.summarise(sim_pairs), "floor": PE.summarise(floor_pairs) if floor_pairs else None}
    return errors


# Markdown sections for a K-draw verification: rms per set, per-test table, path errors
# over all pairs, and the per-feature distribution table (replaces the single-draw one).
def distribution_report(results, targets, run_plan, real_trials, set_names):
    def mean_sd(stats):
        return f"{stats['mean']:.4g} ± {stats['sd']:.3g}" if stats else "–"

    def z_text(value):
        return "–" if value is None else f"{value:.2f}"

    lines = ["", f"## Distribution comparison ({results[set_names[0]]['sim_repeats']} sim draws per set)", "",
             "Scored with `optimize/dist_score.py`: **mean z** = (sim mean − real mean) / pooled sd "
             "(effect size, what the optimiser minimises); **spread z** = log(sim sd / real sd) over its "
             "sampling error, signed: > 0 sim more variable than the rover (bistable features score "
             "high), < 0 sim more consistent; the loss penalises only > 0 unless --spread-sides both; "
             "**Welch z** = mean difference over its standard error (|z| < 2: not distinguishable with "
             "these trial counts).", "",
             "| set | rms (loss) | rms mean z | rms spread z (both directions) | rms spread z (penalised) | missing |",
             "|---|---|---|---|---|---|"]
    for set_name in set_names:
        distribution = results[set_name]["distribution"]
        lines.append(f"| {set_name} | {distribution['rms']:.2f} | {distribution['rms_mean']:.2f} | "
                     f"{distribution['rms_spread']:.2f} | {distribution['rms_spread_penalised']:.2f} | "
                     f"{len(distribution['missing'])} |")
    lines += ["", "### Per test", "",
              "| test | real n | " + " | ".join(f"{name} rms mean z | {name} rms spread z" for name in set_names) + " |",
              "|---|---|" + "---|---|" * len(set_names)]
    for test in run_plan:
        if test not in targets or not targets[test]["features"]:
            continue
        cells = []
        for set_name in set_names:
            per_test = results[set_name]["distribution"]["per_test"].get(test, {})
            cells += [f"{per_test.get('rms_mean', float('nan')):.2f}", f"{per_test.get('rms_spread', float('nan')):.2f}"]
        lines.append(f"| {test} | {len(real_trials.get(test, []))} | " + " | ".join(cells) + " |")
    lines += ["", "### Path errors over every sim draw × real repeat (medians)", "",
              "| test | real-vs-real floor (endpoint cm / mean cm / heading °) | "
              + " | ".join(f"{name} (endpoint / mean / heading)" for name in set_names) + " |",
              "|---|---|" + "---|" * len(set_names)]
    for test in run_plan:
        floor = next((results[name]["pair_paths"].get(test, {}).get("floor") for name in set_names
                      if results[name]["pair_paths"].get(test)), None)
        floor_text = (f"{floor['endpoint_cm']:.1f} / {floor['mean_cm']:.1f} / {floor['heading_deg']:.1f}"
                      if floor else "– (1 real repeat)")
        cells = []
        for set_name in set_names:
            sim_errors = results[set_name]["pair_paths"].get(test, {}).get("sim")
            cells.append(f"{sim_errors['endpoint_cm']:.1f} / {sim_errors['mean_cm']:.1f} / {sim_errors['heading_deg']:.1f}"
                         if sim_errors else "–")
        lines.append(f"| {test} | {floor_text} | " + " | ".join(cells) + " |")
    lines += ["", "### Per feature", "",
              "| test.feature | real mean ± sd (n) | " + " | ".join(
                  f"{name} mean ± sd | mean z | spread z | Welch z" for name in set_names) + " |",
              "|---|---|" + "---|---|---|---|" * len(set_names)]
    for test, target in targets.items():
        for feature, real in target["features"].items():
            key = f"{test}.{feature}"
            cells = []
            for set_name in set_names:
                distribution = results[set_name]["distribution"]
                stats = results[set_name]["feat_stats"].get(test, {}).get(feature)
                cells += [mean_sd(stats), z_text(distribution["parts_mean"].get(key)),
                          z_text(distribution["parts_spread"].get(key)), z_text(distribution["parts_welch"].get(key))]
            lines.append(f"| {key} | {real['mean']:.4g} ± {real['sigma']:.3g} ({real['n']}) | " + " | ".join(cells) + " |")
    return lines


# 1) real trials: recorded (--real-from) or freshly driven with homing to each start;
# 2) targets = real feature mean +- spread per test;
# 3) simulate the battery under the baseline and the calibrated parameters and score
#    both on the SAME real data (rms z, start-aligned path errors);
# 4) write report.md, results.json, compare plots and path maps.
def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--surface", default="carpet")
    parser.add_argument("--calibrated", required=True, help="calibrated surfaces/*.yaml")
    parser.add_argument("--baseline", default="baseline",
                    help="'baseline' (schema start + floor band) or another yaml")
    parser.add_argument("--tests", default="T1,T2,T4")
    parser.add_argument("--combine-mode", default="min", choices=["min", "average", "multiply"],
                    help="friction combine mode for the CALIBRATED set (use the one it was "
                         "fitted with, e.g. average for concrete_physics.yaml)")
    parser.add_argument("--baseline-combine", default="min", choices=["min", "average", "multiply"],
                    help="combine mode for the baseline set (min = how the sim ran before)")
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--sim-repeats", type=int, default=1,
                    help="Isaac draws per parameter set (battery repeats in one launch); "
                         ">= 2 scores distributions with optimize/dist_score.py")
    parser.add_argument("--spread-weight", type=float, default=1.0,
                    help="weight of the spread terms in the loss (with --sim-repeats >= 2)")
    parser.add_argument("--spread-sides", choices=DS.SPREAD_SIDES, default="upper",
                    help="upper (default): loss penalises only a sim MORE variable than the rover")
    parser.add_argument("--real-from", default=None)
    parser.add_argument("--keep-bringup", action="store_true")
    parser.add_argument("--allow-approximate", action="store_true")
    args = parser.parse_args()

    config = CLP.load_config(str(CLP.CONFIG))
    test_paths = [CLP.resolve_test(test.strip()) for test in args.tests.split(",") if test.strip()]
    plan = {test_stem: F.load_sequence(str(sequence_path)) for test_stem, sequence_path in test_paths}
    scoring = {test: config["scoring"].get(test, []) for test in plan}
    out_dir = HERE / "runs" / f"verify_{datetime.datetime.now():%Y%m%d_%H%M%S}"
    out_dir.mkdir(parents=True)
    log = CLP.Log(out_dir / "verify.log")
    measured = CAL.load_measured(str(CLP.SC / "optimize" / "measured.yaml"))
    param_sets = {"baseline": load_theta(args.baseline, args.surface, measured),
            "calibrated": load_theta(args.calibrated, args.surface, measured)}
    changed_keys = [key for key in C.OPTIMISABLE if abs(param_sets["baseline"][key] - param_sets["calibrated"][key]) > 1e-9]
    log(f"[verify] parameter sets differ in: "
        + ", ".join(f"{key} {param_sets['baseline'][key]:.4g} -> {param_sets['calibrated'][key]:.4g}" for key in changed_keys))

    # ---- fresh real data ----
    rover = camera = tracker = None
    try:
        if args.real_from:
            real_trials = CLP.load_real_from(args.real_from, plan)
            sys.path.insert(0, str(CLP.SC / "viz"))
            from metric_overlay import load_calib
            H_m2img = load_calib(str(CLP.SC / "calib" / "grid_calib.json"))[1]
        else:
            from camera_track import CameraTrack
            from rover_link import RoverLink
            from localizer import FusedTracker
            fusion_cfg = config.get("fusion", {})
            camera = CameraTrack(allow_approximate=args.allow_approximate)
            camera.latency_s = fusion_cfg.get("cam_latency_s", 0.0)
            CLP.camera_check(camera, log)
            H_m2img = camera.H_m2img
            rover = RoverLink(log=log, logfile=str(out_dir / "rover_agent.log"), fusion_cfg=fusion_cfg)
            rover.open()
            ST.set_guard(rover, config)
            tracker = FusedTracker(camera, rover, cam_latency_s=fusion_cfg.get("cam_latency_s", 0.2),
                                   gain=fusion_cfg.get("gain", 0.3))
            live_view = CLP.LiveView(camera, out_dir, False)
            real_trials = CLP.real_phase(rover, camera, tracker, config, plan, args.repeats, out_dir, log, live_view)
            park_pose = config.get("park")
            if park_pose:
                try:
                    CLP.go_to_pose(rover, tracker, (park_pose["x"], park_pose["y"], math.radians(park_pose["yaw"])),
                                   config, log=log)
                except Exception as exc:
                    log(f"[real] park failed: {exc}")
    finally:
        if tracker is not None and tracker is not camera:
            tracker.close()
        if rover is not None:
            rover.close(stop_bringup=not args.keep_bringup)
        if camera is not None:
            camera.close()
    targets = CLP.build_targets(real_trials, plan, scoring, log)

    # ---- sim under each parameter set, scored on the SAME real data ----
    results = {}
    run_plan = {test: plan[test] for test in plan if real_trials.get(test)}
    for set_name, theta in param_sets.items():
        log(f"[verify] sim with {set_name} parameters")
        combine_mode = args.combine_mode if set_name == "calibrated" else args.baseline_combine
        log(f"[verify]   friction combine mode {combine_mode}")
        csv_draws = CLP.run_battery_repeats(theta, run_plan, out_dir / f"sim_{set_name}", combine_mode,
                                            repeats=args.sim_repeats, shuffle_seed=0)
        sim_csvs = {test: csv_paths[0] for test, csv_paths in csv_draws.items()}
        draw_features = {test: [F.extract(*F.load_csv(csv_path), run_plan[test]) for csv_path in csv_draws[test]]
                         for test in run_plan}
        sim_features = (draw_features if args.sim_repeats > 1
                        else {test: draws[0] for test, draws in draw_features.items()})
        loss, feature_count, z_scores = CLP.score(sim_features, targets, args.spread_weight, args.spread_sides)
        distribution = (DS.score(draw_features, targets, args.spread_weight, args.spread_sides)
                        if args.sim_repeats > 1 else None)
        path_errors = {}
        for test in run_plan:
            test_dir = out_dir / test
            test_dir.mkdir(exist_ok=True)
            per_repeat = []
            for rep_index, real_trial in enumerate(real_trials[test]):
                metrics = CLP.compare_png(real_trial["csv"], sim_csvs[test], test_dir / f"compare_{set_name}_rep{rep_index+1}.png",
                                    test_dir / f"metrics_{set_name}_rep{rep_index+1}.json", f"{test} {set_name}")
                if metrics:
                    per_repeat.append(metrics)
            path_errors[test] = {key: float(np.mean([metrics[key] for metrics in per_repeat]))
                        for key in ("endpoint_err_m", "mean_err_m", "heading_err_deg")} if per_repeat else {}
        results[set_name] = {"loss": loss, "rms_z": math.sqrt(loss / max(feature_count, 1)), "z": z_scores,
                         "paths": path_errors, "csvs": sim_csvs, "sim_repeats": args.sim_repeats,
                         "feats": {test: {key: value for key, value in draws[0].items() if CLP.is_scored(key, scoring.get(test, []))}
                                   for test, draws in draw_features.items()}}
        if distribution is not None:
            results[set_name]["distribution"] = {key: value for key, value in distribution.items()}
            results[set_name]["feat_stats"] = {
                test: {feature: {"mean": stats[0], "sd": stats[1], "n": stats[2]}
                       for feature, stats in DS.summarize(draws).items() if CLP.is_scored(feature, scoring.get(test, []))}
                for test, draws in draw_features.items()}
            results[set_name]["pair_paths"] = pair_path_errors(real_trials, csv_draws, run_plan)
        log(f"[verify] {set_name}: rms_z={results[set_name]['rms_z']:.2f}  z={z_scores}")
    for test in run_plan:                   # one map per test with both sim paths
        try:
            CLP.path_maps(test, real_trials[test], results["baseline"]["csvs"][test],
                          results["calibrated"]["csvs"][test], out_dir / test, H_m2img, log,
                          "red = baseline sim, cyan = calibrated sim")
        except Exception as exc:
            log(f"[viz] {test}: {exc}")

    # ---- report ----
    baseline, calibrated = results["baseline"], results["calibrated"]
    report_lines = [f"# Held-out verification — {args.surface}", "",
         f"{datetime.datetime.now():%Y-%m-%d %H:%M} · fresh real trials: "
         + ", ".join(f"{test} ×{len(real_trials[test])}" for test in run_plan), "",
         "Changed parameters: " + ", ".join(f"`{key}` {param_sets['baseline'][key]:.4g} → "
                                            f"{param_sets['calibrated'][key]:.4g}" for key in changed_keys), "",
         "| metric | baseline sim | calibrated sim |", "|---|---|---|",
         (f"| rms feature error (σ units, one sim draw) | {baseline['rms_z']:.2f} | {calibrated['rms_z']:.2f} |"
          if args.sim_repeats == 1 else
          f"| rms z, distribution loss ({args.sim_repeats} sim draws; mean + spread terms) | "
          f"{baseline['rms_z']:.2f} | {calibrated['rms_z']:.2f} |")]
    for test in run_plan:
        for key, label, scale in (("endpoint_err_m", "endpoint error", 100), ("mean_err_m", "mean path error", 100),
                            ("heading_err_deg", "final heading error", 1)):
            unit = "cm" if scale == 100 else "°"
            if baseline["paths"].get(test) and calibrated["paths"].get(test):
                report_lines.append(f"| {test} {label} | {baseline['paths'][test][key]*scale:.1f} {unit} | {calibrated['paths'][test][key]*scale:.1f} {unit} |")
    if args.sim_repeats > 1:
        report_lines += distribution_report(results, targets, run_plan, real_trials, ["baseline", "calibrated"])
    else:
        report_lines += ["", "## Per-feature (real mean vs sim)", "",
              "| test.feature | real | baseline sim | calibrated sim | z baseline | z calibrated |",
              "|---|---|---|---|---|---|"]
        for test, target in targets.items():
            for feature, value in target["features"].items():
                report_lines.append(f"| {test}.{feature} | {value['mean']:.4f} ± {value['sigma']:.4f} | "
                         f"{baseline['feats'].get(test, {}).get(feature, float('nan')):.4f} | "
                         f"{calibrated['feats'].get(test, {}).get(feature, float('nan')):.4f} | "
                         f"{baseline['z'].get(f'{test}.{feature}')} | {calibrated['z'].get(f'{test}.{feature}')} |")
    report_lines += ["", "Path errors are start-aligned and averaged over the real repeats. "
          "`<test>/paths_map.png|mp4`: real (green) vs baseline sim (red) vs calibrated sim (cyan) "
          "on the overhead camera view."]
    (out_dir / "report.md").write_text("\n".join(report_lines) + "\n")
    (out_dir / "results.json").write_text(json.dumps(
        {key: {field: field_value for field, field_value in value.items() if field != "csvs"} for key, value in results.items()},
        indent=2, default=float))
    log(f"[verify] rms_z baseline {baseline['rms_z']:.2f} -> calibrated {calibrated['rms_z']:.2f}; "
        f"report {out_dir/'report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
