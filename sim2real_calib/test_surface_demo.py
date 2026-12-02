"""Calibration reuse regressions; no camera, ROS, GPU or rover required."""
import importlib.util
import io
import json
import os
import tempfile
import unittest
from argparse import Namespace
from contextlib import ExitStack, redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch


spec = importlib.util.spec_from_file_location(
    "surface_demo", Path(__file__).with_name("surface_demo.py"))
demo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(demo)


class CalibrationReuseTest(unittest.TestCase):
    def test_saved_missing_and_explicit_calibration(self):
        # saved grid/stickers, grid mode, force, named steps, expected child scripts
        grid = "calib/calibrate_grid.py"
        camera = ["calib/camera_exposure.py", "calib/calibrate_stickers.py",
                  "loop/camera_guard.py"]
        cases = [
            (True, True, "auto", False, [], []),
            (False, True, "auto", False, [], [grid, grid]),
            (True, False, "auto", False, [], camera),
            (False, False, "auto", False, [], [grid, grid, *camera]),
            (True, True, "verify", False, [], [grid]),
            (True, True, "calibrate", False, [], [grid, grid]),
            (True, True, "auto", True, [], [grid, grid, *camera]),
            (True, True, "auto", False, ["grid"], [grid, grid]),
            (True, True, "auto", False, ["camera"], camera),
        ]
        for saved_grid, saved_stickers, mode, force, steps, expected in cases:
            with self.subTest(case=(saved_grid, saved_stickers, mode, force, steps)):
                with tempfile.TemporaryDirectory() as folder, ExitStack() as stack:
                    root = Path(folder)
                    calib = root / "calib"
                    calib.mkdir()
                    for name, saved in (("grid_calib.json", saved_grid),
                                        ("sticker_config.json", saved_stickers)):
                        if saved:
                            (calib / name).write_text("{}")
                    (calib / "camera_settings.json").write_text(
                        json.dumps({"points_px": [[10, 20], [30, 40], [50, 60]]}))
                    before = {p: p.read_bytes() for p in calib.iterdir()}
                    stack.enter_context(patch.object(demo, "SC", root))
                    run = stack.enter_context(patch.object(demo, "run", return_value=0))
                    stack.enter_context(patch.object(demo, "tracking_rate", return_value=1.0))
                    stack.enter_context(redirect_stdout(io.StringIO()))
                    args = Namespace(grid=mode, recalibrate=force, steps=steps,
                                     surface="light_carpet", grid_size="1", grid_spacing="0.25")
                    demo.step_grid(args)
                    demo.step_camera(args)
                    self.assertEqual([c.args[0][1] for c in run.call_args_list], expected)
                    for p, data in before.items():
                        self.assertEqual(p.read_bytes(), data)
                    if mode == "verify":
                        self.assertIn("--verify", run.call_args_list[0].args[0])

    def test_optimise_command_only_runs_optimise(self):
        with ExitStack() as stack:
            stack.enter_context(patch.dict(os.environ, SURFACE_DEMO_REEXEC="1"))
            stack.enter_context(patch("sys.argv", ["surface_demo.py", "--surface",
                                                   "light_carpet", "optimise"]))
            stack.enter_context(patch.object(demo, "load_state", return_value={}))
            stack.enter_context(patch.object(demo, "mark"))
            steps = {s: stack.enter_context(patch.object(demo, "step_" + s, Mock()))
                     for s in demo.STEPS}
            stack.enter_context(redirect_stdout(io.StringIO()))
            self.assertEqual(demo.main(), 0)
            self.assertEqual([s for s, fn in steps.items() if fn.called], ["optimise"])
            self.assertEqual(steps["optimise"].call_args.args[0].tests, "full")


if __name__ == "__main__":
    unittest.main()
