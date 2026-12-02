#!/usr/bin/env python3
"""Check the workspace fence and every test's start pose on the live overhead camera.

Draws on one live frame (through the grid homography): the workspace fence (red), every
test's configured start pose with the rover footprint (yellow), its homing pre-goal
(magenta), and - where a station is already taught - the taught pose (orange). Fails if a
start pose or pre-goal lies outside the fence; the saved image is for checking by eye
that the fence and every footprint sit on the test floor. Does not move the rover.

    python3 real_trials/check_workspace.py --surface concrete            # all 12 tests
    python3 real_trials/check_workspace.py --tests quick --out /tmp/ws.png
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/real_trials/check_workspace.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import json
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
SC = HERE.parent
for sub in ("loop", "capture"):
    sys.path.insert(0, str(SC / sub))
sys.path.insert(0, str(HERE))

import dataset as D                     # noqa: E402
import stations as ST                   # noqa: E402
from homing import load_config, CONFIG  # noqa: E402


# Metres -> pixels for a list of (x, y) points.
def to_pixels(H_m2img, points_m):
    return cv2.perspectiveTransform(np.float64(points_m).reshape(-1, 1, 2), H_m2img).reshape(-1, 2)


# Rover footprint (~0.26 x 0.22 m) corners at a pose, in metres.
def footprint(x, y, yaw):
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    return np.array([[.13, .11], [.13, -.11], [-.13, -.11], [-.13, .11]]) @ rotation.T + [x, y]


# Draw the fence, start poses, pre-goals and taught stations onto `frame`; return the
# names of poses outside the fence.
def draw_workspace(frame, H_m2img, config, tests):
    fence_x, fence_y = config["workspace"]["x"], config["workspace"]["y"]
    fence_px = to_pixels(H_m2img, [[fence_x[0], fence_y[0]], [fence_x[1], fence_y[0]],
                                   [fence_x[1], fence_y[1]], [fence_x[0], fence_y[1]]])
    cv2.polylines(frame, [np.int32(fence_px)], True, (0, 0, 255), 2, cv2.LINE_AA)
    cv2.putText(frame, "workspace fence (rover centre must stay inside)", tuple(np.int32(fence_px[3]) + [5, 18]),
                cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 255), 1, cv2.LINE_AA)
    run_in_m = config["homing"].get("run_in_m", 0.15)
    outside = []
    for test in tests:
        pose = config["start_poses"].get(test) or config["start_poses"]["default"]
        yaw = math.radians(pose["yaw"])
        pre_goal = (pose["x"] - run_in_m * math.cos(yaw), pose["y"] - run_in_m * math.sin(yaw))
        for label, (check_x, check_y) in (("start", (pose["x"], pose["y"])), ("pre-goal", pre_goal)):
            if not (fence_x[0] <= check_x <= fence_x[1] and fence_y[0] <= check_y <= fence_y[1]):
                outside.append(f"{test} {label}")
        centre_px, nose_px = to_pixels(H_m2img, [[pose["x"], pose["y"]],
                                                 [pose["x"] + .1 * math.cos(yaw), pose["y"] + .1 * math.sin(yaw)]])
        cv2.polylines(frame, [np.int32(to_pixels(H_m2img, footprint(pose["x"], pose["y"], yaw)))], True,
                      (0, 200, 255), 1, cv2.LINE_AA)
        cv2.arrowedLine(frame, tuple(np.int32(centre_px)), tuple(np.int32(nose_px)), (0, 255, 255), 2, tipLength=.3)
        cv2.circle(frame, tuple(np.int32(to_pixels(H_m2img, [pre_goal])[0])), 3, (255, 0, 255), -1)
        cv2.putText(frame, test.split("_")[0], tuple(np.int32(centre_px) + [6, -6]), cv2.FONT_HERSHEY_SIMPLEX,
                    .4, (0, 255, 255), 1, cv2.LINE_AA)
        station = ST.load_station(test)
        if station is not None:
            taught_x, taught_y, taught_yaw = station["camera_pose"]
            taught_px, taught_nose_px = to_pixels(H_m2img, [[taught_x, taught_y],
                                                            [taught_x + .1 * math.cos(taught_yaw),
                                                             taught_y + .1 * math.sin(taught_yaw)]])
            cv2.circle(frame, tuple(np.int32(taught_px)), 6, (0, 140, 255), 2, cv2.LINE_AA)
            cv2.line(frame, tuple(np.int32(taught_px)), tuple(np.int32(taught_nose_px)), (0, 140, 255), 2)
    cv2.putText(frame, "yellow: start poses + footprint   magenta: homing pre-goals   orange: taught "
                "stations   red: fence", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1, cv2.LINE_AA)
    return outside, fence_px


# Command line: grab a frame, draw, save, show for 5 s, report.
def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--surface", help="saves to rig_profiles/<surface>/workspace.png")
    parser.add_argument("--tests", default="full", help="full | quick | comma list")
    parser.add_argument("--config", default=str(CONFIG))
    parser.add_argument("--out", help="image path (default rig_profiles/<surface>/workspace.png)")
    parser.add_argument("--image", help="draw on a saved frame instead of the live stream")
    args = parser.parse_args()
    config = load_config(args.config)
    tests = list(D.resolve_tests(args.tests))
    H_m2img = np.asarray(json.loads((SC / "calib" / "grid_calib.json").read_text())["H_m2img"], float)
    if args.image:
        frame = cv2.imread(args.image)
    else:
        from stream import LatestFrame
        camera_stream = LatestFrame()
        try:
            frame = camera_stream.wait_first(15) if camera_stream.opened() else None
        finally:
            camera_stream.release()
    if frame is None:
        sys.exit("no overhead frame (Pi streaming? another viewer holding UDP 5000?)")
    outside, fence_px = draw_workspace(frame, H_m2img, config, tests)
    out_path = Path(args.out) if args.out else (SC / "rig_profiles" / (args.surface or "unnamed") / "workspace.png")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), frame)
    print(f"wrote {out_path}")
    if os.environ.get("DISPLAY"):
        cv2.imshow("workspace check", frame)
        cv2.waitKey(5000)
        cv2.destroyAllWindows()
    image_h, image_w = frame.shape[:2]
    if not ((fence_px >= 0) & (fence_px < [image_w, image_h])).all():
        print("WARNING: the fence reaches outside the camera view - the rover can be lost near its edges")
    if outside:
        print("FAIL: outside the fence: " + ", ".join(outside) + " - edit loop/loop_config.yaml "
              "(workspace / start_poses)")
        return 1
    print("OK: every start pose and pre-goal is inside the fence - check the image by eye")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
