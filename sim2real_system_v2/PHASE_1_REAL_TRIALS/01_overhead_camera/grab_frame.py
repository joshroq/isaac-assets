#!/usr/bin/env python3
"""Take a clean still from the overhead stream, look at it, retake it until it is good.

The still is the per-pixel median of a short burst of frames (stream.capture_clean), so
transient H.264 artifacts (smeared / grey / green macroblocks) are removed as long as the
scene is still. The window shows the still and how many damaged frames were dropped:

    R  take a new frame        S / Enter  save it        Q / Esc  quit without saving

    python3 capture/grab_frame.py --out /tmp/grid.png
    python3 calib/calibrate_grid.py --image /tmp/grid.png --size 1 --spacing 0.25
    python3 calib/calibrate_stickers.py --image /tmp/stickers.png

Every calibration tool (calibrate_grid, calibrate_stickers, camera_exposure --tune,
camera_guard) already captures this way and has the same R key in its click window;
this tool is for keeping a frame or calibrating from a saved one.
"""
from __future__ import annotations

# -- snapshot copy (added by sim2real_system_v2/make_snapshot.py): run the original -------
if __name__ == "__main__":
    import os as _os, sys as _sys
    from pathlib import Path as _Path
    _SOURCE = "sim2real_calib/capture/grab_frame.py"
    for _root in _Path(__file__).resolve().parents:
        if (_root / _SOURCE).is_file() and not (_root / _SOURCE).samefile(__file__):
            _os.execv(_sys.executable, [_sys.executable, str(_root / _SOURCE), *_sys.argv[1:]])
    _sys.exit(f"{_Path(__file__).name} is a snapshot copy: run it inside the isaac-assets "
              f"repository ({_SOURCE})")
# -------------------------------------------------------------------------------------------

import argparse
import os
import sys
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent))
from stream import LatestFrame, capture_clean, caption      # noqa: E402


# Show the still, take a new one on R; return the capture to save or None (quit).
def review(source, capture, frames):
    window_name = "clean frame  (R new frame, S/Enter save, Q quit)"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, capture.frame.shape[1], capture.frame.shape[0])
    try:
        while True:
            cv2.imshow(window_name, caption(capture.frame.copy(), capture,
                                            "R = new frame   S/Enter = save   Q = quit"))
            pressed_key = cv2.waitKey(30) & 0xFF
            if pressed_key in (ord("r"), ord("R")):
                print("taking a new frame ...")
                capture = capture_clean(source, frames) or capture
                print(capture.describe())
            if pressed_key in (13, 10, ord("s")):
                return capture
            if pressed_key in (ord("q"), 27):
                return None
    finally:
        cv2.destroyWindow(window_name)


# Command line: capture, (review), save.
def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", default=None, help="image path (default capture/snapshots/clean_<time>.png)")
    parser.add_argument("--frames", type=int, default=15, help="frames in the median burst (~30 per second)")
    parser.add_argument("--no-preview", action="store_true", help="save the first capture without a window")
    args = parser.parse_args()
    source = LatestFrame()
    try:
        capture = capture_clean(source, args.frames)
        if capture is None:
            print("ERROR: no frames on UDP 5000 (Pi streaming? another viewer holding the port?)",
                  file=sys.stderr)
            return 3
        print(capture.describe())
        if not args.no_preview and os.environ.get("DISPLAY"):
            capture = review(source, capture, args.frames)
            if capture is None:
                print("not saved")
                return 1
    finally:
        source.release()
    out_path = Path(args.out) if args.out else \
        Path(__file__).resolve().parent / "snapshots" / f"clean_{time.strftime('%Y%m%d_%H%M%S')}.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), capture.frame)
    print(f"saved {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
