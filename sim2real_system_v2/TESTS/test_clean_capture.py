#!/usr/bin/env python3
"""Offline test of the artifact-free still (stream.capture_clean), no camera needed:

    cd sim2real_calib && python3 -m pytest -q capture/test_clean_capture.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from stream import capture_clean    # noqa: E402


# Stands in for LatestFrame: hands out a prepared list of frames, one new frame per read.
class FakeStream:
    def __init__(self, frames):
        self.frames, self.counter = frames, 0

    def opened(self):
        return True

    def wait_first(self, timeout=20.0):
        return self.frames[0]

    def read(self):
        frame = self.frames[self.counter % len(self.frames)]
        self.counter += 1
        return frame, 0.0, self.counter


# A static scene: a grey floor with two "tape" lines.
def scene():
    image = np.full((240, 320, 3), 90, np.uint8)
    image[100:110, :] = (200, 120, 40)
    image[:, 150:160] = (200, 120, 40)
    return image


# The scene with H.264-like damage: a few 16 x 16 macroblocks smeared green.
def damaged(image, blocks):
    image = image.copy()
    for row, column in blocks:
        image[row * 16:(row + 1) * 16, column * 16:(column + 1) * 16] = (30, 200, 30)
    return image


def test_median_removes_transient_macroblocks():
    clean = scene()
    rng = np.random.default_rng(1)
    frames = []
    for index in range(15):
        noisy = np.clip(clean.astype(int) + rng.integers(-3, 4, clean.shape), 0, 255).astype(np.uint8)
        frames.append(damaged(noisy, [(index % 5, 3 + index % 7), (6, index % 10)]) if index % 3 == 0 else noisy)
    capture = capture_clean(FakeStream(frames), n=15, settle_s=0.0)
    assert capture.n_total == 15 and capture.n_damaged == 5
    assert not capture.scene_moving
    assert np.abs(capture.frame.astype(int) - clean).max() <= 3     # artifacts gone, only noise
    assert len(capture.frames) == 10                                 # damaged frames left out


def test_moving_scene_is_flagged():
    frames = [np.roll(scene(), shift, axis=1) for shift in range(0, 60, 4)]
    capture = capture_clean(FakeStream(frames), n=15, settle_s=0.0)
    assert capture.scene_moving and "SCENE MOVING" in capture.describe()
