"""real_trials/intake.py + optimize/kinematic_report.py helpers on synthetic data - no hardware.

    python3 -m pytest -q sim2real_calib/real_trials/test_intake.py
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "optimize"))
import intake as I              # noqa: E402
import kinematic_report as KR   # noqa: E402


# A rover turning at a stepped yaw rate: the gyro sees it at true time, the camera `lag` later.
def turning_rover(lag, gyro_sign=1.0):
    true_t = np.arange(0.0, 20.0, 0.002)
    yaw_rate = np.where((true_t % 4.0) < 2.0, 0.6, -0.6) * (true_t > 1.0)
    yaw = np.cumsum(yaw_rate) * 0.002
    camera_t = np.arange(0.0, 20.0, 1 / 30.0)
    camera = {"t": camera_t + lag, "x": np.full_like(camera_t, 0.5), "y": np.full_like(camera_t, 0.5),
              "yaw": np.interp(camera_t, true_t, yaw)}
    gyro_t = np.arange(0.0, 20.0, 0.05)
    gyro = {"t": gyro_t, "wz": gyro_sign * np.interp(gyro_t, true_t, yaw_rate)}
    return camera, gyro


def test_gyro_lag_recovers_the_camera_lag_and_sign():
    for lag in (0.35, 0.6, 0.9):
        camera, gyro = turning_rover(lag)
        result = I.gyro_lag(camera, gyro, 18.0)
        assert abs(result["lag_s"] - lag) <= 0.03 and result["correlation"] > 0.9 and result["sign"] == 1
    camera, gyro = turning_rover(0.6, gyro_sign=-1.0)               # IMU mounted upside down
    flipped = I.gyro_lag(camera, gyro, 18.0)
    assert abs(flipped["lag_s"] - 0.6) <= 0.03 and flipped["sign"] == -1


def test_no_alignment_without_turning():
    camera, gyro = turning_rover(0.6)
    gyro["wz"] = gyro["wz"] * 0.0
    assert I.gyro_lag(camera, gyro, 18.0) is None


def test_wheel_speed_from_centimetre_odometer():
    times = np.arange(0.0, 2.0, 0.05)
    odometer = np.floor((0.2 * times) * 100) / 100                  # 0.2 m/s, 1 cm resolution
    assert abs(I.window_slope(times, odometer, 1.0, 2.0) - 0.2) < 0.015


def test_report_parses_command_levels():
    assert KR.parse_group("tr0.30") == ("tr", 0.30, None)
    assert KR.parse_group("crawl0.04") == ("tr", 0.04, None)
    assert KR.parse_group("rot1.60") == ("rot", None, 1.60)
    assert KR.parse_group("arc0.26k-0.5") == ("arc", 0.26, -0.5)
    assert KR.parse_group("pulse_rot0.8x0.25") is None
