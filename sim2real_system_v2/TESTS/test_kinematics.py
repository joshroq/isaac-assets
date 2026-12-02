"""optimize/kinematics.py on synthetic tracks from a rover with KNOWN kinematics - no Isaac,
no hardware. A synthetic rover follows the turning-centre model with a command delay and
a first-order lag, sampled at the camera's 30 Hz (optionally with camera noise); the
descriptors must recover what was put in.

    python3 -m pytest -q sim2real_calib/optimize/test_kinematics.py
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import features as F       # noqa: E402
import kinematics as K     # noqa: E402

SEQUENCES = HERE.parent / "parallel" / "sequences"
B = K.TRACK_M


# Track of a rover obeying the ICR model (y_l, y_r, x_v) with a pure command delay and a
# first-order lag (time constant tau) on its body twist; camera-rate samples, optional noise.
def synthetic_track(steps, y_l=B / 2, y_r=-B / 2, x_v=0.0, delay=0.0, tau=0.05,
                    rate_hz=30.0, noise_m=0.0, noise_rad=0.0, seed=0):
    dt = 0.002
    total = sum(entry["duration"] for entry in steps) + 1.5
    times = np.arange(0.0, total, dt)
    boundaries = np.cumsum([0.0] + [entry["duration"] for entry in steps])

    # Commanded (v, w) at time s (zero before 0 and after the sequence).
    def command(s):
        index = np.searchsorted(boundaries, s, side="right") - 1
        if s < 0 or index >= len(steps):
            return 0.0, 0.0
        return steps[index]["linear"], steps[index]["angular"]

    x = y = heading = 0.0
    twist = np.zeros(3)
    rows = []
    for s in times:
        linear, angular = command(s - delay)
        left_speed, right_speed = K.track_speeds(linear, angular)
        target_w = (right_speed - left_speed) / (y_l - y_r)
        target = np.array([(right_speed * y_l - left_speed * y_r) / (y_l - y_r), x_v * target_w, target_w])
        twist += (target - twist) * min(1.0, dt / tau)
        heading += twist[2] * dt
        x += (math.cos(heading) * twist[0] - math.sin(heading) * twist[1]) * dt
        y += (math.sin(heading) * twist[0] + math.cos(heading) * twist[1]) * dt
        rows.append((s, x, y, heading))
    rows = np.array(rows)
    sample_t = np.arange(0.0, total, 1.0 / rate_hz)
    rng = np.random.default_rng(seed)
    track_x = np.interp(sample_t, rows[:, 0], rows[:, 1]) + rng.normal(0, noise_m, len(sample_t))
    track_y = np.interp(sample_t, rows[:, 0], rows[:, 2]) + rng.normal(0, noise_m, len(sample_t))
    track_yaw = np.interp(sample_t, rows[:, 0], rows[:, 3]) + rng.normal(0, noise_rad, len(sample_t))
    return sample_t, track_x, track_y, np.arctan2(np.sin(track_yaw), np.cos(track_yaw))


def load(name):
    return F.load_sequence(str(SEQUENCES / f"{name}.yaml"))


def test_ideal_differential_drive_has_unit_gains_and_chi_one():
    steps = load("K03_arc_sweep_slow")
    result = K.descriptors(*synthetic_track(steps), steps)
    assert abs(result["k_icr_chi"] - 1.0) < 0.03
    assert abs(result["k_icr_off"]) < 0.005 and abs(result["k_icr_xv"]) < 0.005
    gains = [value for name, value in result.items() if name.startswith(("k_wgain@", "k_vgain@"))]
    assert gains and all(abs(gain - 1.0) < 0.05 for gain in gains)


def test_turning_centre_is_recovered_with_camera_noise():
    steps = load("K04_arc_sweep_mid")
    truth = {"y_l": 0.16, "y_r": -0.12, "x_v": 0.03}
    result = K.descriptors(*synthetic_track(steps, **truth, noise_m=0.0012, noise_rad=math.radians(0.36)), steps)
    assert abs(result["k_icr_yl"] - truth["y_l"]) < 0.01
    assert abs(result["k_icr_yr"] - truth["y_r"]) < 0.01
    assert abs(result["k_icr_xv"] - truth["x_v"]) < 0.01
    assert abs(result["k_icr_chi"] - (truth["y_l"] - truth["y_r"]) / B) < 0.06
    assert abs(result["k_icr_off"] - 0.02) < 0.01


def test_spin_yaw_gain_is_track_over_icr_spread():
    steps = load("K02_rotation_sweep")
    result = K.descriptors(*synthetic_track(steps, y_l=0.2, y_r=-0.2), steps)
    expected_gain = B / 0.4                                   # w = 2 w_c (B/2) / (y_l - y_r)
    assert abs(result["k_wgain@rot0.80"] - expected_gain) < 0.03
    assert abs(result["k_icr_chi"] - 0.4 / B) < 0.05
    assert abs(result["k_wasym@rot0.80"]) < 0.03              # symmetric rover


def test_delay_rise_and_stop_follow_the_dynamics():
    steps = load("K01_translation_sweep")
    delay, tau = 0.12, 0.10
    result = K.descriptors(*synthetic_track(steps, delay=delay, tau=tau), steps)
    assert abs(result["k_delay@tr0.20"] - (delay + tau * math.log(1 / 0.9))) < 0.04
    # the 0.25 s smoothing widens a rise by ~0.06 s - identical on the real and sim side
    assert abs(result["k_rise@tr0.20"] - tau * math.log(9)) < 0.09
    assert result["k_stop@tr0.20"] > delay                      # stops only after the delay
    assert abs(result["k_vgain@tr0.20"] - 1.0) < 0.03


def test_ramp_lag_measures_the_command_delay():
    steps = load("K07_acceleration_ramps")
    result = K.descriptors(*synthetic_track(steps, delay=0.25, tau=0.03), steps)
    assert abs(result["k_ramplag@ramp_lin_slow"] - 0.28) < 0.06
    assert abs(result["k_ramplag@ramp_yaw_slow"] - 0.28) < 0.06


def test_pulses_and_transitions():
    pulses = load("K08_short_pulses")
    result = K.descriptors(*synthetic_track(pulses, tau=0.03), pulses)
    assert abs(result["k_pulse@pulse_rot0.8x1.00"] - 1.0) < 0.1
    transitions = load("K06_direction_transitions")
    lagged = K.descriptors(*synthetic_track(transitions, tau=0.15), transitions)
    fast = K.descriptors(*synthetic_track(transitions, tau=0.03), transitions)
    assert lagged["k_lag@trans_direct_reversal"] > fast["k_lag@trans_direct_reversal"]


def test_unlabelled_sequence_gets_labels_from_its_commands():
    steps = load("R2_spin_rates")
    result = K.descriptors(*synthetic_track(steps), steps)
    assert {"k_wgain@rot0.40", "k_wgain@rot1.00", "k_icr_chi"} <= set(result)


def test_features_extract_includes_kinematic_descriptors():
    steps = load("K02_rotation_sweep")
    feats = F.extract(*synthetic_track(steps), steps)
    assert "k_wgain@rot0.40" in feats and "omega_ss" in feats   # new and legacy side by side
