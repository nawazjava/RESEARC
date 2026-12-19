import sys; sys.path.insert(0, ".")
import numpy as np
from radar.sim import Cylinder, Sensor, WALL_M
from radar.controller import LockOn, Params
from radar.kalman import Kalman
from radar.classifier import make_frames, train


def test_distance_formula():
    t_us = 4666.0                     # 0.8 m round trip
    assert abs(t_us * 3.43e-4 / 2 - 0.8) < 1e-3


def test_sensor_sees_wall_when_empty():
    s = Sensor(Cylinder(0.8, lambda t: 150.0), sigma=0.0, dropout=0.0)
    assert abs(s.measure(20.0, 0.0) - WALL_M) < 1e-9


def test_sensor_sees_target_in_cone():
    s = Sensor(Cylinder(0.8, lambda t: 90.0), sigma=0.0, dropout=0.0)
    assert abs(s.measure(90.0, 0.0) - 0.6) < 1e-6


def test_scan_acquires_and_locks():
    s = Sensor(Cylinder(0.8, lambda t: 90.0), sigma=0.0, dropout=0.0)
    c, t = LockOn(), 0.0
    for _ in range(60):
        _, dt = c.step(s.measure, t); t += dt
        if c.lock: break
    assert c.lock and 70 <= c.theta <= 110


def test_lock_released_when_target_leaves():
    tgt = Cylinder(0.8, lambda t: 90.0 if t < 3 else 150.0)
    s = Sensor(tgt, sigma=0.0, dropout=0.0)
    c, t = LockOn(), 0.0
    while t < 12:
        _, dt = c.step(s.measure, t); t += dt
    assert not c.lock or c.theta > 120


def test_kalman_reduces_noise():
    rng = np.random.default_rng(1); kf = Kalman(); e_raw, e_f = [], []
    for k in range(300):
        th = 90 + 0.5 * k * 0.167
        m = th + rng.normal(0, 1.4)
        _, tf = kf.update(0.6, m, 0.167)
        if k > 10: e_raw.append(m - th); e_f.append(tf - th)
    assert np.std(e_f) < np.std(e_raw)


def test_classifier_beats_chance():
    rng = np.random.default_rng(0)
    X, y = make_frames(1500, rng); clf = train(X[:1000], y[:1000])
    assert (clf.predict(X[1000:]) == y[1000:]).mean() > 0.5
