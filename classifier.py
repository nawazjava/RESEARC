"""Synthetic frame generator and Random Forest classifier on [theta, d, dd, dtheta].

The generator is a software stand-in for labelled scans. Its class models are assumptions
(see README), so scores computed on it test the pipeline, not real-world accuracy.
"""
import numpy as np
from sklearn.ensemble import RandomForestClassifier

CLASSES = ["static obstacle", "person walking", "rolling vehicle", "UAV surrogate", "reject"]
PRIORITY = {0: 0, 1: 1, 2: 2, 3: 3, 4: 0}
DT = 0.167  # s between frames (about 6 Hz)


def make_frames(n, rng, sigma_d=0.01):
    """Return X (n,4) = [theta, d, dd, dtheta] and labels. 0.15 m <= d <= 3.5 m."""
    y = rng.integers(0, 5, n)
    X = np.zeros((n, 4))
    for k in range(n):
        c = y[k]
        th = rng.uniform(0, 180)
        d = rng.uniform(0.15, 3.5)
        if c == 0:                       # static: no motion, only sensor noise
            dd, dth = rng.normal(0, sigma_d * 1.4), rng.normal(0, 0.8)
        elif c == 1:                     # walking person: 0.3 to 1.4 m/s, any direction
            v, a = rng.uniform(0.3, 1.4), rng.uniform(0, 2 * np.pi)
            dd = v * np.cos(a) * DT + rng.normal(0, sigma_d)
            dth = np.degrees(v * np.sin(a) * DT / d) + rng.normal(0, 0.8)
        elif c == 2:                     # rolling vehicle: 0.8 to 3 m/s
            v, a = rng.uniform(0.8, 3.0), rng.uniform(0, 2 * np.pi)
            dd = v * np.cos(a) * DT + rng.normal(0, sigma_d)
            dth = np.degrees(v * np.sin(a) * DT / d) + rng.normal(0, 0.8)
        elif c == 3:                     # hovering UAV surrogate: jitter about a point
            dd, dth = rng.normal(0, 0.06), rng.normal(0, 2.5)
        else:                            # reject: dropouts and spurious jumps
            dd, dth = rng.normal(0, 0.8), rng.normal(0, 12.0)
        X[k] = [th, d, dd, dth]
    return X, y


def train(X, y, seed=0):
    return RandomForestClassifier(n_estimators=100, random_state=seed, n_jobs=-1).fit(X, y)
