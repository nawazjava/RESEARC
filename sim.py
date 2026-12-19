"""Virtual HC-SR04/SG90 rig: a nearest-echo range sensor with a 15 degree cone.

All distances are in metres and all angles in degrees (0 to 180, sensor at the origin).
The target is modelled as a vertical cylinder of radius ``a`` (a walking person seen in
plan view). The sensor returns the nearest surface inside its cone, as the real module does.
"""
import numpy as np

BEAM_DEG = 15.0
WALL_M = 3.0          # background wall used when nothing is in the cone
MAX_M = 4.0           # HC-SR04 maximum range, also returned on a dropout


class Cylinder:
    def __init__(self, centre_range, bearing_fn, radius=0.2):
        self.rc, self.bearing_fn, self.a = centre_range, bearing_fn, radius

    def bearing(self, t):
        return self.bearing_fn(t)

    def surface_range(self, t):
        return self.rc - self.a


class Sensor:
    def __init__(self, target, sigma=0.01, dropout=0.02, rng=None):
        self.target, self.sigma, self.dropout = target, sigma, dropout
        self.rng = rng or np.random.default_rng(0)

    def measure(self, angle_deg, t):
        """Nearest echo inside the cone centred on ``angle_deg`` at time ``t``."""
        rng = self.rng
        phi = np.radians(angle_deg + np.linspace(-BEAM_DEG / 2, BEAM_DEG / 2, 31))
        th = np.radians(self.target.bearing(t))
        c = np.array([self.target.rc * np.cos(th), self.target.rc * np.sin(th)])
        u = np.stack([np.cos(phi), np.sin(phi)])
        s = c @ u
        h = np.abs(c[0] * u[1] - c[1] * u[0])
        hit = (h < self.target.a) & (s > 0)
        d = WALL_M
        if hit.any():
            d = min(d, float(np.min(s[hit] - np.sqrt(self.target.a ** 2 - h[hit] ** 2))))
        if rng.random() < self.dropout:
            return MAX_M
        return float(np.clip(d + rng.normal(0, self.sigma), 0.02, MAX_M))
