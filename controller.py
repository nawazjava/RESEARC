"""Python port of Algorithm 1 (closed-loop lock-on). Mirrors firmware/radar_lockon.ino."""
from dataclasses import dataclass


@dataclass
class Params:
    step: float = 5.0        # scan step, degrees
    d_lock: float = 0.8      # lock threshold D_L, m
    margin: float = 0.2      # release margin, m
    delta: float = 3.0       # probe offset, degrees
    kp: float = 2.0
    ki: float = 0.05
    kd: float = 0.8
    scan_wait: float = 0.30  # s per scan step (servo settle)
    lock_wait: float = 0.10  # s per lock cycle servo settle
    read_time: float = 0.022  # s per range read (assumed; sets the lock-cycle rate)
    tie_eps: float = 0.0     # 0 = Algorithm 1 as printed; >0 = ablation: |d+ - d-| < tie_eps gives e = 0 (m)


class LockOn:
    def __init__(self, p=None):
        self.p = p or Params()
        self.lock = False
        self.theta = 0.0
        self.i = 0.0
        self.e_prev = 0.0

    def step(self, measure, t):
        """One scan step or one lock cycle. ``measure(angle, t)`` returns range in m.
        Returns (record, elapsed_seconds). record = (theta, d, lock)."""
        p = self.p
        if not self.lock:
            d = measure(self.theta, t)
            rec = (self.theta, d, 0)
            dt = p.scan_wait + p.read_time
            if d < p.d_lock:
                self.lock, self.i, self.e_prev = True, 0.0, 0.0
            else:
                self.theta += p.step
                if self.theta > 180.0:
                    self.theta = 0.0
            return rec, dt
        dc = measure(self.theta, t)
        dp = measure(min(self.theta + p.delta, 180.0), t)
        dm = measure(max(self.theta - p.delta, 0.0), t)
        if dp >= p.d_lock + p.margin and dm >= p.d_lock + p.margin:
            e = 0.0
        elif abs(dp - dm) < p.tie_eps:
            e = 0.0
        else:
            e = p.delta if dp < dm else -p.delta
        self.i += e
        u = p.kp * e + p.ki * self.i + p.kd * (e - self.e_prev)
        self.e_prev = e
        self.theta = min(max(self.theta + u, 0.0), 180.0)
        rec = (self.theta, dc, 1)
        if dc >= p.d_lock + p.margin:
            self.lock, self.i = False, 0.0
        return rec, 3 * p.read_time + p.lock_wait
