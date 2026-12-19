"""Virtual tracking trial: person walking at 0.5 m/s, 0.6 m surface range, 40 s window.

Compares (A) a fixed-bearing lock (angle frozen at first detection), (B) the closed-loop
lock-on of Algorithm 1 as printed, (C) the same with a 3 cm range deadband on the probe comparison (an ablation that is NOT in the paper),
each raw and Kalman filtered. Bearing error is measured against the simulated true bearing.
"""
import json, sys, dataclasses
import numpy as np
sys.path.insert(0, ".")
from radar.sim import Cylinder, Sensor
from radar.controller import LockOn, Params
from radar.kalman import Kalman

SPEED, RC, AMP, T_END = 0.5, 0.8, 60.0, 40.0   # m/s, centre range (0.6 m surface + 0.2 m radius), deg, s


def trial(seed, mode, SPEED=SPEED):
    rng = np.random.default_rng(seed)
    om = SPEED / RC / np.radians(AMP)           # rad/s so that peak tangential speed is SPEED
    ph = rng.uniform(0, 2 * np.pi)
    tgt = Cylinder(RC, lambda t: 90.0 + AMP * np.sin(om * t + ph))
    sen = Sensor(tgt, rng=rng)
    p = Params(tie_eps=0.03 if mode == "closed_deadband" else 0.0)
    ctl, kf = LockOn(p), Kalman()
    t, theta_fix, locked_t = 0.0, None, 0.0
    raw, filt, ts = [], [], []
    while t < T_END:
        if mode == "fixed" and theta_fix is not None:
            # fixed-bearing lock: keep pointing at the first-detection angle
            d = sen.measure(theta_fix, t)
            dt, rec = p.lock_wait + p.read_time, (theta_fix, d, 1)
            if d >= p.d_lock + p.margin:
                theta_fix = None
                ctl.lock, ctl.theta = False, 0.0
        else:
            rec, dt = ctl.step(sen.measure, t)
            if mode == "fixed" and ctl.lock:
                theta_fix = rec[0]
        t += dt
        th, d, lk = rec
        if lk:
            dh, thh = kf.update(d, th, dt)
            raw.append(th - tgt.bearing(t)); filt.append(thh - tgt.bearing(t)); ts.append(t)
            locked_t += dt
        else:
            kf = Kalman()
    return raw, filt, locked_t / T_END


def rms(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else float("nan")


def main(n=200, speed=SPEED):
    out = {"speed_m_s": speed, "params": dataclasses.asdict(Params()), "n_trials": n, "modes": {}}
    for mode in ("fixed", "closed", "closed_deadband"):
        R, F, L = [], [], []
        for s in range(n):
            r, f, l = trial(s, mode, speed)
            R += r[3:]; F += f[3:]; L.append(l)   # skip first 3 frames of filter start-up
        out["modes"][mode] = {"raw_rmse_deg": rms(R), "kalman_rmse_deg": rms(F),
                              "locked_fraction": float(np.mean(L))}
        print(mode, out["modes"][mode])
    out["lock_cycle_rate_hz"] = 1.0 / (3 * Params().read_time + Params().lock_wait)
    json.dump(out, open(f"results/tracking_{speed}ms.json", "w"), indent=2)


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 200, float(sys.argv[2]) if len(sys.argv) > 2 else SPEED)
