"""Spread of the tracking results (Table II): per-trial RMSE standard deviation,
bootstrap 95% confidence interval of the pooled RMSE, and the fraction of each
trial spent locked. Uses the same trials (seeds 0 to 199) as run_tracking.py.

    python experiments/run_spread.py          # writes results/spread.json
"""
import json, sys
import numpy as np
sys.path.insert(0, ".")
sys.path.insert(0, "experiments")
from run_tracking import trial, rms

N, BOOT = 200, 1000


def summarize(speed, mode):
    raws, filts, locked = [], [], []
    for s in range(N):
        r, f, l = trial(s, mode, speed)
        raws.append(np.array(r[3:])); filts.append(np.array(f[3:])); locked.append(l)
    rng = np.random.default_rng(1)

    def boot(trials):
        vals = []
        for _ in range(BOOT):
            idx = rng.integers(0, N, N)
            x = np.concatenate([trials[i] for i in idx if len(trials[i])])
            vals.append(np.sqrt(np.mean(x ** 2)))
        return [float(v) for v in np.percentile(vals, [2.5, 97.5])]

    per_r = np.array([rms(x) for x in raws]); per_f = np.array([rms(x) for x in filts])
    return {
        "pooled_raw_rmse_deg": rms(np.concatenate(raws)),
        "pooled_kalman_rmse_deg": rms(np.concatenate(filts)),
        "per_trial_raw_sd_deg": float(np.nanstd(per_r, ddof=1)),
        "per_trial_kalman_sd_deg": float(np.nanstd(per_f, ddof=1)),
        "raw_ci95_deg": boot(raws),
        "kalman_ci95_deg": boot(filts),
        "locked_fraction": float(np.mean(locked)),
    }


if __name__ == "__main__":
    out = {}
    for speed in (0.5, 0.2):
        out[str(speed)] = {m: summarize(speed, m) for m in ("fixed", "closed")}
        print(speed, json.dumps(out[str(speed)], indent=1))
    json.dump(out, open("results/spread.json", "w"), indent=2)
