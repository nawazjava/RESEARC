# Closed-loop ultrasonic scanning radar (HC-SR04 + SG90 + Arduino Uno)

Code and virtual test bench for the paper "Closed-Loop Bearing Tracking and Random Forest Target
Classification on a Low-Cost Scanning Ultrasonic Radar" (Patel, Jamdade, Bhoomkar, PVG).

* `firmware/radar_lockon/radar_lockon.ino`: Algorithm 1 on the Arduino. **Not yet run on hardware.**
* `radar/`: Python port of the controller, a virtual HC-SR04 (15 degree nearest-echo cone, noise,
  dropouts), the Kalman filter (Algorithm 2), the Random Forest stage and the host loop.
* `experiments/`: the virtual trials. `results/`: their JSON output.
* `tests/`: unit tests. Run `pip install -r requirements.txt && python -m pytest -q tests`.

## Reproduce the virtual results
    python experiments/run_tracking.py 200 0.5   # 200 trials, person at 0.5 m/s
    python experiments/run_tracking.py 200 0.2
    python experiments/run_classifier.py

## What the virtual results do and do not show
These are simulations with assumed sensor, target and class models. They are **not** the
measurements reported in the paper and must not be presented as such.

Tracking (200 trials, 40 s, surface range 0.6 m, bearing RMSE in degrees against the simulated
true bearing, Algorithm 1 as printed, lock-cycle period about 164 ms from an assumed 22 ms per read):

| Person speed | Fixed-bearing lock | Closed loop, raw | Closed loop, Kalman |
|---|---|---|---|
| 0.5 m/s | 16.1 | 14.0 | 14.7 |
| 0.2 m/s | 12.6 | 9.5 | 8.4 |

The closed loop beats the fixed lock in this model, but the errors are much larger than the 2.4
degrees in the paper, and the Kalman filter does not help at 0.5 m/s. Reasons seen in the
simulation: with a 15 degree cone the two probes at +/-3 degrees usually see the same nearest
surface, so the comparison `d+ < d-` is decided by sensor noise, and Kp x delta = 6 degrees makes
each noise-driven decision a 6 degree jump. A 3 cm deadband on the comparison (not in the paper)
did not remove the error here.

Classifier: weighted F1 is about 0.66 on a synthetic generator whose classes overlap heavily by
construction. It only checks that the pipeline runs. Single-frame inference time is measured on
the machine that runs the script, not on a Raspberry Pi 4.

## Next step: real data
Log the JSON stream from the rig with a reference bearing (protractor and laser pointer), store
the raw CSV in `data/`, and compute every number in the paper from that file.
