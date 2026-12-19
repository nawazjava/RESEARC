# Closed-loop ultrasonic scanning radar (HC-SR04 + SG90 + Arduino Uno)

Code and virtual test bench for the paper "Simulation-Based Closed-Loop Bearing Tracking and
Synthetic-Data Classification for a Low-Cost Ultrasonic Radar" (N. Patel, P. G. Jamdade, M. M. Bhoomkar,
PVG's College of Engineering, Technology & Management, Pune).

* `firmware/radar_lockon/radar_lockon.ino`: Algorithm 1 on the Arduino. **Not yet run on hardware.**
* `radar/`: Python port of the controller, a virtual HC-SR04 (15 degree nearest-echo cone, noise,
  dropouts), the Kalman filter (Algorithm 2), the Random Forest stage and the host loop.
* `experiments/`: the virtual trials. `results/`: their JSON output.
* `tests/`: unit tests.

## Setup
    pip install -r requirements.txt
    python -m pytest -q tests

Run every command from the repository root.

## Reproduce the paper's simulated results
    python experiments/run_tracking.py 200 0.5   # Table II, 0.5 m/s rows
    python experiments/run_tracking.py 200 0.2   # Table II, 0.2 m/s rows
    python experiments/run_spread.py             # Table II spread, locked fraction, bootstrap CIs
    python experiments/run_classifier.py         # Sec. V-B weighted and per-class F1

All numbers in Section V and Table II of the paper come from these scripts. They are
simulations with assumed sensor, target and class models, not hardware measurements.

Tracking (200 trials of 40 s, surface range 0.6 m, target oscillating sinusoidally in bearing
between 30 and 150 degrees with the stated peak speed; bearing RMSE in degrees over locked frames,
per-trial standard deviation in parentheses):

| Controller | Peak speed | RMSE raw | RMSE Kalman | Time locked |
|---|---|---|---|---|
| Fixed-bearing lock | 0.5 m/s | 16.1 (0.8) | 16.1 (0.8) | 21% |
| Closed loop (Algorithm 1) | 0.5 m/s | 14.0 (1.1) | 14.7 (1.3) | 29% |
| Fixed-bearing lock | 0.2 m/s | 12.6 (1.6) | 12.6 (1.6) | 30% |
| Closed loop (Algorithm 1) | 0.2 m/s | 9.5 (0.6) | 8.4 (0.9) | 80% |

`run_tracking.py` also runs a 3 cm deadband ablation (`closed_deadband`), mentioned in the paper.

Classifier: weighted F1 is about 0.66 on a synthetic generator whose classes overlap by
construction (per-class F1 in `results/classifier.json`). It checks that the pipeline runs; it is
not an accuracy estimate for real returns. Inference time depends on the machine running the script.

## Modeling notes
* Lock-cycle timing. Simulation: `3 x 22 ms (reads) + 100 ms (servo wait) = 166 ms`, about 6.0 Hz
  for the closed loop; the fixed lock takes one read per cycle, `22 + 100 = 122 ms`, about 8.2 Hz
  (`lock_cycle_rate_hz` in `results/tracking_*.json`). Firmware estimate: `measureAt()` runs
  `delay(25)` before each of the three reads, and an echo at 0.6 m takes about 3.5 ms, so
  `3 x (25 + 3.5) + 100 + about 3 ms (serial output) = about 190 ms`, about 5.3 Hz. The paper
  reports both rates.
* A tie (`d+ == d-`) steers by `-delta`, in both the firmware and the Python port.

## Next step: real data
Log the JSON stream from the rig with a reference bearing (protractor and laser pointer), store
the raw CSV in `data/`, and compute every number from that file.
