"""Host layer (Algorithm 2): read JSON lines from the Arduino, filter, classify, alert.

Usage:  python -m radar.host /dev/ttyUSB0 model.joblib   (needs pyserial, paho-mqtt, joblib)
"""
import json, sys
import numpy as np
from .kalman import Kalman
from .classifier import CLASSES, PRIORITY


def run(lines, clf, publish=print):
    kf, prev = Kalman(), None
    for ln in lines:
        rec = json.loads(ln)
        th, d = rec["theta"], rec["d"]
        t = rec["t"] / 1000.0
        dt = 0.167 if prev is None else max(t - prev[2], 1e-3)
        dh, thh = kf.update(d, th, dt)
        if prev is not None and d < 3.5:
            x = np.array([[th, d, d - prev[1], th - prev[0]]])
            c = int(clf.predict(x)[0])
            if PRIORITY[c] >= 2:
                publish(json.dumps({"class": CLASSES[c], "d": d, "theta": th}))
        prev = (th, d, t)


if __name__ == "__main__":
    import serial, joblib
    port, model = sys.argv[1], sys.argv[2]
    ser = serial.Serial(port, 115200, timeout=1)
    run((l.decode() for l in iter(ser.readline, b"")), joblib.load(model))
