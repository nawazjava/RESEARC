"""Train and score the Random Forest on synthetic frames (4,200 train/test pool, 100 trees)."""
import json, sys, time
import numpy as np
sys.path.insert(0, ".")
from sklearn.model_selection import train_test_split
from sklearn.metrics import f1_score, classification_report
from radar.classifier import make_frames, train, CLASSES

rng = np.random.default_rng(0)
X, y = make_frames(4200, rng)
Xtr, Xte, ytr, yte = train_test_split(X, y, test_size=0.25, random_state=0, stratify=y)
clf = train(Xtr, ytr)
pred = clf.predict(Xte)
f1 = f1_score(yte, pred, average="weighted")
clf.set_params(n_jobs=1)
t0 = time.perf_counter()
for _ in range(200):
    clf.predict(Xte[:1])
lat_ms = (time.perf_counter() - t0) / 200 * 1e3
rep = classification_report(yte, pred, target_names=CLASSES, output_dict=True)
res = {"weighted_f1": float(f1), "single_frame_latency_ms_this_machine": lat_ms,
       "per_class_f1": {c: rep[c]["f1-score"] for c in CLASSES}}
print(json.dumps(res, indent=2))
json.dump(res, open("results/classifier.json", "w"), indent=2)
