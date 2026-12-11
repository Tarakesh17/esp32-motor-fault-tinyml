#!/usr/bin/env python3
"""Checks that the LR feature port reproduces the accuracy recorded in SESSION_LOG.md
(2026-08-23 13:51: "93.9% LOO-CV (RF), 93.5% (LogReg)"). Writes results/validate_port.txt."""
import os
import numpy as np
from sklearn.metrics import accuracy_score
from sklearn.ensemble import RandomForestClassifier
from detectors import lr_features, lr_model, load_z, fs_of

SETS = {
    "R1+R1b (the 13:51 log entry)": (["healthy_test.csv", "healthy_s02.csv", "healthy_s03.csv"],
                                     ["fault_test.csv", "fault_s02.csv", "fault_s03.csv"]),
    "R3 (files named in current train_baseline.py)": (["healthy_r3s1.csv", "healthy_r3s2.csv", "healthy_r3s3.csv"],
                                                      ["fault_r3s1.csv", "fault_r3s2.csv", "fault_r3s3.csv"]),
}
lines = []
for name, files in SETS.items():
    X, y, s = [], [], []
    for lab, fl in enumerate(files):
        for f in fl:
            F, _ = lr_features(load_z(f), fs_of(f))
            X.append(F); y += [lab] * len(F); s += [f] * len(F)
    X, y, s = np.vstack(X), np.array(y), np.array(s)
    for cn, fac in [("LogReg", lr_model),
                    ("RF", lambda: RandomForestClassifier(n_estimators=300, max_depth=6,
                                                          class_weight="balanced", random_state=42))]:
        acc = [accuracy_score(y[s == t], fac().fit(X[s != t], y[s != t]).predict(X[s == t])) for t in np.unique(s)]
        lines.append(f"{name:48s} {cn:6s} LOSO mean={np.mean(acc):.3f} per-session={[round(a, 2) for a in acc]}")
out = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "head_to_head", "validate_port.txt"))
os.makedirs(os.path.dirname(out), exist_ok=True)
open(out, "w").write("\n".join(lines) + "\n")
print("\n".join(lines))
