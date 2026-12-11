#!/usr/bin/env python3
"""
Item 7 - head-to-head replay of LR (v7 era), kNN (v10 era) and V11 on the same
raw recordings. Writes results/ (CSVs, summary.md, figures).

    python3 run_head_to_head.py
"""
import os, itertools, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from detectors import (ROUNDS, OFF_FILE, UNLABELLED, FS, HOP_S, load_z, fs_of, frames, win_rms,
                       V11, lr_features, lr_model, knn_features, knn_model, latch_alarms)

OUT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "head_to_head"))
os.makedirs(OUT, exist_ok=True)

# ------------------------------------------------------------ catalogue
SESS = []      # (file, label 0/1, round)
for rnd, d in ROUNDS.items():
    for f in d["healthy"]:
        SESS.append((f, 0, rnd))
    for f in d["fault"]:
        SESS.append((f, 1, rnd))
Z = {f: load_z(f) for f, _, _ in SESS}
Z[OFF_FILE] = load_z(OFF_FILE)
for f in UNLABELLED:
    Z[f] = load_z(f)
FSF = {f: fs_of(f) for f in Z}

LRF = {f: lr_features(Z[f], FSF[f]) for f in Z}          # (X, t_end)
KNF = {f: knn_features(Z[f]) for f in Z}
RMS = {f: win_rms(frames(Z[f])[0]) for f in Z}
LR_HOP = 128 / FS
OFF_THR = V11.calibrate_off(RMS[OFF_FILE])


def first_time(events, t_end):
    return float(t_end[events[0]]) if events else None


# ------------------------------------------------------------ LR / kNN with CV
def train_predict(kind, train_files, test_feats):
    if kind == "LR":
        X = np.vstack([LRF[f][0] for f, _ in train_files])
        y = np.concatenate([[lab] * len(LRF[f][0]) for f, lab in train_files])
        m = lr_model().fit(X, y)
        return m.predict(test_feats) == 1
    X = [KNF[f][0] for f, _ in train_files] + [KNF[OFF_FILE][0]]
    y = [np.full(len(KNF[f][0]), lab) for f, lab in train_files] + [np.full(len(KNF[OFF_FILE][0]), 2)]
    m = knn_model().fit(np.vstack(X), np.concatenate(y))
    return m.predict(test_feats) == 1


def eval_classifier(kind, protocol):
    rows = []
    for f, lab, rnd in SESS:
        if protocol == "LOSO":
            tr = [(g, l) for g, l, r in SESS if g != f]
        else:  # LORO
            tr = [(g, l) for g, l, r in SESS if r != rnd]
        feats, t_end = (LRF[f] if kind == "LR" else KNF[f])
        pos = train_predict(kind, tr, feats)
        hop = LR_HOP if kind == "LR" else HOP_S
        ev = latch_alarms(pos, hop)
        rows.append(dict(detector=kind, protocol=protocol, round=rnd.split()[0], file=f, label=lab,
                         windows=len(pos), pos_windows=int(pos.sum()), alarms=len(ev),
                         first_alarm_s=first_time(ev, t_end), minutes=len(Z[f]) / FS / 60))
    return rows


# ------------------------------------------------------------ V11
def eval_v11(cross_round=False):
    rows = []
    for rnd, d in ROUNDS.items():
        cal_rounds = [r for r in ROUNDS if r != rnd] if cross_round else [rnd]
        for cr in cal_rounds:
            for hc in ROUNDS[cr]["healthy"]:
                base, ntake = V11.calibrate_base(RMS[hc])
                for f, lab, r in SESS:
                    if r != rnd or f == hc:
                        continue
                    res = V11(base, OFF_THR).run(RMS[f])
                    _, t_end = frames(Z[f])
                    rows.append(dict(detector="V11", protocol="cross-round cal" if cross_round else "same-round cal",
                                     round=rnd.split()[0], file=f, label=lab, cal_file=hc, base=round(base, 3),
                                     windows=len(res["over"]), pos_windows=int(res["over"].sum()),
                                     alarms=len(res["alarms"]), first_alarm_s=first_time(res["alarms"], t_end),
                                     fast_lane=res["paths"].count("fast"),
                                     median_ratio=float(np.median(res["ratio"])),
                                     minutes=len(Z[f]) / FS / 60))
    return rows


def summarise(rows):
    import collections
    g = collections.OrderedDict()
    for r in rows:
        g.setdefault((r["detector"], r["protocol"]), []).append(r)
    out = []
    for (det, prot), rs in g.items():
        H = [r for r in rs if r["label"] == 0]
        F = [r for r in rs if r["label"] == 1]
        hw = sum(r["windows"] for r in H); hp = sum(r["pos_windows"] for r in H)
        fw = sum(r["windows"] for r in F); fp = sum(r["pos_windows"] for r in F)
        hmin = sum(r["minutes"] for r in H)
        hfa = sum(r["alarms"] for r in H)
        fdet = [r for r in F if r["alarms"] > 0]
        lat = [r["first_alarm_s"] for r in fdet]
        out.append(dict(detector=det, protocol=prot, n_healthy_runs=len(H), n_fault_runs=len(F),
                        healthy_window_FPR=100 * hp / hw if hw else float("nan"),
                        healthy_sessions_with_FA=f"{sum(1 for r in H if r['alarms'])}/{len(H)}",
                        false_alarms_per_min=hfa / hmin if hmin else float("nan"),
                        fault_window_TPR=100 * fp / fw if fw else float("nan"),
                        fault_sessions_detected=f"{len(fdet)}/{len(F)}",
                        median_first_alarm_s=float(np.median(lat)) if lat else None))
    return out


# ------------------------------------------------------------ splice test (healthy -> fault onset)
def splice_tests():
    rows = []
    for rnd, d in ROUNDS.items():
        H, Fs = d["healthy"], d["fault"]
        if len(H) < 2:
            continue
        tr = [(g, l) for g, l, r in SESS if r != rnd]          # LORO models for LR / kNN
        lr = lr_model().fit(np.vstack([LRF[g][0] for g, _ in tr]),
                            np.concatenate([[l] * len(LRF[g][0]) for g, l in tr]))
        Xk = [KNF[g][0] for g, _ in tr] + [KNF[OFF_FILE][0]]
        yk = [np.full(len(KNF[g][0]), l) for g, l in tr] + [np.full(len(KNF[OFF_FILE][0]), 2)]
        kn = knn_model().fit(np.vstack(Xk), np.concatenate(yk))
        for hc, hp in itertools.permutations(H, 2):
            base, _ = V11.calibrate_base(RMS[hc])
            for f in Fs:
                z = np.concatenate([Z[hp], Z[f]])
                t_splice = len(Z[hp]) / FS
                # V11
                W, t_end = frames(z)
                res = V11(base, OFF_THR).run(win_rms(W))
                ev = res["alarms"]
                pre = [k for k in ev if t_end[k] <= t_splice]
                post = [k for k in ev if t_end[k] > t_splice]
                rows.append(dict(detector="V11", round=rnd.split()[0], pre=hp, fault=f, cal=hc,
                                 false_alarms_pre=len(pre), detected=bool(post),
                                 latency_s=float(t_end[post[0]] - t_splice) if post else None,
                                 path=res["paths"][ev.index(post[0])] if post else None))
                # LR
                X, te = lr_features(z, FS)
                ev = latch_alarms(lr.predict(X) == 1, LR_HOP)
                pre = [k for k in ev if te[k] <= t_splice]; post = [k for k in ev if te[k] > t_splice]
                rows.append(dict(detector="LR", round=rnd.split()[0], pre=hp, fault=f, cal="LORO",
                                 false_alarms_pre=len(pre), detected=bool(post),
                                 latency_s=float(te[post[0]] - t_splice) if post else None, path=None))
                # kNN
                X, te = knn_features(z)
                ev = latch_alarms(kn.predict(X) == 1, HOP_S)
                pre = [k for k in ev if te[k] <= t_splice]; post = [k for k in ev if te[k] > t_splice]
                rows.append(dict(detector="kNN", round=rnd.split()[0], pre=hp, fault=f, cal="LORO",
                                 false_alarms_pre=len(pre), detected=bool(post),
                                 latency_s=float(te[post[0]] - t_splice) if post else None, path=None))
    return rows


def write_csv(path, rows):
    import csv
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def fmt(v, nd=1):
    if v is None or (isinstance(v, float) and np.isnan(v)):
        return "-"
    return f"{v:.{nd}f}" if isinstance(v, float) else str(v)


def main():
    rows = []
    for kind in ("LR", "kNN"):
        for prot in ("LOSO", "LORO"):
            rows += eval_classifier(kind, prot)
    v11_same = eval_v11(False)
    v11_cross = eval_v11(True)
    rows += v11_same + v11_cross
    write_csv(os.path.join(OUT, "session_level.csv"), rows)
    summ = summarise(rows)
    write_csv(os.path.join(OUT, "summary.csv"), summ)

    # per-round V11 breakdown
    per_round = summarise([dict(r, protocol=r["round"]) for r in v11_same])

    sp = splice_tests()
    write_csv(os.path.join(OUT, "splice_onset.csv"), sp)

    # RMS separation per round (explains V11 behaviour)
    sep = []
    for rnd, d in ROUNDS.items():
        h = np.concatenate([RMS[f] for f in d["healthy"]]); fa = np.concatenate([RMS[f] for f in d["fault"]])
        sep.append(dict(round=rnd, healthy_median_rms=float(np.median(h)), fault_median_rms=float(np.median(fa)),
                        ratio=float(np.median(fa) / np.median(h)),
                        healthy_p95_over_median=float(np.percentile(h, 95) / np.median(h))))
    write_csv(os.path.join(OUT, "rms_separation_by_round.csv"), sep)

    # unlabelled files through V11 (calibrated on R3 healthy_r3s1) for transparency
    base, _ = V11.calibrate_base(RMS["healthy_r3s1.csv"])
    unl = []
    for f in UNLABELLED:
        res = V11(base, OFF_THR).run(RMS[f])
        unl.append(dict(file=f, minutes=round(len(Z[f]) / FS / 60, 2), median_rms=float(np.median(RMS[f])),
                        v11_alarms=len(res["alarms"])))
    write_csv(os.path.join(OUT, "unlabelled_v11.csv"), unl)

    # ------------------------------------------------ markdown
    L = []
    L.append("# Item 7 - Head-to-head replay results\n")
    L.append("Generated by `run_head_to_head.py`. Do not edit by hand; re-run the script.\n")
    L.append(f"- Data: {sum(1 for s in SESS if s[1]==0)} healthy + {sum(1 for s in SESS if s[1]==1)} fault "
             f"recordings (~21.6 s each, Z axis, 300 Hz), 4 recording blocks, all 2026-08-23. OFF reference: `{OFF_FILE}` "
             f"-> V11 off-cutoff {OFF_THR:.2f}.")
    L.append("- Alarm rule for all detectors: positive windows sustained >= 2.56 s (V11's 12 x 213 ms latch). "
             "V11 also has its native x1.90 fast lane.")
    L.append("- LOSO = leave-one-session-out. LORO = leave-one-round-out (train on other recording blocks; closest to "
             "'new day'). V11 needs no fault data: it is calibrated from the first 15 s of ONE healthy session.\n")
    L.append("## Table A - false alarms and detection (session level)\n")
    L.append("| Detector | Protocol | Healthy runs | Healthy window FPR % | Healthy runs with >=1 false alarm | False alarms / min | Fault runs | Fault window TPR % | Fault runs alarmed | Median time to alarm (s) |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    for s in summ:
        L.append(f"| {s['detector']} | {s['protocol']} | {s['n_healthy_runs']} | {fmt(s['healthy_window_FPR'])} | "
                 f"{s['healthy_sessions_with_FA']} | {fmt(s['false_alarms_per_min'],2)} | {s['n_fault_runs']} | "
                 f"{fmt(s['fault_window_TPR'])} | {s['fault_sessions_detected']} | {fmt(s['median_first_alarm_s'])} |")
    L.append("\nV11 rows count every (calibration session, test session) pair, so a test file appears once per "
             "possible calibration session. Time to alarm is from monitor start with the fault already present "
             "(includes the 0.43 s first-window fill).\n")
    L.append("## Table B - V11 by recording block (same-round calibration)\n")
    L.append("| Block | Healthy window FPR % | Healthy false alarms / min | Fault window TPR % | Fault runs alarmed |")
    L.append("|---|---|---|---|---|")
    for s in per_round:
        L.append(f"| {s['protocol']} | {fmt(s['healthy_window_FPR'])} | {fmt(s['false_alarms_per_min'],2)} | "
                 f"{fmt(s['fault_window_TPR'])} | {s['fault_sessions_detected']} |")
    L.append("\n## Table C - RMS separation available to V11\n")
    L.append("| Block | Healthy median RMS | Fault median RMS | Fault / healthy | Healthy p95 / median |")
    L.append("|---|---|---|---|---|")
    for s in sep:
        L.append(f"| {s['round']} | {s['healthy_median_rms']:.2f} | {s['fault_median_rms']:.2f} | "
                 f"{s['ratio']:.2f} | {s['healthy_p95_over_median']:.2f} |")
    L.append("\n## Table D - onset test (healthy recording spliced into fault recording, same block)\n")
    L.append("| Detector | Streams | False alarms before onset | Onsets detected | Median latency (s) | Min / max latency (s) | Fast-lane alarms |")
    L.append("|---|---|---|---|---|---|---|")
    for det in ("LR", "kNN", "V11"):
        rs = [r for r in sp if r["detector"] == det]
        la = [r["latency_s"] for r in rs if r["detected"]]
        fl = sum(1 for r in rs if r.get("path") == "fast")
        L.append(f"| {det} | {len(rs)} | {sum(r['false_alarms_pre'] for r in rs)} | {sum(r['detected'] for r in rs)}/{len(rs)} | "
                 f"{fmt(float(np.median(la)) if la else None,2)} | "
                 f"{(fmt(min(la),2)+' / '+fmt(max(la),2)) if la else '-'} | {fl if det=='V11' else '-'} |")
    L.append("\nOnset streams use blocks with >=2 healthy runs (R1b, R2, R3). V11 calibrated on a different healthy run "
             "of the same block; LR/kNN trained leave-one-round-out.\n")
    with open(os.path.join(OUT, "summary.md"), "w") as fh:
        fh.write("\n".join(L) + "\n")

    # ------------------------------------------------ figures
    fig, ax = plt.subplots(figsize=(8, 3.6))
    pos, data, cols, labels = [], [], [], []
    for i, (rnd, d) in enumerate(ROUNDS.items()):
        h = np.concatenate([RMS[f] for f in d["healthy"]]); fa = np.concatenate([RMS[f] for f in d["fault"]])
        data += [h, fa]; pos += [i * 3, i * 3 + 1]; cols += ["#3FB57A", "#E0533D"]; labels += [rnd.split()[0] + "\nH", rnd.split()[0] + "\nF"]
    bp = ax.boxplot(data, positions=pos, widths=0.7, patch_artist=True, showfliers=False)
    for patch, c in zip(bp["boxes"], cols):
        patch.set_facecolor(c); patch.set_alpha(0.6)
    ax.set_xticks(pos); ax.set_xticklabels(labels, fontsize=8)
    ax.set_ylabel("window RMS, Z axis (m/s$^2$)")
    ax.set_title("Window RMS per recording block (healthy vs fault)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_rms_by_round.png"), dpi=160); plt.close(fig)

    # example timeline from R1b (largest separation)
    hc, hp, f = "healthy_s02.csv", "healthy_s03.csv", "fault_s02.csv"
    base, _ = V11.calibrate_base(RMS[hc])
    z = np.concatenate([Z[hp], Z[f]]); W, te = frames(z); res = V11(base, OFF_THR).run(win_rms(W))
    fig, ax = plt.subplots(figsize=(8, 3.2))
    ax.plot(te, res["ratio"], lw=0.8, label="RMS / baseline")
    ax.axhline(1.40, color="#E0533D", ls="--", lw=0.8, label="x1.40")
    ax.axhline(1.15, color="#9BA3B4", ls=":", lw=0.8, label="x1.15 drift gate")
    ax.axvline(len(Z[hp]) / FS, color="k", lw=0.8, label="onset (splice)")
    for k in res["alarms"]:
        ax.axvline(te[k], color="#E0533D", lw=2, alpha=0.5)
    ax.set_xlabel("time (s)"); ax.set_ylabel("ratio"); ax.legend(fontsize=7, loc="upper left")
    ax.set_title(f"V11 replay, R1b: {hp} -> {f} (cal {hc})")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_v11_onset_example.png"), dpi=160); plt.close(fig)

    print(open(os.path.join(OUT, "summary.md")).read())


if __name__ == "__main__":
    main()
