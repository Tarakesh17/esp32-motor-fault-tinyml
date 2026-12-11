#!/usr/bin/env python3
"""
Item 8 - slow-onset test, offline part.

Real healthy vibration (Z axis, 300 Hz) is looped to ~20 min and multiplied by a
gain profile g(t) that mimics a growing fault. V11 (exact firmware port) is
calibrated on the first 15 s at g = 1, then monitors. Because V11's decision
path only sees window RMS, and RMS(g*x) = g*RMS(x), this is an exact test of the
algorithm for the given RMS trajectory. Whether real added masses produce those
RMS steps is what the bench protocol (PROTOCOL.md) confirms.

Profiles:  exponential growth to x2, linear ramp to x2, mass-like stairs.
Also reports a NON-DEPLOYED mitigation: a drift advisory when the baseline exceeds
x1.40 of its calibrated value.

    python3 simulate_slow_onset.py
"""
import os, sys, csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "07_head_to_head"))
from detectors import V11, FS, HOP, HOP_S, SAMPLES, load_z, frames, win_rms, OFF_FILE

OUT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "slow_onset"))
os.makedirs(OUT, exist_ok=True)

NOISE_SETS = {
    "R3 healthy (p95/median 1.16)": ["healthy_r3s1.csv", "healthy_r3s2.csv", "healthy_r3s3.csv"],
    "R1b healthy (p95/median 1.24)": ["healthy_s02.csv", "healthy_s03.csv"],
}
T_TOTAL = 20 * 60          # s
T0 = 30.0                  # fault starts growing at 30 s (after 15 s calibration + 15 s steady)
OFF_THR = V11.calibrate_off(win_rms(frames(load_z(OFF_FILE))[0]))
ALPHA = 0.01
WIN_PER_S = FS / HOP
K_CRIT = np.log(1 + 0.15 * ALPHA) * WIN_PER_S          # per second
TAU = 1 / (ALPHA * WIN_PER_S)


def healthy_loop(files):
    z = np.concatenate([load_z(f) for f in files])
    reps = int(np.ceil(T_TOTAL * FS / len(z)))
    return np.tile(z, reps)[: int(T_TOTAL * FS)]


def run(z, gain_fn):
    t = np.arange(len(z)) / FS
    zz = z * gain_fn(t)
    W, te = frames(zz)
    rms = win_rms(W)
    base0, _ = V11.calibrate_base(win_rms(frames(z[: int(15 * FS)])[0]))
    det = V11(base0, OFF_THR)
    res = det.run(rms, anchor_ratio=1.40)
    a = res["alarms"]
    d = np.where(res["drift"])[0]
    g_at = lambda k: float(gain_fn(np.array([te[k]]))[0])
    return dict(te=te, res=res, base0=base0,
                alarmed=bool(a), t_alarm=float(te[a[0]]) if a else None,
                gain_at_alarm=g_at(a[0]) if a else None,
                t_drift=float(te[d[0]]) if len(d) else None,
                final_base_ratio=float(res["base"][-1] / base0),
                final_ratio=float(np.median(res["ratio"][-20:])))


def exp_profile(D):
    return lambda t: np.minimum(2.0, np.where(t < T0, 1.0, 2.0 ** ((t - T0) / D)))


def lin_profile(T):
    return lambda t: np.minimum(2.0, np.where(t < T0, 1.0, 1.0 + (t - T0) / T))


def stair_profile(step, dwell):
    return lambda t: np.minimum(2.0, 1.0 + step * np.floor(np.maximum(t - T0, 0) / dwell + (t >= T0)))


def main():
    rows = []
    examples = {}
    for nname, files in NOISE_SETS.items():
        z = healthy_loop(files)
        for D in [10, 30, 60, 90, 120, 180, 300, 600]:
            r = run(z, exp_profile(D))
            rows.append(dict(noise=nname, profile="exponential to x2", param=f"doubling {D} s",
                             growth_pct_per_s=round(100 * np.log(2) / D, 2), **{k: r[k] for k in
                             ("alarmed", "t_alarm", "gain_at_alarm", "t_drift", "final_base_ratio", "final_ratio")}))
            if nname.startswith("R3") and D in (30, 300):
                examples[f"exponential, doubling {D} s"] = r
        for T in [10, 30, 60, 120, 240, 600]:
            r = run(z, lin_profile(T))
            rows.append(dict(noise=nname, profile="linear ramp to x2", param=f"over {T} s",
                             growth_pct_per_s=round(100 / T, 2), **{k: r[k] for k in
                             ("alarmed", "t_alarm", "gain_at_alarm", "t_drift", "final_base_ratio", "final_ratio")}))
        for step in [0.05, 0.10, 0.15, 0.20, 0.30, 0.45]:
            for dwell in [10, 30, 60, 120]:
                r = run(z, stair_profile(step, dwell))
                rows.append(dict(noise=nname, profile="stairs (+step every dwell) to x2",
                                 param=f"+{int(step*100)}% every {dwell} s",
                                 growth_pct_per_s=round(100 * step / dwell, 2), **{k: r[k] for k in
                                 ("alarmed", "t_alarm", "gain_at_alarm", "t_drift", "final_base_ratio", "final_ratio")}))
                if nname.startswith("R3") and (step, dwell) in [(0.10, 60), (0.30, 60)]:
                    examples[f"stairs +{int(step*100)}% every {dwell} s"] = r

    keys = list(rows[0].keys())
    with open(os.path.join(OUT, "slow_onset_results.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)

    def f(v, nd=1):
        return "-" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))

    L = ["# Item 8 - slow-onset simulation results\n",
         "Generated by `simulate_slow_onset.py`.\n",
         f"- V11 constants: alpha = {ALPHA}, {WIN_PER_S:.4f} windows/s -> baseline time constant tau = {TAU:.1f} s.",
         f"- Drift-follow only runs while ratio < 1.15, so the baseline can keep up with an exponentially growing "
         f"fault only if the steady lag ratio 1 + (e^(k*dt) - 1)/alpha stays below 1.15, i.e. k < "
         f"{K_CRIT:.5f} /s ({100*K_CRIT:.2f} %/s, doubling time {np.log(2)/K_CRIT:.0f} s).",
         "- Prediction: faults that grow slower than that are absorbed into the baseline and never alarm.\n",
         "Fault growth starts at t = 30 s and stops at x2.0 of the calibrated vibration. Simulation runs to 20 min. "
         "`drift advisory` = the time when baseline > 1.40 x calibrated baseline (NOT in the firmware; a proposed mitigation).\n"]
    for nname in NOISE_SETS:
        L.append(f"## Noise: {nname}\n")
        L.append("| Profile | Setting | Growth (%/s, initial) | Alarm? | Alarm at (s) | Gain at alarm | Drift advisory at (s) | Final baseline / calibrated | Final ratio |")
        L.append("|---|---|---|---|---|---|---|---|---|")
        for r in rows:
            if r["noise"] != nname:
                continue
            L.append(f"| {r['profile']} | {r['param']} | {r['growth_pct_per_s']} | {'YES' if r['alarmed'] else '**no**'} | "
                     f"{f(r['t_alarm'])} | {f(r['gain_at_alarm'],2)} | {f(r['t_drift'])} | {r['final_base_ratio']:.2f} | {r['final_ratio']:.2f} |")
        L.append("")
    open(os.path.join(OUT, "summary.md"), "w").write("\n".join(L) + "\n")

    # figure: example traces
    fig, axes = plt.subplots(len(examples), 1, figsize=(8, 2.1 * len(examples)), sharex=False)
    for ax, (name, r) in zip(np.atleast_1d(axes), examples.items()):
        te = r["te"]; res = r["res"]
        m = te < 600
        ax.plot(te[m], res["ratio"][m], lw=0.5, color="#5BA4D6", label="RMS / baseline")
        ax.plot(te[m], res["base"][m] / r["base0"], lw=1.2, color="#F2A23C", label="baseline / calibrated")
        ax.axhline(1.40, color="#E0533D", ls="--", lw=0.8)
        ax.axhline(1.15, color="#9BA3B4", ls=":", lw=0.8)
        if r["t_alarm"] and r["t_alarm"] < 600:
            ax.axvline(r["t_alarm"], color="#E0533D", lw=2, alpha=0.5, label="FAULT alarm")
        ax.set_title(f"{name}: {'ALARM at %.0f s' % r['t_alarm'] if r['alarmed'] else 'absorbed, no alarm'}", fontsize=9)
        ax.set_ylim(0.6, 2.4); ax.tick_params(labelsize=7)
        ax.legend(fontsize=6, loc="upper left")
    np.atleast_1d(axes)[-1].set_xlabel("time (s)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_slow_onset_examples.png"), dpi=160); plt.close(fig)
    print("\n".join(L))


if __name__ == "__main__":
    main()
