"""
Shared replay code for the paper evidence pack.

Three detectors, replayed offline on the SAME raw ADXL345 recordings
(record.py CSVs, columns timestamp_us,x,y,z, Z axis used, ~300 Hz):

  1. LR   - v7-era logistic regression. Feature extractor and pipeline copied
            verbatim from ~/mpmc/ml/train_baseline.py (6 spectral features,
            256-sample Hann windows, 128 overlap, StandardScaler + balanced LR).
  2. kNN  - v10-era k=5 nearest neighbour over [log-RMS, jerk-ratio].
            The v10 source file no longer exists (only v11 backups survive), so
            the features are RECONSTRUCTED from the code guide
            (report/make_code_guide.py s4.1-4.2): Hann-windowed RMS -> log(max(rms,0.05));
            jerk ratio = var(diff(x)) / var(x). Plain 5-NN vote; the v10 novelty
            gate and RMS envelope are NOT reproduced.
  3. V11  - exact line-by-line port of processWindowEngine() and
            calibrateFromTake() in sketches/15_selftrain/15_selftrain.ino
            (128-sample window, hop 64, mean-centred RMS, x1.40 / 12 windows,
            fast lane x1.90 after 6, drift-follow below x1.15, snap-down on recovery).
"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RAW = os.path.normpath(os.path.join(HERE, "..", "data", "raw"))

FS = 300.0          # firmware SAMPLE_RATE / 08_collect SAMPLE_INTERVAL_US=3333
SAMPLES = 128       # firmware SAMPLES
HOP = 64            # firmware HOP
HOP_S = HOP / FS    # 0.2133 s per window
COLLECT_S = 15.0    # firmware COLLECT_MS
BUF_N = 48          # firmware BUF_N

# Recording blocks reconstructed from file mtimes (all 2026-08-23) + SESSION_LOG.md
ROUNDS = {
    "R1  (12:36-12:39)": {"healthy": ["healthy_test.csv"], "fault": ["fault_test.csv"]},
    "R1b (13:43-13:50)": {"healthy": ["healthy_s02.csv", "healthy_s03.csv"],
                          "fault": ["fault_s02.csv", "fault_s03.csv"]},
    "R2  (18:06-18:18)": {"healthy": ["healthy_r2s1.csv", "healthy_r2s2.csv", "healthy_r2s3.csv"],
                          "fault": ["fault_r2s1.csv", "fault_r2s2.csv", "fault_r2s3.csv",
                                    "fault_check_now.csv"]},
    "R3  (18:35-18:39)": {"healthy": ["healthy_r3s1.csv", "healthy_r3s2.csv", "healthy_r3s3.csv"],
                          "fault": ["fault_r3s1.csv", "fault_r3s2.csv", "fault_r3s3.csv"]},
}
OFF_FILE = "idle_check2.csv"      # motor stopped, z RMS 0.24 (idle_test.csv is NOT off: z RMS 5.3)
UNLABELLED = ["speed_check_healthy.csv", "stability_test.csv", "stability_test2.csv",
              "tap_test.csv", "fault_ab_test.csv", "fault_ab2.csv", "idle_test.csv"]


# ------------------------------------------------------------------ data
def load_z(fname):
    """Z-axis samples, session mean removed (gravity), as float64."""
    d = np.loadtxt(os.path.join(RAW, fname), delimiter=",", skiprows=1, ndmin=2)
    z = d[:, 3].astype(float)
    return z - z.mean()


def fs_of(fname):
    d = np.loadtxt(os.path.join(RAW, fname), delimiter=",", skiprows=1, ndmin=2)
    dt = np.diff(d[:, 0])
    dt = dt[(dt > 0) & (dt < 1e5)]
    return 1e6 / np.median(dt)


# ------------------------------------------------------------------ framing (firmware-identical)
def frames(z, n=SAMPLES, hop=HOP):
    """Windows exactly as engineTask emits them: first at sample n, then every hop.
    Returns (windows[k, n], t_end[k] seconds at window completion)."""
    starts = np.arange(0, len(z) - n + 1, hop)
    W = np.stack([z[s:s + n] for s in starts]) if len(starts) else np.zeros((0, n))
    t_end = (starts + n) / FS
    return W, t_end


def win_rms(W):
    c = W - W.mean(axis=1, keepdims=True)
    return np.sqrt((c ** 2).mean(axis=1))


# ------------------------------------------------------------------ V11 exact port
class V11:
    FAULT_RATIO = 1.40

    def __init__(self, base_rms=5.0, off_thr=0.60):
        self.base = base_rms
        self.off = off_thr
        self.base0 = base_rms

    # calibrateFromTake(which=1)
    @staticmethod
    def calibrate_base(rms_seq):
        n_win = int(np.floor((COLLECT_S - SAMPLES / FS) / HOP_S)) + 1   # windows inside 15 s take
        take = rms_seq[:n_win][::2][-BUF_N:]                            # (windowCount&1)==0, ring of 48
        return max(0.8, float(np.mean(take))), len(take)

    # calibrateFromTake(which=2)
    @staticmethod
    def calibrate_off(rms_seq):
        n_win = int(np.floor((COLLECT_S - SAMPLES / FS) / HOP_S)) + 1
        take = rms_seq[:n_win][::2][-BUF_N:]
        return max(0.45, float(np.mean(take)) * 3.0)

    def run(self, rms_seq, anchor_ratio=None):
        """Monitor a stream of window RMS values. Monitoring is (re)enabled on the
        first window (first CMD_TEST_TOGGLE branch: state = HEALTHY if rms>=offThr).
        Returns dict with per-window state, ratio, baseline, alarm indices, path."""
        base = self.base
        faultRun = okRun = 0
        state = None
        out_state, out_ratio, out_base, out_over = [], [], [], []
        alarms, paths, recov = [], [], []
        drift_flag = []
        for k, rms in enumerate(rms_seq):
            ratio = rms / base if base > 0.3 else 1.0
            if state is None:                          # toggle-on window
                state = "HEALTHY" if rms >= self.off else "IDLE"
            if rms < self.off:
                faultRun = 0
                okRun += 1
                state = "IDLE"
            else:
                over = ratio > self.FAULT_RATIO
                faultRun = faultRun + 1 if over else 0
                fast = False
                if faultRun >= 6 and ratio > 1.90:
                    faultRun = 12
                    fast = True
                if state != "FAULT":
                    if ratio < 1.15:
                        base += 0.01 * (min(rms, base * 1.25) - base)
                    okRun += 1
                    ns = "FAULT" if faultRun >= 12 else "HEALTHY"
                    if ns == "FAULT" and state != "FAULT":
                        alarms.append(k)
                        paths.append("fast" if fast else "normal")
                    state = ns
                else:
                    okRun = okRun + 1 if ratio < 1.20 else 0
                    ns = "HEALTHY" if okRun >= 6 else "FAULT"
                    if ns != state:
                        recov.append(k)
                        state = ns
                        if rms < base:
                            base = rms
            out_state.append(state)
            out_ratio.append(ratio)
            out_base.append(base)
            out_over.append(ratio > self.FAULT_RATIO and rms >= self.off)
            drift_flag.append(anchor_ratio is not None and base > anchor_ratio * self.base0)
        return dict(state=np.array(out_state), ratio=np.array(out_ratio),
                    base=np.array(out_base), over=np.array(out_over),
                    alarms=alarms, paths=paths, recov=recov,
                    drift=np.array(drift_flag))


# ------------------------------------------------------------------ LR (verbatim from train_baseline.py)
def lr_features(sig, fs, nperseg=256, noverlap=128):
    n = len(sig)
    if n < nperseg:
        return None, None
    n_windows = (n - noverlap) // (nperseg - noverlap)
    feats, tends = [], []
    for i in range(n_windows):
        start = i * (nperseg - noverlap)
        win = sig[start:start + nperseg] * np.hanning(nperseg)
        f = np.fft.rfftfreq(nperseg, 1 / fs)
        spec = np.abs(np.fft.rfft(win))
        rot_mask = (f >= 30) & (f <= 75)
        if not np.any(rot_mask):
            continue
        rot_peak_hz = f[rot_mask][np.argmax(spec[rot_mask])]
        rot_energy = np.sum(spec[rot_mask] ** 2)
        h2_mask = (f >= rot_peak_hz * 1.8) & (f <= rot_peak_hz * 2.2)
        h3_mask = (f >= rot_peak_hz * 2.7) & (f <= min(rot_peak_hz * 3.3, fs / 2))
        h2_energy = np.sum(spec[h2_mask] ** 2) if np.any(h2_mask) else 0
        h3_energy = np.sum(spec[h3_mask] ** 2) if np.any(h3_mask) else 0
        sub_mask = (f >= rot_peak_hz * 0.4) & (f <= rot_peak_hz * 0.6)
        sub_energy = np.sum(spec[sub_mask] ** 2) if np.any(sub_mask) else 0
        rms = np.sqrt(np.mean(win ** 2))
        feats.append([rms, rot_energy,
                      h2_energy / (rot_energy + 1e-6),
                      h3_energy / (rot_energy + 1e-6),
                      sub_energy / (rot_energy + 1e-6),
                      rot_peak_hz])
        tends.append((start + nperseg) / fs)
    return np.array(feats), np.array(tends)


def lr_model():
    from sklearn.linear_model import LogisticRegression
    from sklearn.pipeline import Pipeline
    from sklearn.preprocessing import StandardScaler
    return Pipeline([("scaler", StandardScaler()),
                     ("clf", LogisticRegression(max_iter=2000, class_weight="balanced"))])


# ------------------------------------------------------------------ kNN (v10 reconstruction)
def knn_features(z):
    W, t_end = frames(z)
    c = W - W.mean(axis=1, keepdims=True)
    h = np.hanning(SAMPLES)
    rms_h = np.sqrt(((c * h) ** 2).mean(axis=1))
    f1 = np.log(np.maximum(rms_h, 0.05))
    f2 = np.var(np.diff(c, axis=1), axis=1) / (np.var(c, axis=1) + 1e-9)
    return np.column_stack([f1, f2]), t_end


def knn_model():
    from sklearn.neighbors import KNeighborsClassifier
    from sklearn.pipeline import Pipeline
    from sklearn.preprocessing import StandardScaler
    return Pipeline([("scaler", StandardScaler()), ("clf", KNeighborsClassifier(n_neighbors=5))])


# ------------------------------------------------------------------ fair alarm latch
def latch_alarms(pos, hop_s, hold_s=12 * HOP_S):
    """Alarm event when positives persist >= hold_s (same 2.56 s rule as V11's 12 windows).
    Returns list of window indices where an alarm event starts (re-arms after a negative)."""
    need = int(round(hold_s / hop_s))
    run, events, armed = 0, [], True
    for k, p in enumerate(pos):
        run = run + 1 if p else 0
        if not p:
            armed = True
        if armed and run >= need:
            events.append(k)
            armed = False
    return events
