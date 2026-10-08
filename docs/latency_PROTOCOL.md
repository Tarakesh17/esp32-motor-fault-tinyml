# Item 10 — latency: what "~1.1 s" is, and how to measure it properly

## Verdict from the project files: ESTIMATED, not measured

- `report/make_report.py` line 421–423 is the source: its "Measured latency"
  column lists "~2.6 s (12 windows x 213 ms)" and "~1.1 s (fast lane, 6 windows)".
  Both are arithmetic from the firmware constants, not stopwatch readings.
- No timing log, scope trace, or onset→alarm video exists anywhere in `~/mpmc`.
- The arithmetic: window 128 samples @300 Hz = 427 ms, hop 64 = 213.3 ms.
  Normal latch = 12 consecutive windows > ×1.40 → 12 × 213.3 ms = **2.56 s**.
  Fast lane (`if(faultRun>=6 && curRatio>1.90) faultRun=12;` in
  `15_selftrain.ino:442`) → alarm on the 6th exceeding window → 1.07–1.28 s
  *if the first window already exceeds ×1.40 at onset*.
- That last assumption only holds for very large steps (see `results/summary.md`
  §1: a ×1.6 step needs 62% of the window post-onset before it crosses ×1.40).

## What the offline replay измеряет (results/summary.md §2)

`replay_latency.py` replays real healthy vibration through the exact V11 port
with a step gain at random phase, 300 onsets per gain: at ×2.2 the median is
**~1.3 s (all fast-lane)**; at ×1.6 the median is **~3.3 s (normal latch)**.
Quote these as "offline replay on recorded signals", not as device measurements.

## How to get a real measured number (test build + script, this folder)

1. Flash `latency_test_build/` (identical to v11.1 except the `[TEST]` blocks:
   serial `f`/`n` inject a ×2.2/×1.6 vibration step with a sample-exact onset
   timestamp; every FAULT latch prints `[lat] onset->FAULT <s> s ...`).
   Does NOT modify the shipped `15_selftrain.ino`.
2. TRAIN HEALTHY → START MONITORING → wait for HEALTHY.
3. `python3 collect_latency.py --trials 10 --gain fast` then `--gain normal`.
4. Report: n, median, range, path (fast/normal) per gain. 10 trials × 2 gains
   takes ~10 min (15 s re-settle between trials).

Build verified 2026-10-03 with arduino-cli 1.5.1 / esp32 core 3.3.11:
`Sketch uses 1002267 bytes (76%) ... Global variables use 50852 bytes (15%)`
(+928 B flash, +24 B RAM vs the stock v11.1 build).
