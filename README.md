# Relative-Baseline Vibration Monitoring on a Low-Cost Microcontroller

ESP32-WROOM-32 + ADXL345 vibration monitor for small motors. Instead of a
frozen offline classifier, the firmware keeps a continuously-updated baseline
of "normal" and fires only when RMS exceeds baseline x 1.40 sustained ~2.6 s.
Steady running can never false-alarm — it *is* the baseline.

> Prototype wellness/educational aid, not a medical device. No clinical or
> industrial-safety claims. Small-motor demo only.

## Demo video

[![Motor fault detector demo](media/demo_thumbnail.jpg)](media/motor_fault_demo.mp4)

Four-minute bench demo (narrated, subtitled): clear the saved model, train
motor-off and healthy states from the browser dashboard, run the unstable-state
self-test, then load the shaft and watch the node latch FAULT and recover. The
motor runs from its own 12 V supply; the ESP32 is connected only to the ADXL345.

## Technical report

`paper/relative-baseline-vibration-monitoring-esp32-adxl345.pdf` — a 6-page
technical report on the relative-baseline detector, the head-to-head replay and
the measured limits. This is project documentation, not a published paper.

## Hardware

| Part | Notes |
|---|---|
| ESP32-WROOM-32 DevKit | brain, Wi-Fi AP + web UI |
| ADXL345 accelerometer | I2C 0x53, DC-coupled ±16 g, taped to motor block |
| N20 DC motor + driver (TB6612FNG/L298N) | demo plant |
| SSD1306 OLED, buzzer, LEDs | local alert |

## Repo map

| Path | What |
|---|---|
| `paper/` | 6-page technical report PDF |
| `firmware/15_selftrain.ino` | v11.1 on-device baseline firmware |
| `firmware/latency_test_build/` | instrumented build for timing runs |
| `ml/detectors.py`, `run_head_to_head.py`, `validate_port.py` | offline LR / kNN / V11 replay, reproduces logged figures |
| `ml/simulate_slow_onset.py`, `log_slow_onset.py` | slow-onset simulation + bench logger |
| `ml/replay_latency.py`, `collect_latency.py` | latency replay + on-device collector |
| `data/raw/` | 29 raw `record.py` CSVs (2026-08-23) |
| `results/` | head-to-head, slow-onset, latency tables + figures |
| `docs/` | flash/RAM report, bench protocols |
| `media/` | 4-minute bench demo video + thumbnail |

## Results (scoped, reproducible)

- **Head-to-head (same raw streams):** V11 had 0 same-round false alarms but
  misses small faults (fault/healthy ≈ 1.04–1.08, below its x1.40 rule).
  LR/kNN partly catch those with far more false alarms. See
  `results/head_to_head/summary.md`. No single winner — that contrast is the
  report's story.
- **Logged classifier figure:** 93.9% RF leave-one-out accuracy on the **R1+R1b
  sessions only** (`results/head_to_head/validate_port.txt`). Cite with scope.
- **Memory:** Flash 1,001,339 / 1,310,720 B (76%), static RAM 50,828 /
  327,680 B (15%). See `docs/flash_ram.md` + `docs/compile_output.txt`.
- **Latency:** ~1.3 s median at x2.2 gain on replayed signals
  (`results/latency/summary.md`). On-device stopwatch measurement still open —
  use `firmware/latency_test_build` + `ml/collect_latency.py` (~10 min).
- **Slow onset:** offline simulation says faults growing slower than ~0.2%/s
  are absorbed into the baseline; bench protocol in
  `docs/slow_onset_PROTOCOL.md` (~30 min) is still to run.

## Limitations (read before citing)

- kNN features are reconstructed from the code guide (v10 source lost).
- Final N20 + weight demo has no CSVs; replay fault is the earlier nut/rub fault.
- R1 calibration/test overlap is excluded from onset tests.
- Drift advisory (baseline > x1.40 of calibrated) is simulated, NOT in firmware.
- Demo AP password in firmware (`1234567890`) — change before any shared demo.

## Reproduce

```bash
pip install -r requirements.txt
cd ml && python3 run_head_to_head.py && python3 validate_port.py
python3 simulate_slow_onset.py
python3 replay_latency.py
```

Firmware (Arduino IDE or arduino-cli, board `esp32:esp32:esp32`):

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 ../firmware/15_selftrain.ino
```

Libraries: Adafruit ADXL345 1.3.4, Adafruit SSD1306 2.5.17 (+ GFX, BusIO).

## Authors

Tarakesh M. K. P., M. Veeru Madhav, T. S. Arulananth, Suresh Kumar P. —
Dept. of ECE, Chennai Institute of Technology.

## License

MIT — see `LICENSE`.
