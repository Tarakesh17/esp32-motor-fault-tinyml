# Relative-Baseline Vibration Monitoring on a Low-Cost Microcontroller

[![CI](https://github.com/Tarakesh17/esp32-motor-fault-tinyml/actions/workflows/ci.yml/badge.svg)](https://github.com/Tarakesh17/esp32-motor-fault-tinyml/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

ESP32-WROOM-32 + ADXL345 vibration monitor for small motors. The node learns
each motor's own vibration baseline in 15 s, on-device, then alarms when RMS
stays above baseline x 1.40 for ~2.6 s. No cloud, laptop, dataset or offline
training. This repo ships the firmware, a 4-minute bench demo, the replay code,
and every number below as a reproducible result.

> Prototype / educational aid. Not a medical device and not an industrial-safety
> product. Small-motor bench demo only.

## Demo

[![Motor fault detector demo](media/demo_thumbnail.jpg)](media/motor_fault_demo.mp4)

Four-minute bench demo (narrated, subtitled): clear the saved model, train
motor-off and healthy states from the browser dashboard, run the unstable-state
self-test, then load the shaft and watch the node latch FAULT and recover. The
motor runs from its own 12 V supply; the ESP32 is connected only to the ADXL345.

## Results (scoped, reproducible)

Same raw streams, common alarm rule; full tables in
`results/head_to_head/summary.md`.

| Question | Result |
|---|---|
| False alarms, same-block calibration | **0 alarm-level false alarms in 14 healthy runs** (0.9% of windows transiently over the line) |
| Faults caught, same-block | **4/26 fault runs** (17.6% of fault windows), all in R1b where fault RMS was 1.53x healthy |
| Cross-block ("new day") | 12/58 healthy runs false-alarmed; 20/64 fault runs detected |
| Faults below the rule | R2/R3 faults rose only 1.04-1.08x RMS — below the healthy p95, so a x1.40 rule cannot see them |
| Classifier baseline | 93.9% RF LOSO, **R1+R1b sessions only**; drops on R3 (`results/head_to_head/validate_port.txt`) |
| Latency | ~1.3 s median at 2.2x gain in replay; ~4.4 s median in the splice-onset test |
| Footprint | 1,001,339 / 1,310,720 B flash (76%); 50,828 / 327,680 B static RAM (15%) |
| Slow onset | faults growing slower than ~0.2%/s are absorbed by the baseline (simulation) |

The honest headline: the relative baseline buys false-alarm immunity **within an
operating point**, and cannot see small faults that sit inside normal run-to-run
variation. That negative result is the point of the technical report.

## How it works

```
ADXL345 (I2C, +/-16 g, Z axis)
  -> 128-sample RMS, 300 Hz, 64-sample hop (213 ms)
  -> ratio = RMS / adaptive baseline
  -> ratio > 1.40 for 12 windows (~2.6 s) -> FAULT
     ratio > 1.90 for 6 windows  (~1.3 s) -> FAULT (fast lane)
  -> baseline follows slowly (1% step) only while ratio < 1.15
  -> learned OFF cutoff separates stopped motor from fault
```

A phone joins the ESP32's own access point and opens `http://192.168.4.1/` to
train healthy / motor-off / unstable, start or stop monitoring, and clear the
model. Alerts are local: OLED, red/green LEDs, buzzer. Calibration and baseline
persist in NVS; an I2C bus-recovery path and task watchdog keep the node alive.

## Quickstart

Python replay (rewrites `results/`; first run ~1 min):

```bash
git clone https://github.com/Tarakesh17/esp32-motor-fault-tinyml.git
cd esp32-motor-fault-tinyml
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
cd ml
python run_head_to_head.py
python validate_port.py
python simulate_slow_onset.py
python replay_latency.py
```

Firmware (Arduino IDE, or arduino-cli with the `esp32:esp32` core):

1. Open `firmware/15_selftrain.ino`. If arduino-cli is used, copy it to a folder
   named `15_selftrain/` so the sketch name matches, then
   `arduino-cli compile --fqbn esp32:esp32:esp32 15_selftrain`.
2. Libraries: Adafruit ADXL345 1.3.4, Adafruit SSD1306 2.5.17 (+ GFX, BusIO).
3. Flash, join `Motor-Health-XXXX`, open `http://192.168.4.1/`.

## Hardware

| Part | Notes |
|---|---|
| ESP32-WROOM-32 DevKit | Wi-Fi AP + web UI |
| ADXL345 accelerometer | I2C 0x53, DC-coupled +/-16 g, taped to motor block |
| N20 12 V geared DC motor + driver (L298N) | bench plant, motor powered separately |
| SSD1306 0.96" OLED, 5 V buzzer, red/green LEDs | local alert |
| 12 V 1 A adapter, perfboard, jumpers, screw/nut imbalance | test rig |

## Repo map

| Path | What |
|---|---|
| `firmware/15_selftrain.ino` | v11.1 on-device baseline firmware |
| `firmware/latency_test_build/` | instrumented build for timing runs |
| `ml/detectors.py` | exact V11 port + LR / kNN replay detectors |
| `ml/run_head_to_head.py`, `validate_port.py` | head-to-head tables; LR port check |
| `ml/simulate_slow_onset.py`, `replay_latency.py` | slow-onset simulation; latency replay |
| `ml/log_slow_onset.py`, `collect_latency.py` | bench loggers for the two open protocols |
| `data/raw/` | 29 raw ADXL345 CSVs (2026-08-23) |
| `results/` | head-to-head, latency and slow-onset tables + figures |
| `docs/` | flash/RAM report, bench protocols, compiler output |
| `paper/` | 6-page technical report PDF |
| `media/` | 4-minute demo video + thumbnail |

## Limitations (read before citing)

- kNN features are reconstructed from the code guide (v10 source lost).
- The final N20 + weight demo has no CSVs; the replayed fault is the earlier
  nut/rub fault.
- R1 calibration/test overlap is excluded from onset tests.
- The drift advisory (baseline > x1.40 of calibrated) is simulated, not in
  firmware.
- Demo AP password in firmware (`1234567890`) — change it before any shared demo.
- Faults inside normal run-to-run variation are invisible to a relative rule;
  this is a measured result, not a tuning problem.

## Authors

Tarakesh M. K. P., M. Veeru Madhav, T. S. Arulananth, Suresh Kumar P. —
Dept. of ECE, Chennai Institute of Technology.

## License and citation

MIT — see `LICENSE`. Citation metadata is in `CITATION.cff`.
