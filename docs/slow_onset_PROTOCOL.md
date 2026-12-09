# Item 8 — Slow-onset bench protocol (do this on hardware)

Goal: find out whether small gradual mass additions get absorbed into V11's
drift-following baseline instead of alarming. This is the report's main stated
limitation, so a real bench run here is worth more than extra simulation.

## What you need

- The finished node (v11.1 firmware), motor running smooth, phone on
  `Motor-Health-XXXX` → `http://192.168.4.1/`, serial monitor on USB @115200.
- `log_slow_onset.py` in this folder (host-side logger, no firmware change needed).
- Small masses: ~10 × tape flags (~0.1 g each) or paperclips. Tweezers. Timer.

## Steps

1. Mount the motor exactly as in the demo. Power the node from a USB battery
   (cleaner supply than a laptop port).
2. `TRAIN HEALTHY` (15 s, motor smooth) → `START MONITORING`. Wait 60 s until
   the dashboard ratio sits ~1.00 and the OLED shows HEALTHY.
3. Start the logger:
   `python3 log_slow_onset.py slow_run1.csv` — it saves every `[mon]` line
   with host timestamps. Type `mark +0.1g` + Enter each time you add a mass.
4. Add ONE tape flag every 60 s (the (+5%, 60 s) stair in the simulation is the
   closest analogue). After each addition, do not touch the bench for 60 s.
5. Keep going until either FAULT latches or you reach 10 masses (~10 min).
6. If FAULT latches, note the time and mass count, remove the masses, and let it
   recover to HEALTHY. If nothing latches after 10 masses, stop — that is also
   a result (absorption confirmed).

## Repeat

- Run A: +1 flag / 60 s. Run B: +1 flag / 120 s (slower). Run C (control):
  all 10 flags at once → must alarm in ~2.6 s (proves the detector was armed).

## What to record for the report

- `slow_run*.csv` files + the mass schedule (times + grams).
- For each run: alarm? (Y/N), time from first mass to alarm, baseline value at
  start vs end (from the log), final dashboard ratio.
- Prediction from simulation (`results/summary.md`): +5%/60 s stairs are
  absorbed; +30%/60 s stairs alarm. Your bench run confirms or refines this.

## Interpreting the outcome

- Alarms on Run A/B → the limitation is milder than simulated; report the
  slowest growth that still alarmed.
- No alarm after 10 masses → limitation confirmed as simulated; propose the
  drift advisory (baseline > ×1.40 of calibrated value → "CHECK MOTOR" warning,
  see simulation `t_drift` column) as future work. Do NOT claim it as implemented.
