#!/usr/bin/env python3
"""Collect on-device latency numbers from the Item 10 test build.

The test build (latency_test_build/, exact v11.1 + [TEST] blocks only) injects a
vibration step on serial command and prints sample-exact onset->FAULT latency:
    [lat] onset->FAULT 1.312 s windows=6 path=fast gain=2.20

Usage:  python3 collect_latency.py --trials 10 --gain fast
        (--gain fast sends 'f' = x2.2, --gain normal sends 'n' = x1.6)
Prereq: flash latency_test_build, TRAIN HEALTHY (15 s, smooth), START MONITORING,
        wait for HEALTHY. Prints a summary table + saves CSV.
"""
import sys, time, csv, argparse

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("need pyserial: pip3 install pyserial")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--gain", choices=["fast", "normal"], default="fast")
    ap.add_argument("--settle", type=float, default=15.0, help="s to wait HEALTHY between trials")
    ap.add_argument("--port", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    cmd = "f" if a.gain == "fast" else "n"

    if not a.port:
        ports = [p.device for p in list_ports.comports()]
        usb = [p for p in ports if "usb" in p.lower() or "serial" in p.lower()]
        a.port = (usb or ports)[0]
    out = a.out or f"latency_{a.gain}_{a.trials}x.csv"
    ser = serial.Serial(a.port, 115200, timeout=1)
    time.sleep(2)
    ser.reset_input_buffer()
    rows = []
    print(f"collecting {a.trials} x '{cmd}' on {a.port}. monitoring must be ON + HEALTHY.")
    for i in range(a.trials):
        ser.write(cmd.encode())
        t0 = time.time()
        line = ""
        while time.time() - t0 < 20:
            line = ser.readline().decode(errors="ignore").strip()
            if line.startswith("[lat] onset->FAULT"):
                break
        print(f"trial {i+1}: {line}")
        # parts: [lat] onset->FAULT 1.312 s windows=6 path=fast gain=2.20
        try:
            p = line.split()
            rows.append({"trial": i + 1, "latency_s": float(p[2]), "windows": int(p[4].split("=")[1]),
                         "path": p[5].split("=")[1], "gain": float(p[6].split("=")[1])})
        except Exception:
            rows.append({"trial": i + 1, "latency_s": None, "windows": None, "path": None, "gain": None})
        ser.write(b"r")
        time.sleep(a.settle)  # recover to HEALTHY + re-adapt
        ser.reset_input_buffer()
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    good = [r["latency_s"] for r in rows if r["latency_s"]]
    print(f"saved {out}: {len(good)}/{len(rows)} alarmed, " +
          (f"median {sorted(good)[len(good)//2]:.3f} s, range {min(good):.3f}-{max(good):.3f} s" if good else "none"))
    ser.close()


if __name__ == "__main__":
    main()
