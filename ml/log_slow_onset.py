#!/usr/bin/env python3
"""Host-side logger for the Item 8 slow-onset bench test.

Reads the v11 firmware serial stream (115200), saves every [mon]/[eng]/[lat]
line with a host timestamp, and lets you type event marks (e.g. mass added)
without stopping the log.

Usage:  python3 log_slow_onset.py slow_run1.csv   (port auto-detected, override with --port)
Marks:  type text + Enter any time, e.g.  mark +0.1g flag3
Quit:   Ctrl-C. Output CSV columns: host_t, kind, raw.
"""
import sys, time, csv, argparse, threading

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("need pyserial: pip3 install pyserial")


def pick_port(hint):
    if hint:
        return hint
    ports = [p.device for p in list_ports.comports()]
    if not ports:
        sys.exit("no serial ports found - plug in the ESP32")
    usb = [p for p in ports if "usb" in p.lower() or "serial" in p.lower()]
    print("ports:", ports, "-> using", (usb or ports)[0])
    return (usb or ports)[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", help="output CSV, e.g. slow_run1.csv")
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()

    ser = serial.Serial(pick_port(a.port), a.baud, timeout=1)
    time.sleep(2)
    ser.reset_input_buffer()
    fh = open(a.out, "w", newline="")
    w = csv.writer(fh)
    w.writerow(["host_t", "kind", "raw"])
    t0 = time.time()
    print(f"logging -> {a.out}. type marks + Enter, Ctrl-C to stop.")

    stop = False

    def marks():
        while not stop:
            try:
                line = input()
            except EOFError:
                break
            w.writerow([round(time.time() - t0, 2), "MARK", line.strip()])
            fh.flush()

    threading.Thread(target=marks, daemon=True).start()
    try:
        while True:
            raw = ser.readline().decode(errors="ignore").strip()
            if not raw:
                continue
            kind = "MON" if raw.startswith("[mon]") else ("LAT" if raw.startswith("[lat]") else "OTHER")
            if kind != "OTHER" or raw.startswith(("[eng]", "[sys]", "[train]", "[cmd]", "[nvs]")):
                w.writerow([round(time.time() - t0, 2), kind, raw])
                if kind in ("MON", "LAT"):
                    print(f"{time.time()-t0:8.1f}s {raw}")
    except KeyboardInterrupt:
        pass
    finally:
        stop = True
        fh.close()
        ser.close()
        print(f"saved {a.out}")


if __name__ == "__main__":
    main()
