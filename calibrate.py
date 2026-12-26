#!/usr/bin/env python3
"""Thermistor calibration logger.  pip install pyserial ; python calibrate.py COM5
Set the heat on the printer (Control > Heat), wait for it to settle, then type the thermometer reading.
Each entry is saved to calibration.csv with the raw sensor value. Empty line = show reading, q = quit.
This script never sends a heat command."""
import re, sys, time, serial

def read(port):
    port.reset_input_buffer()
    port.write(b"M105\n")
    end = time.time() + 2
    while time.time() < end:
        m = re.search(r"T:(-?\d+) /(\d+) R:(-?\d+)", port.readline().decode(errors="replace"))
        if m:
            return tuple(map(int, m.groups()))
    return None

with serial.Serial(sys.argv[1], 115200, timeout=0.5) as port, open("calibration.csv", "a") as log:
    while True:
        text = input("thermometer C> ").strip()
        if text == "q":
            break
        r = read(port)
        if not r or r[2] < 0:
            print("no sensor reading")
            continue
        print(f"firmware {r[0]} C, target {r[1]} C, raw {r[2]}")
        try:
            log.write(f"{r[2]},{float(text)}\n"); log.flush()
        except ValueError:
            pass
