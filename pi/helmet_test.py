#!/usr/bin/env python3
"""Plays every alert on the helmet over Bluetooth. No cameras or YOLO needed.

    python3 pi/helmet_test.py                  (uses HC05_MAC from pi/config.env)
    python3 pi/helmet_test.py 98:D3:31:F5:12:34

Listen and check each step sounds the way it says on screen.
"""
import os
import socket
import sys
import time

LEVELS = {0: (0, 0, 0), 1: (1800, 100, 500), 2: (2500, 100, 200), 3: (3200, 60, 60)}

STEPS = [  # (left level, right level, seconds, what you should hear)
    (0, 0, 3, "SILENCE (link up, all clear)"),
    (1, 0, 4, "LEFT ear: slow low beeps (level 1)"),
    (2, 0, 4, "LEFT ear: faster, higher beeps (level 2)"),
    (3, 0, 4, "LEFT ear: rapid high beeps (level 3)"),
    (0, 1, 4, "RIGHT ear: slow low beeps (level 1)"),
    (0, 2, 4, "RIGHT ear: faster, higher beeps (level 2)"),
    (0, 3, 4, "RIGHT ear: rapid high beeps (level 3)"),
    (2, 2, 4, "BOTH ears alternating (level 2)"),
    (0, 0, 3, "SILENCE again"),
]


def mac_from_config():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.env")
    for line in open(path):
        if line.startswith("HC05_MAC="):
            return line.split("=", 1)[1].strip()
    return ""


def packet(l, r):
    a, b = LEVELS[l], LEVELS[r]
    return "A,%d,%d,%d,%d,%d,%d\n" % (a + b)


def main():
    mac = sys.argv[1] if len(sys.argv) > 1 else mac_from_config()
    if not mac:
        sys.exit("No HC-05 address. Run  sudo ./pi/pair_hc05.sh  first.")
    print(f"Connecting to the helmet at {mac} ...", flush=True)
    sk = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    sk.settimeout(10)
    try:
        sk.connect((mac, 1))
    except OSError as e:
        sys.exit(f"Can't connect ({e}).\n"
                 "Check the helmet is on (HC-05 LED blinking) and paired: sudo ./pi/pair_hc05.sh")
    print("Connected. The helmet's link-lost beeps should stop now.\n", flush=True)

    for i, (l, r, secs, hear) in enumerate(STEPS, 1):
        print(f"[{i}/{len(STEPS) + 1}] {hear}", flush=True)
        end = time.time() + secs
        while time.time() < end:
            sk.sendall(packet(l, r).encode())
            time.sleep(0.1)

    print(f"[{len(STEPS) + 1}/{len(STEPS) + 1}] Stopping packets: within 0.5 s it goes quiet, then "
          "TWO LOW BEEPS (left, right) every 3 s = the failsafe", flush=True)
    sk.close()
    time.sleep(8)
    print("\nDone. If every step sounded right, the helmet and Bluetooth link work.")


if __name__ == "__main__":
    main()
