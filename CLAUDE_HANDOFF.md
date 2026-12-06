# Handoff: bike collision warning system → this Raspberry Pi

Written by the Claude session on the user's Mac, where this was built and tested. It's meant for the person setting up this Pi, or for Claude running on it.

## What this is

ENG 003 final project. A bike-mounted Pi watches a left and a right camera, runs YOLO tracking, and decides whether a vehicle (or person, for bench tests) is on a collision course. The test is: the object keeps the same bearing while its image grows (looming / time-to-collision τ). Every pass it sends one line to the helmet Arduino over Bluetooth (HC-05):

```
A,<L_hz>,<L_on_ms>,<L_off_ms>,<R_hz>,<R_on_ms>,<R_off_ms>\n
```

The goal here is a **standalone, headless system**. It starts at boot from systemd, with no screen, keyboard or mouse.

## Files

| File | Purpose |
|---|---|
| `collision_monitor.py` | The whole pipeline. Runs headless on the Pi (`--headless`) or with a monitor window on a Mac. |
| `yolo11n.pt` | YOLO nano weights. `install.sh` converts them to `yolo11n_ncnn_model/` for speed. |
| `pi/install.sh` | One-time setup, run with sudo. Installs apt and pip packages, enables I2C, creates `.venv-pi`, exports NCNN, and installs and enables `bike-collision.service`. |
| `pi/run_pi.sh` | What the service runs. Reads `pi/config.env` and launches the script headless. |
| `pi/config.env` | All settings: cameras, swap, HFOV, mount angles, HC-05 MAC, gyro, thresholds. |
| `pi/pair_hc05.sh` | Scans for the HC-05, pairs with PIN 1234 (via `expect`), saves the MAC to config.env and restarts the service. |
| `pi/bike-collision.service` | systemd unit template. `install.sh` fills in `__USER__` and `__DIR__`. |
| `pi/README.md` | Human step-by-step guide, including troubleshooting. |
| `helmet/helmet.ino` | Arduino Nano helmet sketch. It compiled on the Mac for `arduino:avr:nano` (22% flash). Upload it from a computer with the Arduino IDE, not from the Pi. |
| `requirements-pi.txt` | pip packages, for reference (`install.sh` installs them). |

## Hardware the user actually has

- **Cameras: two USB "Arducam-1080P-HDR" webcams**, not the CSI Camera Module 3 that the original design guide assumed.
  - The script picks them by name. `--left arducam --right arducam` means the 1st and 2nd Arducam in USB-port order, from `/dev/v4l/by-path/*-video-index0`.
  - On Linux the script opens them with V4L2 and MJPG at 640×480.
  - On the Mac these cameras **kept dropping off USB when both were on one unpowered hub**, so plug them straight into the Pi's ports.
- HC-05 plus Arduino Nano plus 2 passive buzzers in the helmet (D5 left, D6 right; HC-05 TX→D10, D11→divider→RX).
- MPU-6050 gyro: may or may not be wired yet. If it's missing, the script prints "IMU: not available" and runs with yaw = 0.

## What to do

1. `cd` into this folder and run `sudo ./pi/install.sh`. It takes 10–20 minutes.
2. `.venv-pi/bin/python collision_monitor.py --list-cams` should list two Arducams.
3. Check that it's running with `journalctl -u bike-collision -f`. Expect a `[status]` line every 5 s showing the loop rate (target about 10 Hz), camera state, helmet link and levels.
4. Power the helmet, then run `sudo ./pi/pair_hc05.sh`.
5. Reboot and confirm it comes back up on its own.

## Verified vs not verified

- **Verified on the Mac:**
  - the detection logic, tuned through several rounds of live walk tests with the user;
  - headless mode with a fake serial helmet: one packet per pass, with correct escalation;
  - graceful handling of a missing gyro;
  - the helmet sketch compiles.
- **NOT verified anywhere yet:**
  - `install.sh` on a real Pi;
  - V4L2 camera discovery by `/dev/v4l/by-path`;
  - the NCNN export and its speed;
  - the Bluetooth RFCOMM socket connection to the HC-05 (`socket.AF_BLUETOOTH`, channel 1);
  - `pair_hc05.sh` (whether the `expect` prompts match this bluetoothctl version);
  - MPU-6050 reads (register 0x43 + axis offset, 131 LSB per deg/s).

  Expect to debug these.

## Design decisions to keep

- **Packets are only sent while every camera is alive** (frames less than 2 s old). If a camera dies, the helmet's 500 ms failsafe plays the "link lost" chirp. Silence must only ever mean "running and clear".
- Tuning that came out of the user's live tests (don't undo it without a reason):
  - growth must show in **both** width and height, using the smaller of the two rates;
  - **no new warnings while a box touches a side edge** (people entering the frame was the main false alarm);
  - a track must be at least 0.6 s old before it can warn;
  - boxes under 18% of the frame are ignored as background;
  - a close-range latch of at most 1 s, released if the bearing swings away;
  - margin 0.08 rad, τ warning threshold 4 s.
- The user rejected a stricter "steady / 15% rise" rule: they found it worse. It is not in this version.
