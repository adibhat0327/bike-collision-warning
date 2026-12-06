# Putting the collision warning system on the Raspberry Pi

When you're done, the bike unit runs on its own with no screen, keyboard or mouse. You switch it on, and about a minute later it is watching both cameras and sending alerts to the helmet over Bluetooth.

```
 Power bank ─► Raspberry Pi 5 ──USB──► Arducam LEFT
                    │        └─USB──► Arducam RIGHT
                    │ I2C (optional) ─► MPU-6050 gyro
                    │
                    └── Bluetooth ~~~~~~► HC-05 ─► Arduino Nano ─► L / R buzzers   (helmet)
```

You need a keyboard-free way into the Pi **once**, for setup: Wi-Fi + SSH from your Mac. After that, nothing.

---

## 1. Flash the SD card (on the Mac)

1. Install **Raspberry Pi Imager** (raspberrypi.com/software).
2. Choose **Raspberry Pi 5** → **Raspberry Pi OS (64-bit)** with desktop (so you can use test mode with a screen; Lite also works for riding only) → your SD card.
3. Click **Edit settings** before writing:
   - Hostname: `bikepi`
   - Username: `bike`, and a password of your choice
   - Wi-Fi: your network (the Mac must be on the same one). A phone hotspot works.
   - **Services → Enable SSH** (password authentication)
4. Write, put the card in the Pi, power it, and wait about 2 minutes.

Check you can reach it from the Mac Terminal:
```bash
ssh bike@bikepi.local
```
Type `exit` to leave.

## 2. Get the project onto the Pi

On the Pi (over SSH, or in its terminal):
```bash
sudo apt-get install -y git
```
```bash
git clone https://github.com/adibhat0327/bike-collision-warning.git ~/bike
```
To pick up later changes: `cd ~/bike && git pull && sudo systemctl restart bike-collision`.

## 3. Install (on the Pi, over SSH)

```bash
ssh bike@bikepi.local
```
```bash
cd ~/bike && sudo ./pi/install.sh
```
Takes 10-20 minutes (downloads PyTorch, converts YOLO to the fast NCNN format). It:
- installs the libraries, turns on I2C for the gyro,
- creates `.venv-pi`,
- converts `yolo11n.pt` → `yolo11n_ncnn_model` (about 3× faster on the Pi CPU),
- installs and **enables the `bike-collision` service so it starts at every boot**.

## 4. Build the helmet and pair it

1. Open `final/helmet/helmet.ino` in the Arduino IDE, choose **Arduino Nano** (if upload fails, try *Processor → ATmega328P (Old Bootloader)*), and upload.
2. Test without the Pi: Serial Monitor at **9600 baud, Newline**, type `A,2500,100,200,0,0,0` → left beeps. `A,0,0,0,3200,60,60` → right beeps fast. Stop typing → after 0.5 s it goes silent, then plays two low "link lost" beeps every 3 s. That's the failsafe.
3. Wire the HC-05 (TXD → D10, D11 → divider → RXD, 5V, GND) and power the helmet. The HC-05 LED blinks fast.
4. On the Pi:
   ```bash
   cd ~/bike && sudo ./pi/pair_hc05.sh
   ```
   It finds the module named HC-05, pairs with PIN 1234, saves its address in `pi/config.env` and restarts the service. If your module uses PIN 0000: `PIN=0000 sudo ./pi/pair_hc05.sh`.
   The HC-05 LED changes to slow double-blinks once connected, and the helmet's link-lost beeps stop.

## 5. Reboot and test standalone

```bash
sudo reboot
```
Unplug the Ethernet/keyboard/whatever: from now on the Pi needs only power. On every power-up:

| Time | What you hear in the helmet |
|---|---|
| Helmet switched on | rising 3-note chirp |
| Until the Pi is ready (~40-70 s) | two low beeps every 3 s (no link yet) |
| Pi running | silence = all clear |
| Something approaches | beeps on that side, faster and higher as it gets closer |

If a camera unplugs or freezes, the Pi **stops sending**, so the helmet goes back to the link-lost beeps. Silence only ever means "running and clear".

Walk straight at each camera: the matching side should beep. If the sides are backwards, set `SWAP=1` in `pi/config.env` (or swap the two USB plugs).

## Testing with a screen (monitor window on the Pi)

While you're still testing, plug a screen, keyboard and mouse into the Pi (Raspberry Pi OS **with desktop**), open a terminal and run:
```bash
cd ~/bike && ./pi/test_mode.sh
```
This stops the background service, **turns off start-at-boot**, and opens the same monitor window as on the Mac: both cameras, boxes, verdicts, levels, and the packet going to the helmet. Press `q` in the window to close it.

When you're done testing and want it to run by itself at every boot again:
```bash
cd ~/bike && ./pi/ride_mode.sh
```
`install.sh` also puts **"Bike - Test mode"** and **"Bike - Ride mode"** icons on the desktop that do the same thing.

If the Pi's desktop ever feels frozen because the service is busy, press `Ctrl+Alt+F2`, log in, and run `sudo systemctl disable --now bike-collision`. Then press `Ctrl+Alt+F7` to go back to the desktop. (The service now runs at a lower priority than the desktop, so this shouldn't happen any more.)

## Changing settings

Everything is in `~/bike/pi/config.env` (cameras, swap, field of view, helmet address, gyro, thresholds). After editing:
```bash
sudo systemctl restart bike-collision
```

## Checking on it (when you have SSH)

| What | Command |
|---|---|
| Live status (prints every 5 s: loop rate, cameras, helmet link, levels) | `journalctl -u bike-collision -f` |
| Stop / start | `sudo systemctl stop bike-collision` / `start` |
| Don't start at boot | `sudo systemctl disable bike-collision` |
| Which USB cameras the Pi sees | `.venv-pi/bin/python collision_monitor.py --list-cams` |
| Per-pass logs for tuning (last 20 runs) | `~/bike/logs/run_*.csv` |

Copy logs back to the Mac: `scp 'bike@bikepi.local:~/bike/logs/*.csv' .`

## Gyro (MPU-6050), optional

Wire VCC → 3.3 V, GND, SDA → GPIO 2, SCL → GPIO 3. Check `i2cdetect -y 1` shows `68`. The Pi calibrates it for 2 s at start, so keep the bike still while it boots. Then do the guide's parked-car test: point a camera at a parked car, pivot the bike in place, and watch `journalctl`. If threats appear while pivoting, change `IMU_SIGN=-1`. If it's mounted on its side, change `IMU_AXIS`. Without the gyro it just runs with no turn correction (`IMU=0`).

## Pi camera modules instead of USB

Plug Camera Module 3 Wide into CAM0/CAM1 and set `LEFT=csi0`, `RIGHT=csi1` in `config.env`.

## Troubleshooting

- **Helmet keeps beeping "link lost"**:
  - check `journalctl -u bike-collision -f`.
  - `Helmet link: can't reach ...` means the helmet is off, or not paired. Run `pair_hc05.sh` again.
  - `Need 2 camera(s) ... waiting` means a camera is missing. Re-plug it into the Pi directly, not through a hub.
  - `cams L:DOWN` means a camera froze.
- **Slow (loop well under 10 Hz)**: make sure `yolo11n_ncnn_model` exists, use a 5 V / 3 A+ power bank, and give the Pi a fan or heatsink in its case.
- **Under-voltage**: `vcgencmd get_throttled` should say `0x0`. Anything else means the power bank can't keep up.
