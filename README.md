# Bike Collision Warning System (ENG 003 final project)

Two side-facing cameras on the bike watch for vehicles on a collision course. The test is that the vehicle's bearing stays fixed while its image grows. A buzzer on that side of the helmet beeps, faster and higher as the time to impact shrinks.

```
 Power bank ─► Raspberry Pi ──USB──► camera LEFT
                    │        └─USB──► camera RIGHT
                    │ I2C (optional) ─► MPU-6050 gyro
                    └── Bluetooth ~~~~► HC-05 ─► Arduino Nano ─► L / R buzzers   (helmet)
```

## What's here

| Path | What it is |
|---|---|
| `collision_monitor.py` | The whole detection pipeline: YOLO tracking → bearing and looming → collision test → alert level → helmet packet. Runs headless on the Pi, or with a live monitor window on a Mac. |
| `yolo11n.pt` | YOLO nano weights (the Pi installer converts them to NCNN for speed). |
| `pi/` | Raspberry Pi setup: `install.sh`, start-at-boot service, `config.env` settings, HC-05 pairing. **Start with [`pi/README.md`](pi/README.md).** |
| `helmet/helmet_uno/helmet_uno.ino` | **Helmet sketch in use:** Arduino Uno + HC-05 + 2 active buzzers (D7 left, D8 right) + RGB status LED. |
| `helmet/helmet.ino` | Alternative helmet sketch for a Nano with 2 passive buzzers (D5/D6). |
| `mac/` | Double-click launchers for the Mac monitor (two cameras / one camera). |
| `CLAUDE_HANDOFF.md` | Notes for whoever (or whichever Claude) sets this up next: hardware, design decisions, what is and isn't tested. |

## Raspberry Pi (standalone, no screen)

```bash
git clone https://github.com/adibhat0327/bike-collision-warning.git ~/bike
```
```bash
cd ~/bike && sudo ./pi/install.sh
```
```bash
sudo ./pi/pair_hc05.sh
```
Then reboot. It starts on its own at every power-up. Full steps and troubleshooting: [`pi/README.md`](pi/README.md).

## Mac (live monitor for testing)

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements-mac.txt
```
```bash
.venv/bin/python collision_monitor.py --left arducam --right arducam --hfov 100
```
Run it from the Terminal app (it needs camera permission). Keys: `q` quit, `m` mute, `r` reset.

## Helmet packet format

Sent about 10× a second:
```
A,<L_hz>,<L_on_ms>,<L_off_ms>,<R_hz>,<R_on_ms>,<R_off_ms>
```
`A,0,0,0,0,0,0` means all clear. If no packet arrives for 500 ms, the helmet plays a "link lost" double beep every 3 s. The Pi also stops sending if a camera dies, so silence always means "running and clear".
