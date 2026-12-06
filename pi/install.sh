#!/bin/bash
# One-time setup on the Raspberry Pi. Run from the copied project folder:
#   cd ~/bike && sudo ./pi/install.sh
set -e
if [ "$EUID" -ne 0 ]; then echo "Run with sudo: sudo ./pi/install.sh"; exit 1; fi
DIR="$(cd "$(dirname "$0")/.." && pwd)"
USER_NAME="${SUDO_USER:-pi}"
echo "== Project: $DIR   user: $USER_NAME"

echo "== System packages"
apt-get update
apt-get install -y python3-venv python3-pip python3-picamera2 \
    libgl1 libglib2.0-0 bluez expect i2c-tools v4l-utils

echo "== Enable I2C (for the MPU-6050 gyro)"
raspi-config nonint do_i2c 0 || true

echo "== Python environment (.venv-pi)"
sudo -u "$USER_NAME" python3 -m venv --system-site-packages "$DIR/.venv-pi"
PIP="$DIR/.venv-pi/bin/pip"
sudo -u "$USER_NAME" "$PIP" install --upgrade pip
sudo -u "$USER_NAME" "$PIP" install ultralytics pyserial smbus2 ncnn
# keep the GUI build of OpenCV so test mode can show the monitor window
sudo -u "$USER_NAME" "$PIP" uninstall -y opencv-python-headless || true
sudo -u "$USER_NAME" "$PIP" install --force-reinstall --no-deps opencv-python

echo "== Convert YOLO to NCNN (much faster on the Pi CPU)"
cd "$DIR"
[ -f yolo11n.pt ] || sudo -u "$USER_NAME" "$DIR/.venv-pi/bin/python" -c "from ultralytics import YOLO; YOLO('yolo11n.pt')"
sudo -u "$USER_NAME" "$DIR/.venv-pi/bin/yolo" export model=yolo11n.pt format=ncnn imgsz=320

echo "== Permissions (cameras, I2C, Bluetooth, serial)"
usermod -aG video,i2c,bluetooth,dialout "$USER_NAME"
chmod +x "$DIR/pi/"*.sh
mkdir -p "$DIR/logs" && chown "$USER_NAME" "$DIR/logs"

echo "== Start on boot (systemd)"
sed -e "s|__USER__|$USER_NAME|g" -e "s|__DIR__|$DIR|g" "$DIR/pi/bike-collision.service" \
    > /etc/systemd/system/bike-collision.service
systemctl daemon-reload
systemctl enable bike-collision.service
systemctl restart bike-collision.service

echo
sudo -u "$USER_NAME" "$DIR/pi/make_desktop_shortcuts.sh" || true

echo "Done. Next: power the helmet and run   sudo ./pi/pair_hc05.sh"
echo "Testing with a screen:  ./pi/test_mode.sh   (back to automatic: ./pi/ride_mode.sh)"
echo "Watch it run:   journalctl -u bike-collision -f"
