#!/bin/bash
# RIDING: run headless in the background and start automatically at every boot.
DIR="$(cd "$(dirname "$0")/.." && pwd)"
# refresh the installed service from pi/bike-collision.service (picks up git pull changes)
sed -e "s|__USER__|$(id -un)|g" -e "s|__DIR__|$DIR|g" "$DIR/pi/bike-collision.service" \
  | sudo tee /etc/systemd/system/bike-collision.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable --now bike-collision.service
sudo systemctl restart bike-collision.service
echo "Running in the background and will start at every boot."
echo "Watch it:  journalctl -u bike-collision -f      Back to testing: ./pi/test_mode.sh"
