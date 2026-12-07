#!/bin/bash
# Pair the helmet's HC-05 once, save its address in pi/config.env, restart.
# Power the helmet first (HC-05 LED blinking fast). Usage:
#   sudo ./pi/pair_hc05.sh              (finds a device named HC-05)
#   sudo ./pi/pair_hc05.sh 98:D3:31:F5:12:34
#   PIN=0000 sudo ./pi/pair_hc05.sh     (if your module's PIN isn't 1234)
set -e
DIR="$(cd "$(dirname "$0")/.." && pwd)"
PIN="${PIN:-1234}"
MAC="$1"

bluetoothctl power on >/dev/null
if [ -z "$MAC" ]; then
  echo "Scanning for HC-05 for 20 s..."
  bluetoothctl --timeout 20 scan on >/dev/null || true
  MAC=$(bluetoothctl devices | grep -iE "HC-0?5|HC05" | awk '{print $2}' | head -1)
  if [ -z "$MAC" ]; then
    echo "No HC-05 found. Devices seen:"; bluetoothctl devices
    echo "Run again with the address:  sudo ./pi/pair_hc05.sh XX:XX:XX:XX:XX:XX"
    exit 1
  fi
fi
echo "Pairing with $MAC (PIN $PIN)..."
expect <<EXP
set timeout 30
spawn bluetoothctl
send "agent KeyboardOnly\r"
send "default-agent\r"
send "pair $MAC\r"
expect {
  -re "PIN code|Passkey" { send "$PIN\r"; exp_continue }
  "Pairing successful"   { }
  "AlreadyExists"        { }
  "Failed to pair"       { puts "\nPairing FAILED"; exit 1 }
  timeout                { puts "\nPairing timed out"; exit 1 }
}
send "trust $MAC\r"
expect "trust succeeded"
send "quit\r"
expect eof
EXP

sed -i "s|^HC05_MAC=.*|HC05_MAC=$MAC|" "$DIR/pi/config.env"
chown --reference="$DIR/pi" "$DIR/pi/config.env"   # keep it editable without sudo
echo "Saved HC05_MAC=$MAC in pi/config.env"
systemctl restart bike-collision.service 2>/dev/null && echo "Restarted bike-collision service." || true
echo "Now test it:  python3 pi/helmet_test.py"
