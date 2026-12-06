#!/bin/bash
# TESTING: stop the background service and run with the live monitor window
# on the Pi's own screen. Run it from a terminal on the Pi desktop:
#   cd ~/bike && ./pi/test_mode.sh
# Close with q in the window (or Ctrl+C here). Back to automatic: ./pi/ride_mode.sh
cd "$(dirname "$0")/.."

echo "Stopping the background service and turning off start-at-boot..."
sudo systemctl disable --now bike-collision.service 2>/dev/null

# the window needs the GUI build of OpenCV (older installs had the headless one)
if .venv-pi/bin/pip show opencv-python-headless >/dev/null 2>&1; then
  echo "Switching OpenCV to the version that can open windows (one time)..."
  .venv-pi/bin/pip uninstall -y opencv-python-headless
  .venv-pi/bin/pip install --force-reinstall --no-deps opencv-python
fi

export DISPLAY="${DISPLAY:-:0}"
echo "Starting the monitor window. Press q in the window to quit."
./pi/run_pi.sh window
echo
echo "Stopped. Start-at-boot is OFF. To go back to automatic:  ./pi/ride_mode.sh"
