#!/bin/bash
# Finds what makes the Pi crash, one step at a time.
#   ./pi/crash_test.sh          run the test (start with BOTH cameras unplugged)
#   ./pi/crash_test.sh result   after a crash + reboot: show where it died
#
# Every half second it writes power, temperature and memory to logs/crash_test.txt
# and flushes it to the SD card, so the last lines survive a crash.
cd "$(dirname "$0")/.."
LOG=logs/crash_test.txt
PY=.venv-pi/bin/python
mkdir -p logs

if [ "$1" = "result" ]; then
  echo "=== Last thing the test logged before the crash ==="
  tail -n 25 "$LOG"
  echo
  echo "=== Kernel warnings from the boot that crashed (if the journal kept them) ==="
  journalctl -k -b -1 -p warning --no-pager 2>/dev/null | tail -n 25
  exit 0
fi

note() { echo "### $(date +%T) $*" | tee -a "$LOG"; sync; }

monitor() {
  while true; do
    printf '%s %s %s in=%s mem=%s load=%s\n' "$(date +%T)" \
      "$(vcgencmd get_throttled)" "$(vcgencmd measure_temp)" \
      "$(vcgencmd pmic_read_adc EXT5V_V 2>/dev/null | awk -F= '{print $2}')" \
      "$(free -m | awk '/Mem/{print $3"M"}')" "$(cut -d' ' -f1 /proc/loadavg)" >> "$LOG"
    sync
    sleep 0.5
  done
}

wait_key() { read -rp ">>> $1  (press Enter) " _; }

echo "" > "$LOG"
note "crash test started"
MAXC=$(od -An -tu4 --endian=big /proc/device-tree/chosen/power/max_current 2>/dev/null | tr -d ' ')
note "Pi model: $(tr -d '\0' < /proc/device-tree/model)"
note "power supply reports max current: ${MAXC:-unknown} mA (5000 = proper 27 W supply, 3000 = not)"
note "USB devices now: $(lsusb | grep -vi 'hub' | cut -d' ' -f7- | paste -sd ';')"

monitor & MON=$!
trap 'kill $MON 2>/dev/null' EXIT
sleep 2

note "STEP 1: YOLO on all 4 cores, no cameras (pure CPU load, 20 s)"
$PY - <<'EOF' 2>&1 | tail -n 3
import time, numpy as np, os
from ultralytics import YOLO
m = "yolo11n_ncnn_model" if os.path.isdir("yolo11n_ncnn_model") else "yolo11n.pt"
y = YOLO(m, task="detect"); img = np.zeros((480, 640, 3), np.uint8); n = 0; t0 = time.time()
while time.time() - t0 < 20:
    y.predict(img, imgsz=320, verbose=False); n += 1
print(f"YOLO ok: {n/20:.1f} frames/s")
EOF
note "STEP 1 passed"

wait_key "Plug in camera 1 now"
sleep 4
note "STEP 2: camera 1 plugged in. Video devices: $(ls /dev/video* 2>/dev/null | wc -l)"
sleep 4
note "STEP 2 passed"

wait_key "Plug in camera 2 now"
sleep 4
note "STEP 3: camera 2 plugged in. Video devices: $(ls /dev/video* 2>/dev/null | wc -l)"
sleep 4
note "STEP 3 passed"

for N in 1 2; do
  note "STEP $((3+N)): streaming $N camera(s), no YOLO (20 s)"
  $PY - "$N" <<'EOF' 2>&1 | tail -n 3
import sys, time, glob, cv2
paths = sorted(glob.glob("/dev/v4l/by-path/*usb*-video-index0"))[:int(sys.argv[1])]
caps = []
for p in paths:
    c = cv2.VideoCapture(p, cv2.CAP_V4L2)
    c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    c.set(cv2.CAP_PROP_FRAME_WIDTH, 640); c.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    c.set(cv2.CAP_PROP_FPS, 15)
    caps.append(c); time.sleep(2)
got = [0] * len(caps); t0 = time.time()
while time.time() - t0 < 20:
    for i, c in enumerate(caps):
        ok, _ = c.read(); got[i] += ok
print("cameras", paths, "frames/s:", [round(g / 20, 1) for g in got])
EOF
  note "STEP $((3+N)) passed"
done

note "STEP 6: the full program, both cameras, no window (40 s)"
timeout 40 ./pi/run_pi.sh 2>&1 | grep -E "status|Camera|Error|error" | tail -n 5
note "STEP 6 passed"

note "ALL STEPS PASSED - no crash"
echo
echo "Nothing crashed. Send a photo of this screen."
