#!/bin/bash
# Started by systemd (bike-collision.service) at boot. Reads pi/config.env.
#   ./pi/run_pi.sh          headless (what the service runs)
#   ./pi/run_pi.sh window   with the live monitor window on the Pi's screen
#   Override any config.env setting for one run, e.g.  RIGHT=none HZ=5 ./pi/run_pi.sh window
MODE="${1:-headless}"
cd "$(dirname "$0")/.."
KEEP=$(export -p)                      # settings given on the command line win over config.env
set -a; source pi/config.env; set +a
eval "$KEEP"

MODEL=yolo11n.pt
[ -d yolo11n_ncnn_model ] && MODEL=yolo11n_ncnn_model     # ~3x faster on the Pi CPU

if [ "$MODE" = "window" ]; then FIRST=--mute; else FIRST=--headless; fi
ARGS=("$FIRST" --left "$LEFT" --right "${RIGHT:-none}" --hfov "$HFOV"
      --mount-left "$MOUNT_LEFT" --mount-right "$MOUNT_RIGHT"
      --model "$MODEL" --device cpu --hz "$HZ" --conf "$CONF"
      --imgsz "${IMGSZ:-320}" --threads "${THREADS:-2}"
      --tau-warn "$TAU_WARN" --margin "$MARGIN"
      --log "logs/run_{time}.csv" --keep-logs 20)
[ "$SWAP" = "1" ]    && ARGS+=(--swap)
[ "$PEOPLE" = "0" ]  && ARGS+=(--no-people)
[ "$IMU" = "1" ]     && ARGS+=(--imu --imu-axis "$IMU_AXIS" --imu-sign "$IMU_SIGN")
[ -n "$HC05_MAC" ]   && ARGS+=(--bt "$HC05_MAC")

export OMP_NUM_THREADS="${THREADS:-2}"     # also caps NCNN / numpy threads
echo "Starting: collision_monitor.py ${ARGS[*]}"
exec .venv-pi/bin/python collision_monitor.py "${ARGS[@]}"
