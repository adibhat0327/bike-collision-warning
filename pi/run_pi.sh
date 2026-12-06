#!/bin/bash
# Started by systemd (bike-collision.service) at boot. Reads pi/config.env.
cd "$(dirname "$0")/.."
set -a; source pi/config.env; set +a

MODEL=yolo11n.pt
[ -d yolo11n_ncnn_model ] && MODEL=yolo11n_ncnn_model     # ~3x faster on the Pi CPU

ARGS=(--headless --left "$LEFT" --right "$RIGHT" --hfov "$HFOV"
      --mount-left "$MOUNT_LEFT" --mount-right "$MOUNT_RIGHT"
      --model "$MODEL" --device cpu --hz "$HZ" --conf "$CONF"
      --tau-warn "$TAU_WARN" --margin "$MARGIN"
      --log "logs/run_{time}.csv" --keep-logs 20)
[ "$SWAP" = "1" ]    && ARGS+=(--swap)
[ "$PEOPLE" = "0" ]  && ARGS+=(--no-people)
[ "$IMU" = "1" ]     && ARGS+=(--imu --imu-axis "$IMU_AXIS" --imu-sign "$IMU_SIGN")
[ -n "$HC05_MAC" ]   && ARGS+=(--bt "$HC05_MAC")

echo "Starting: collision_monitor.py ${ARGS[*]}"
exec .venv-pi/bin/python collision_monitor.py "${ARGS[@]}"
