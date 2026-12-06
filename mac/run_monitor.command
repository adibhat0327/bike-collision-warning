#!/bin/zsh
cd "$(dirname "$0")/.."
# wait until macOS sees both Arducams, then start the monitor
while true; do
  n=$(system_profiler SPCameraDataType 2>/dev/null | grep -c "Arducam")
  [ "$n" -ge 2 ] && break
  echo "Waiting for 2 Arducams (found $n). Plug the missing one directly into the Mac..."
  sleep 2
done
echo "Both Arducams found - starting monitor."
.venv/bin/python collision_monitor.py --left arducam --right arducam --hfov 100 "$@" 2>&1 | tee last_run.txt
