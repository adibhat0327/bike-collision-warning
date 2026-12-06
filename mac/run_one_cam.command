#!/bin/zsh
cd "$(dirname "$0")/.."
.venv/bin/python collision_monitor.py --left arducam --hfov 100 "$@" 2>&1 | tee last_run.txt
