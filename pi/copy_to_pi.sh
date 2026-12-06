#!/bin/bash
# Run on the Mac: copy the project to the Pi (skips the Mac-only Python env and logs).
#   ./pi/copy_to_pi.sh                 (uses bike@bikepi.local)
#   ./pi/copy_to_pi.sh me@192.168.1.50
TARGET="${1:-bike@bikepi.local}"
cd "$(dirname "$0")/.."
rsync -av --exclude '.venv' --exclude '.venv-pi' --exclude 'logs' --exclude '*.csv' \
      --exclude 'last_run.txt' --exclude '*.command' --exclude '__pycache__' \
      ./ "$TARGET:~/bike/"
echo "Copied. Now:  ssh $TARGET   then   cd ~/bike && sudo ./pi/install.sh"
