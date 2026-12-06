#!/bin/bash
# Puts "Bike - Test mode" and "Bike - Ride mode" icons on the Pi desktop.
DIR="$(cd "$(dirname "$0")/.." && pwd)"
DESK="$HOME/Desktop"
[ -d "$DESK" ] || exit 0
for MODE in test ride; do
  NAME=$([ "$MODE" = test ] && echo "Bike - Test mode (window)" || echo "Bike - Ride mode (auto at boot)")
  cat > "$DESK/bike-$MODE.desktop" <<DESKTOP
[Desktop Entry]
Type=Application
Name=$NAME
Exec=bash -c 'cd "$DIR" && ./pi/${MODE}_mode.sh; echo; read -p "Press Enter to close"'
Terminal=true
Icon=utilities-terminal
DESKTOP
  chmod +x "$DESK/bike-$MODE.desktop"
done
echo "Desktop shortcuts created in $DESK"
