#!/usr/bin/env bash
set -euo pipefail

echo "=== Safe Cleanup Before Returning Borrowed Raspberry Pi & Pen Drive ==="
echo "Make sure all project code & BOM are backed up on GitHub first!"

if [ "${1:-}" != "--yes" ]; then
  read -r -p "Erase all Inspection Rover files, services, SSH keys, and Wi-Fi profiles from this Pi? [y/N] " ans
  case "$ans" in
    y|Y|yes|YES) ;;
    *) echo "Cancelled."; exit 0 ;;
  esac
fi

echo "[1/4] Stopping and removing rover systemd services..."
sudo systemctl disable --now rover-agent.service wifi-watchdog.service 2>/dev/null || true
sudo rm -f /etc/systemd/system/rover-agent.service /etc/systemd/system/wifi-watchdog.service /usr/local/bin/wifi-watchdog.sh
sudo systemctl daemon-reload

echo "[2/4] Deleting project directories, YDLidar-SDK, and SSH keys..."
rm -rf "$HOME/pi_node" "$HOME/YDLidar-SDK" "$HOME/.ssh/authorized_keys"

echo "[3/4] Removing saved hotspot Wi-Fi credentials..."
if command -v nmcli >/dev/null 2>&1; then
  nmcli -t -f NAME connection show | while IFS= read -r conn; do
    [ -n "$conn" ] && sudo nmcli connection delete "$conn" || true
  done
fi

echo "[4/4] Clearing shell history..."
history -c 2>/dev/null || true
: > "$HOME/.bash_history"

echo "Cleanup complete. Shutting down safely..."
sudo shutdown -h now
