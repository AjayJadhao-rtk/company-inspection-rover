#!/usr/bin/env bash
set -euo pipefail

SSID="${1:-Rutik}"
PSK="${2:-}"

SUDO=""
if [ "$(id -u)" -ne 0 ]; then
  SUDO="sudo"
fi

echo "=== Configuring Fast Wi-Fi Boot & Auto-Reconnect Watchdog ==="

# 1. Disable Wi-Fi power saving permanently
$SUDO mkdir -p /etc/NetworkManager/conf.d
$SUDO tee /etc/NetworkManager/conf.d/99-wifi-powersave-off.conf >/dev/null <<'EOF'
[connection]
wifi.powersave = 2
EOF
$SUDO iw dev wlan0 set power_save off 2>/dev/null || true

# 2. Prevent boot delays waiting on eth0 / IPv6 / wait-online
$SUDO systemctl disable NetworkManager-wait-online.service 2>/dev/null || true
$SUDO systemctl disable systemd-networkd-wait-online.service 2>/dev/null || true

# 3. Configure infinite auto-reconnect, clear any stale BSSID, and skip slow IPv6 DHCP
while IFS=: read -r conn_name conn_type; do
  if [ "$conn_type" = "802-11-wireless" ]; then
    echo "Tuning Wi-Fi profile: $conn_name"
    $SUDO nmcli connection modify "$conn_name" \
      connection.autoconnect yes \
      connection.autoconnect-retries 0 \
      connection.autoconnect-priority 100 \
      802-11-wireless.bssid "" \
      ipv6.method ignore || true
  fi
done < <(nmcli -t -f NAME,TYPE connection show 2>/dev/null || true)

# 4. Install 5-second Wi-Fi watchdog service
$SUDO tee /usr/local/bin/wifi_watchdog.sh >/dev/null <<EOF
#!/usr/bin/env bash
SSID="$SSID"
PSK="$PSK"
while true; do
  if ! ip -4 addr show wlan0 | grep -q "inet "; then
    iw dev wlan0 set power_save off 2>/dev/null || true
    nmcli radio wifi on 2>/dev/null || true
    nmcli device wifi rescan ifname wlan0 >/dev/null 2>&1 || true
    if [ -n "\$PSK" ]; then
      nmcli device wifi connect "\$SSID" password "\$PSK" ifname wlan0 >/dev/null 2>&1 || true
    else
      nmcli connection up "netplan-wlan0-\$SSID" >/dev/null 2>&1 || nmcli connection up "\$SSID" >/dev/null 2>&1 || nmcli device wifi connect "\$SSID" ifname wlan0 >/dev/null 2>&1 || true
    fi
  fi
  sleep 5
done
EOF
$SUDO chmod +x /usr/local/bin/wifi_watchdog.sh

$SUDO tee /etc/systemd/system/wifi-watchdog.service >/dev/null <<'EOF'
[Unit]
Description=Fast Wi-Fi Auto-Reconnect Watchdog
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=simple
ExecStart=/usr/local/bin/wifi_watchdog.sh
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

$SUDO systemctl daemon-reload
$SUDO systemctl enable --now wifi-watchdog.service
$SUDO systemctl restart NetworkManager || true

echo "Fast Wi-Fi & watchdog active!"
