#!/usr/bin/env bash
# Install Cloudflare Tunnel (cloudflared) and configure rover-agent auto-start on Raspberry Pi.
# Safe & zero-account: creates an automatic HTTPS + WSS remote endpoint whenever Pi joins a mobile hotspot.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARCH="$(uname -m)"
case "$ARCH" in
  aarch64|arm64) CF_ARCH="arm64" ;;
  armv7l|armv6l|arm*) CF_ARCH="arm" ;;
  x86_64|amd64) CF_ARCH="amd64" ;;
  *) echo "Unsupported architecture: $ARCH"; exit 1 ;;
esac

echo "[1/3] Installing cloudflared ($CF_ARCH) to /usr/local/bin/cloudflared..."
TMP_BIN="/tmp/cloudflared"
curl -fL "https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-${CF_ARCH}" -o "$TMP_BIN"
chmod +x "$TMP_BIN"
sudo mv "$TMP_BIN" /usr/local/bin/cloudflared
/usr/local/bin/cloudflared --version

echo "[2/3] Configuring rover-agent systemd service with PIN 2258 + auto remote tunnel..."
PY_BIN="$SCRIPT_DIR/venv/bin/python"
if [ ! -x "$PY_BIN" ]; then
  PY_BIN="$(command -v python3)"
fi

sudo tee /etc/systemd/system/rover-agent.service >/dev/null <<EOF
[Unit]
Description=Company Inspection Rover Edge Agent (Control PIN + Remote Tunnel)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$USER
WorkingDirectory=$SCRIPT_DIR
ExecStart=$PY_BIN $SCRIPT_DIR/rover_agent.py --pin 2258 --remote-tunnel
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

echo "[3/3] Enabling and restarting rover-agent service..."
sudo systemctl daemon-reload
sudo systemctl enable rover-agent
sudo systemctl restart rover-agent

echo ""
echo "Done! Check live remote URL anytime with:"
echo "  journalctl -u rover-agent -n 30 --no-pager | grep -E 'REMOTE ACCESS|Published'"
