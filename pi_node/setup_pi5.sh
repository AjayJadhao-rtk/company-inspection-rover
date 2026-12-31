#!/usr/bin/env bash
set -euo pipefail

echo "=== AegisTrack Inspection Rover - Raspberry Pi 5 (64-bit) Setup ==="

# 1. Disable Wi-Fi power saving so Pi 5 maintains low-latency control over hotspots
echo "[1/6] Disabling Wi-Fi power management..."
if command -v nmcli >/dev/null 2>&1; then
  sudo tee /etc/NetworkManager/conf.d/99-wifi-powersave-off.conf >/dev/null <<'EOF'
[connection]
wifi.powersave = 2
EOF
  sudo systemctl restart NetworkManager || true
fi
sudo iw dev wlan0 set power_save off 2>/dev/null || true

# 2. Install system packages (Pi 5 YDLidar-SDK + libcamera/picamera2 + Chromium Touch Kiosk)
echo "[2/6] Installing Raspberry Pi 5 system dependencies..."
sudo apt-get update
sudo apt-get install -y \
  git cmake pkg-config swig build-essential python3-dev python3-pip python3-venv \
  python3-picamera2 python3-opencv libcamera-apps chromium || \
  sudo apt-get install -y git cmake pkg-config swig build-essential python3-dev python3-pip python3-venv python3-opencv

# 3. Serial port permissions for Arduino Mega, YDLIDAR G2, & Heltec LoRa
echo "[3/6] Adding '$USER' to dialout & video groups..."
sudo usermod -aG dialout,video "$USER"

# 4. Python venv inheriting system site-packages (gives venv access to picamera2/cv2)
echo "[4/6] Creating Python venv and installing packages..."
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 -m venv --system-site-packages "$SCRIPT_DIR/venv"
source "$SCRIPT_DIR/venv/bin/activate"
pip install --upgrade pip
pip install -r "$SCRIPT_DIR/requirements.txt"

# 5. Build and install YDLidar-SDK Python bindings (quad-core Pi 5 build!)
echo "[5/6] Building YDLidar-SDK with make -j4..."
SDK_DIR="$HOME/YDLidar-SDK"
if [ ! -d "$SDK_DIR" ]; then
  git clone https://github.com/YDLIDAR/YDLidar-SDK.git "$SDK_DIR"
fi
cd "$SDK_DIR"
mkdir -p build && cd build
cmake ..
make -j4
sudo make install
cd "$SDK_DIR"
pip install --no-build-isolation .
if [ -f /usr/local/startup/initenv.sh ]; then
  sudo bash /usr/local/startup/initenv.sh || true
fi

# 6. Install systemd background service + Touch Display Face Kiosk autostart
echo "[6/6] Installing systemd rover-agent.service & Touch Display Kiosk..."
sudo tee /etc/systemd/system/rover-agent.service >/dev/null <<EOF
[Unit]
Description=Company Inspection Rover Pi 5 Edge Agent
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$USER
WorkingDirectory=$SCRIPT_DIR
ExecStart=$SCRIPT_DIR/venv/bin/python -u $SCRIPT_DIR/rover_agent.py --pin 2258
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable rover-agent.service
sudo systemctl restart rover-agent.service

mkdir -p "$HOME/.config/autostart"
cat > "$HOME/.config/autostart/rover-face-kiosk.desktop" <<'EOF'
[Desktop Entry]
Type=Application
Name=AegisTrack Rover Touch Face
Exec=chromium --kiosk --noerrdialogs --disable-infobars http://127.0.0.1:8088/face.html
X-GNOME-Autostart-enabled=true
EOF

echo ""
echo "Pi 5 setup complete! Reboot once so dialout/video permissions and Touch Display Kiosk launch:"
echo "  sudo reboot"
