#!/usr/bin/env bash
set -euo pipefail

echo "=== Company Inspection Rover - Raspberry Pi 3 Setup ==="

# 1. Disable Wi-Fi power saving so Pi 3 stays connected to mobile hotspots
echo "[1/5] Disabling Wi-Fi power management..."
if command -v nmcli >/dev/null 2>&1; then
  sudo tee /etc/NetworkManager/conf.d/99-wifi-powersave-off.conf >/dev/null <<'EOF'
[connection]
wifi.powersave = 2
EOF
  sudo systemctl restart NetworkManager || true
fi
sudo iw dev wlan0 set power_save off 2>/dev/null || true

# 2. System packages for YDLidar-SDK & Python
echo "[2/5] Installing system dependencies..."
sudo apt-get update
sudo apt-get install -y git cmake pkg-config swig build-essential python3-dev python3-pip python3-venv

# 3. Serial port permissions for Arduino Mega & YDLIDAR G2
echo "[3/5] Adding user '$USER' to dialout group..."
sudo usermod -aG dialout "$USER"

# 4. Create Python virtual environment and install dependencies
echo "[4/5] Creating Python venv and installing packages..."
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 -m venv "$SCRIPT_DIR/venv"
source "$SCRIPT_DIR/venv/bin/activate"
pip install --upgrade pip
pip install -r "$SCRIPT_DIR/requirements.txt"

# 5. Build and install YDLidar-SDK Python bindings
echo "[5/5] Installing YDLidar-SDK..."
SDK_DIR="$HOME/YDLidar-SDK"
if [ ! -d "$SDK_DIR" ]; then
  git clone https://github.com/YDLIDAR/YDLidar-SDK.git "$SDK_DIR"
fi
cd "$SDK_DIR"
mkdir -p build && cd build
cmake ..
make -j1
sudo make install
cd "$SDK_DIR"
pip install --no-build-isolation .
if [ -f /usr/local/startup/initenv.sh ]; then
  sudo bash /usr/local/startup/initenv.sh || true
fi

echo ""
echo "Setup complete! Reboot once so dialout permissions take effect:"
echo "  sudo reboot"
echo "Then start the rover agent with:"
echo "  source $SCRIPT_DIR/venv/bin/activate && python $SCRIPT_DIR/rover_agent.py"
