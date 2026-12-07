# Autonomous Company Inspection Rover (Raspberry Pi 3B+ + Arduino Mega + YDLIDAR G2)

An autonomous wireless **2D LiDAR SLAM & Visual Inspection Rover** built with **Raspberry Pi 3B+**, **Arduino Mega 2560**, **L298N motor driver**, **YDLIDAR G2 (360°, 230400 baud)**, and a **mounted Android smartphone** (via IP Webcam).

Designed for industrial/company walkthroughs: maps the facility in real time, avoids obstacles, inspects machinery & personnel, follows or maintains safe distance from people, and generates a printable **HTML/PDF Company Inspection Report**.

---

## Key Features
- **Real-Time 2D SLAM Floorplan:** Occupancy-grid mapping (`4 cm` resolution) with scan matching, trajectory tracking, live LiDAR fan, numbered inspection pins, and metric scale bar.
- **Autonomous Frontier Exploration:** Frontier detection + Euclidean wall-clearance costmap + A* path planning + **Pure Pursuit** path follower (with local LiDAR safety shield).
- **Autonomous Patrol & Auto-Report:** Explores autonomously, pauses briefly for sharp camera snapshots, and auto-generates an executive HTML/PDF inspection report.
- **Person Follow & Maintain Distance Modes:**
  - **Follow Person:** Tracks the primary detected person while ignoring distracting background objects.
  - **Maintain Distance:** Holds inspection position and automatically backs away safely (checking rear LiDAR) if a person approaches within the configured standoff distance.
- **Mobile Phone Camera + Custom AI Training:** Streams wireless video from any Android phone running **IP Webcam**, supports `YOLOv8 (.pt / .onnx)` models, and includes 1-click **Training Capture** to collect custom facility datasets.
- **Web Dashboard & Remote Portal:** Works on your laptop (`http://127.0.0.1:8000`), phones/other laptops on the same Wi-Fi, or via **GitHub Pages** (`docs/index.html`) + HTTPS tunnel.

---

## 1. Hardware Wiring Summary
- **Arduino Mega 2560 ↔ L298N (4 Motors in Parallel Left/Right Pairs):**
  - `ENA` → Pin `5` (PWM)
  - `ENB` → Pin `6` (PWM)
  - `IN1` → Pin `22` *(edit `rover_motor_driver.ino` if wired to `20/21`)*
  - `IN2` → Pin `23`
  - `IN3` → Pin `24`
  - `IN4` → Pin `25`
  - Connect **common GND** between motor battery, L298N, and Arduino Mega.
- **Arduino Mega 2560 ↔ Sensors (HC-SR04 + MPU-6050):**
  - `HC-SR04 Ultrasonic` (glass/low-obstacle safety stop `< 30 cm`): `VCC → 5V`, `GND → GND`, `TRIG → Pin 8`, `ECHO → Pin 9`
  - `MPU-6050 6-Axis IMU` (skid-steer turn yaw + SLAM fusion): `VCC → 5V`, `GND → GND`, `SDA → Pin 20`, `SCL → Pin 21`, `AD0 → GND`
- **Raspberry Pi 3B+:**
  - USB Port 1 → **Arduino Mega 2560** (`/dev/ttyACM0`)
  - USB Port 2 → **YDLIDAR G2** via CP2102 USB-UART (`/dev/ttyUSB0`, `230400` baud)
  - USB Port 3 *(optional)* → **Heltec ESP32 LoRa OLED #1** (`heltec_lora/rover_lora_node/rover_lora_node.ino`)
  - Power Pi from a dedicated **5V 2.5A+ power bank / charger** with a short, thick USB cable (never power from a laptop USB port or L298N 5V pin).
- **2× Heltec ESP32 LoRa OLED (Telemetry OLED + Long-Range E-Stop Backup):**
  - Install **RadioLib** and **U8g2** in Arduino IDE; default configuration targets **Heltec WiFi LoRa 32 V1 (`HELTEC_V1_SX1276`, 866.0 MHz)** *(switchable to V2/V3 if needed)*.
  - **Attach the LoRa antenna to BOTH boards before powering on.**
  - Flash `heltec_lora/rover_lora_node/rover_lora_node.ino` to Module #1 (plug into Pi USB).
  - Flash `heltec_lora/base_lora_gateway/base_lora_gateway.ino` to Module #2 (plug into Laptop USB, or pass `--lora-port COMx` to `server.py`). Pressing `PRG` button on Module #2 or clicking **LoRa E-STOP** halts the rover immediately.
- **Smartphone Camera:** Mount on rover, install **IP Webcam** (Android), connect to the same **2.4 GHz WPA2** hotspot, and tap **Start server** (`http://<PHONE_IP>:8080/video`).

---

## 2. Full Disaster Recovery / Fresh Rebuild Guide
If your Raspberry Pi pen drive / SD card or laptop ever gets corrupted, follow these exact steps to rebuild everything from this repository:

### Step A — Flash Fresh Raspberry Pi OS
1. In **Raspberry Pi Imager**, choose **Raspberry Pi 3** → **Raspberry Pi OS Lite (64-bit)**.
2. In **OS Customisation**:
   - Hostname: `roverpi`, Username: `pi`, Password: `<your_password>`
   - Wi-Fi: set your hotspot (**must be `2.4 GHz` + `WPA2-Personal`**), Country: `IN` (or your region)
   - Services: **Enable SSH**
3. Always shut down cleanly before unplugging power (`sudo shutdown -h now`) to prevent storage corruption.

### Step B — Setup Raspberry Pi (`pi_node/`)
Clone this repository on your laptop, copy `pi_node/` to the Pi (`scp -r pi_node pi@roverpi.local:~/`), and run on the Pi:
```bash
cd ~/pi_node
chmod +x *.sh

# 1. Permanently disable Wi-Fi power saving & install 5s reconnect watchdog:
./fix_wifi_fast.sh "<HOTSPOT_SSID>" "<HOTSPOT_PASSWORD>"

# 2. Build YDLidar-SDK & Python venv (installs setuptools for Python 3.13+):
./setup_pi.sh
sudo reboot
```

### Step C — Enable Auto-Start on Power Bank Boot (`systemd`)
Create `/etc/systemd/system/rover-agent.service` on the Pi so the rover boots straight into ready mode:
```ini
[Unit]
Description=Company Inspection Rover Pi Edge Agent
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=pi
SupplementaryGroups=dialout
WorkingDirectory=/home/pi/pi_node
ExecStart=/home/pi/pi_node/venv/bin/python /home/pi/pi_node/rover_agent.py
TimeoutStopSec=5
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
```
Enable and start it:
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now rover-agent.service
```

### Step D — Flash Arduino Mega
Open `arduino_mega/rover_motor_driver/rover_motor_driver.ino` in Arduino IDE, select **Arduino Mega or Mega 2560**, and upload.

### Step E — Run Laptop Base Station
```powershell
cd inspection_rover\laptop_station
pip install -r requirements.txt
# Optional for YOLOv8 AI person + machine detection:
pip install ultralytics

# Run with real hardware:
python server.py --pi-ip <PI_IP_ADDRESS> --phone-url http://<PHONE_IP>:8080/video --host 0.0.0.0 --port 8000

# OR run offline simulation mode (no hardware required):
python server.py --simulate
```
Open **`http://127.0.0.1:8000`** on your laptop (or **`http://<LAPTOP_LAN_IP>:8000`** on another device after allowing TCP port `8000` in Windows Firewall).

---

## 3. Custom Company AI Model Training
1. Toggle **Training Capture: ON** on the dashboard while driving past your machines, panels, and safety gear (saves JPEGs to `laptop_station/training_dataset/images/`).
2. Label classes (e.g., `machine`, `control_panel`, `fire_extinguisher`, `person`) in Roboflow and train with YOLOv8 (`yolo detect train data=data.yaml model=yolov8n.pt epochs=50`).
3. Drop `best.pt` or `best.onnx` into `laptop_station/models/` — `vision_inspector.py` loads it automatically on startup.
