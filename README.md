# Company Inspection Rover (Pi 3 + Arduino Mega + L298N + YDLIDAR G2 + Phone Camera)

## 1. Hardware Wiring Summary
- **Arduino Mega ↔ L298N**:
  - `ENA` -> Pin `5`
  - `ENB` -> Pin `6`
  - `IN1` -> Pin `22` *(if wired to 20/21, edit `arduino_mega/rover_motor_driver/rover_motor_driver.ino`)*
  - `IN2` -> Pin `23`
  - `IN3` -> Pin `24`
  - `IN4` -> Pin `25`
  - Connect **common GND** between battery, L298N, and Arduino Mega.
- **Raspberry Pi 3**:
  - USB Port 1 -> **Arduino Mega** (USB cable)
  - USB Port 2 -> **YDLIDAR G2** (via its USB-UART adapter)
  - Power Pi 3 with a dedicated **5V 2.5A+ power bank / buck converter** (not from L298N 5V pin).
- **Mobile Phone**: Mount on rover, install **IP Webcam** (Android), tap **Start server**, and note the video URL (e.g. `http://192.168.43.5:8080/video`).

---

## 2. Fixing Raspberry Pi 3 Wi-Fi / Hotspot Dropping (No HDMI Needed)
Why Pi 3 stops connecting to a phone/laptop hotspot:
1. **5 GHz vs 2.4 GHz**: Raspberry Pi 3B **only supports 2.4 GHz Wi-Fi**. Set your phone/Windows hotspot band to **2.4 GHz**.
2. **Wi-Fi Power Saving**: Raspberry Pi OS puts `wlan0` to sleep after a while. `pi_node/setup_pi.sh` disables this permanently (`wifi.powersave = 2`).
3. **Headless Re-flash Tip**: When flashing with **Raspberry Pi Imager**:
   - Choose **Raspberry Pi OS Lite (64-bit)** (or Desktop 64-bit).
   - Open **OS Customisation** -> Set hostname `roverpi`, username/password, **Wi-Fi SSID & Password**, **Wireless LAN country = IN** (or your country), and **Enable SSH**.
   - Alternatively, plug an **Ethernet cable** directly from your laptop to the Pi 3 to SSH into `roverpi.local` without Wi-Fi.

---

## 3. Running the System

### Step A — Upload Arduino Mega Code
Open `arduino_mega/rover_motor_driver/rover_motor_driver.ino` in Arduino IDE, select **Arduino Mega or Mega 2560**, and upload.

### Step B — Setup & Run on Raspberry Pi 3
Copy `pi_node/` to the Pi (via `scp -r pi_node pi@roverpi.local:~/`):
```bash
cd ~/pi_node
chmod +x setup_pi.sh
./setup_pi.sh
sudo reboot
```
After reboot:
```bash
cd ~/pi_node
source venv/bin/activate
python rover_agent.py
```

### Step C — Run Windows Laptop Base Station
```powershell
cd inspection_rover\laptop_station
pip install -r requirements.txt
# Optional for YOLOv8 AI person + machine detection:
pip install ultralytics

# Run with real hardware:
python server.py --pi-ip <PI_IP_ADDRESS> --phone-url http://<PHONE_IP>:8080/video

# OR test everything right now in Simulation Mode:
python server.py --simulate
```
Open **http://127.0.0.1:8000** in your browser.
