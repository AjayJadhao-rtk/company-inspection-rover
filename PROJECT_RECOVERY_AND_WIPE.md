# Project Recovery, Bill of Materials (BOM), & Safe Pi/Pendrive Wipe Guide

Repository: `https://github.com/AjayJadhao-rtk/company-inspection-rover.git`
Live Web Portal: `https://ajayjadhao-rtk.github.io/company-inspection-rover/`

Use this document whenever you return the borrowed **Raspberry Pi 3B+** & **60 GB USB Pen Drive**, or when you re-open and rebuild the project on new hardware later.

---

## 1. Complete Hardware Bill of Materials (BOM) & Reference Budget (INR)

| Component | Exact Model / Spec Used | Qty | Approx. Quote (INR) | Role |
| :--- | :--- | :---: | :---: | :--- |
| Single-Board Computer | Raspberry Pi 3 Model B+ (with 5V 2.5A+ USB power bank) | 1 | ₹3,800 – ₹4,500 | Edge WebSocket (`:8765`), Mobile App server (`:8088`), YDLIDAR host |
| Boot Storage | USB 3.0 Pen Drive / MicroSD (`>= 32 GB`) | 1 | ₹400 – ₹600 | Raspberry Pi OS Lite (64-bit) |
| Motor Controller MCU | Arduino Mega 2560 | 1 | ₹950 – ₹1,250 | L298N PWM, HC-SR04 timing, MPU-6050 I2C yaw |
| Motor Driver | L298N Dual H-Bridge *(or BTS7960/MDD10A upgrade)* | 1 | ₹180 – ₹250 | Drives 4× DC gear motors (left/right pairs) |
| Drive Motors + Chassis | 4WD Skid-Steer Chassis + 12V Motors *(upgrade rec: JGA25-370 150-200 RPM)* | 1 set | ₹800 – ₹2,800 | Locomotion |
| 2D 360° LiDAR | YDLIDAR G2 (230400 baud, CP2102 USB-UART) | 1 | ₹7,500 – ₹9,500 | 360° laser scanning & SLAM |
| Ultrasonic Sensor | HC-SR04 (5V, Trig=8, Echo=9) | 1 | ₹70 – ₹110 | Transparent glass & low-obstacle emergency stop (`< 30 cm`) |
| 6-Axis IMU | MPU-6050 (GY-521, I2C `0x68`, SDA=20, SCL=21) | 1 | ₹120 – ₹180 | Skid-steer turn yaw & SLAM rotation fusion |
| Long-Range LoRa OLED | Heltec WiFi LoRa 32 V1 (`ESP32` + `SX1276` `866/868 MHz`) | 2 | ₹2,800 – ₹3,600 (pair) | Rover OLED status + Laptop Gateway & Hardware LoRa E-Stop |
| Inspection Camera | Android Phone (`IP Webcam` app) | 1 | Reused | Wireless MJPEG inspection video + Person/Machine AI |
| Power | 12V Battery (Motors) + 5V 2.5A+ Power Bank (Pi) | 2 | ₹1,200 – ₹2,000 | Isolated motor/logic power rails |

**Estimated Total (new build):** ~₹17,800 – ₹24,800 *(excluding reused smartphone)*.

---

## 2. Quick Control Modes Summary
- **Minimalist Phone App (No Laptop Needed):** Connect phone to the rover's Wi-Fi hotspot and open **`http://roverpi.local:8088/`** (or **`http://<PI_IP>:8088/`**). Tap **Add to Home Screen** to install it as a standalone Joystick + LiDAR Radar app. Also works directly from any laptop browser.
- **Full SLAM & Report Station (Laptop):** Run `py -3.12 laptop_station/server.py` and open `http://127.0.0.1:8000` for architectural 2D floorplans, YOLO/OpenCV AI inspection, Patrol mode, and HTML/PDF Company Inspection Reports.

---

## 3. Safe Erasure Before Returning Borrowed Raspberry Pi & Pen Drive

### Option A — Complete Clean Factory Wipe (Recommended if returning the Pen Drive)
1. Shut down Pi safely:
   ```bash
   sudo shutdown -h now
   ```
2. Unplug the USB Pen Drive, plug it into your Windows laptop, and format it cleanly (or flash standard Raspberry Pi OS Lite using Raspberry Pi Imager with blank settings so zero Wi-Fi passwords, SSH keys, or project files remain).

### Option B — Remove Only Project Files, Keys, & Wi-Fi Passwords (Keep OS intact)
SSH into `pi@roverpi.local` and run:
```bash
sudo systemctl disable --now rover-agent.service wifi-watchdog.service || true
sudo rm -f /etc/systemd/system/rover-agent.service /etc/systemd/system/wifi-watchdog.service /usr/local/bin/wifi-watchdog.sh
sudo systemctl daemon-reload

rm -rf ~/pi_node ~/YDLidar-SDK ~/.ssh/authorized_keys
# Remove saved hotspot Wi-Fi profiles (replace HOTSPOT_NAME if needed):
nmcli -t -f NAME connection show | xargs -I{} sudo nmcli connection delete "{}" || true
history -c && cat /dev/null > ~/.bash_history
sudo shutdown -h now
```

*(Your entire codebase, firmware sketches, schematics/pinouts, and documentation remain safely preserved on GitHub for instant rebuilds later.)*
