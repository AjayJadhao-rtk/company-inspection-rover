"""
Raspberry Pi 3 Edge Node for Company Inspection Rover.
Bridges:
  - Arduino Mega (L298N motors) over USB serial
  - YDLIDAR G2 over USB-UART (YDLidar-SDK)
  - Windows Laptop Base Station over Wi-Fi (WebSocket server on port 8765)
"""

from __future__ import annotations

import argparse
import asyncio
import functools
import json
import logging
import math
import os
import signal
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Optional, Set, Tuple

import serial
import serial.tools.list_ports
import websockets

from ydlidar_reader import LidarScan, YDLidarG2Reader, min_front_distance

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(levelname)s: %(message)s")
log = logging.getLogger("rover_agent")


def _probe_is_heltec_lora(dev: str) -> bool:
    """Distinguish Heltec ESP32 LoRa (CP2102) from YDLIDAR G2 (CP2102)."""
    ser = serial.Serial()
    ser.port = dev
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    try:
        ser.open()
        ser.reset_input_buffer()
        ser.write(b"P\n")
        sent_second_ping = False
        start = time.time()
        while time.time() - start < 1.6:
            if not sent_second_ping and (time.time() - start) > 0.9:
                ser.write(b"P\n")
                sent_second_ping = True
            line = ser.readline().decode(errors="ignore").strip()
            if "ROVER_LORA" in line:
                return True
        return False
    except Exception:
        return False
    finally:
        try:
            ser.close()
        except Exception:
            pass


def detect_ports(
    exclude_ports: Optional[Set[str]] = None,
) -> Tuple[Optional[str], Optional[str], Optional[str]]:
    """
    Auto-detect Arduino Mega, YDLIDAR G2, and Heltec LoRa USB serial ports on Linux.
    - Arduino Mega uses Atmega16U2 (VID 0x2341 / 0x2A03) or ttyACM*.
    - YDLIDAR G2 and Heltec V1 both use CP2102 (0x10C4); probes 'P' -> ROVER_LORA_OK when >=2 CP210x exist.
    """
    excluded = exclude_ports or set()
    arduino_port: Optional[str] = None
    lidar_port: Optional[str] = None
    lora_port: Optional[str] = None
    cp210x_ports = []

    for port in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
        vid = port.vid
        dev = port.device
        desc = (port.description or "").lower()
        manu = (port.manufacturer or "").lower()
        if dev in excluded:
            continue
        if vid in (0x2341, 0x2A03) or "arduino" in desc or "ttyacm" in dev.lower():
            if arduino_port is None:
                arduino_port = dev
        elif vid == 0x10C4 or "cp210" in desc:
            cp210x_ports.append(dev)
        elif vid == 0x303A or "espressif" in manu or "heltec" in desc:
            if lora_port is None:
                lora_port = dev
        elif vid == 0x1A86 or "ch340" in desc or "ch910" in desc:
            # Prefer ttyACM/genuine Mega first; CH340 falls back to Arduino if Mega missing, else LoRa
            if arduino_port is None and "ch910" not in desc:
                arduino_port = dev
            elif lora_port is None:
                lora_port = dev

    if len(cp210x_ports) >= 2:
        for dev in cp210x_ports:
            if _probe_is_heltec_lora(dev):
                if lora_port is None:
                    lora_port = dev
            elif lidar_port is None:
                lidar_port = dev
        if lidar_port is None:
            lidar_port = next((d for d in cp210x_ports if d != lora_port), cp210x_ports[0])
    elif len(cp210x_ports) == 1:
        dev = cp210x_ports[0]
        if lora_port is None and _probe_is_heltec_lora(dev):
            lora_port = dev
        else:
            lidar_port = dev

    return arduino_port, lidar_port, lora_port


class ArduinoBridge:
    """Thread-safe serial bridge to Arduino Mega (motors + HC-SR04 + MPU-6050)."""

    def __init__(self, port: Optional[str], baudrate: int = 115200, simulate: bool = False) -> None:
        self.port = port
        self.baudrate = baudrate
        self.simulate = simulate
        self._ser: Optional[serial.Serial] = None
        self.last_cmd: Tuple[int, int] = (0, 0)
        self._last_serial_tx_ts = 0.0
        self.connected = False
        self.ultra_cm: Optional[float] = None
        self.imu_yaw_deg: Optional[float] = None
        self.last_sensor_ts = 0.0
        self._rx_buf = ""

    def connect(self) -> bool:
        if self.simulate:
            self.connected = True
            self.ultra_cm = 120.0
            self.imu_yaw_deg = 0.0
            log.info("ArduinoBridge running in SIMULATE mode.")
            return True
        if not self.port:
            log.warning("Arduino serial port not found; motor commands disabled.")
            return False
        try:
            self._ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            time.sleep(2.0)  # Arduino Mega resets on serial open
            self._ser.reset_input_buffer()
            self._rx_buf = ""
            self._ser.write(b"P\n")
            reply = ""
            deadline = time.time() + 0.6
            while time.time() < deadline:
                line = self._ser.readline().decode(errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("SENS,"):
                    self._parse_sensor_line(line)
                    continue
                reply = line
                if line == "PONG":
                    break
            self.connected = True
            log.info("Connected to Arduino Mega on %s (reply=%s)", self.port, reply or "none")
            return True
        except Exception as exc:
            log.error("Failed to connect to Arduino on %s: %s", self.port, exc)
            self.connected = False
            return False

    def _parse_sensor_line(self, line: str) -> None:
        if not line.startswith("SENS,"):
            return
        parts = line.split(",")
        if len(parts) < 3:
            return
        try:
            u = float(parts[1])
            self.ultra_cm = round(u, 1) if u > 0.0 else None
        except ValueError:
            self.ultra_cm = None
        if parts[2].strip().upper() == "NA":
            self.imu_yaw_deg = None
        else:
            try:
                self.imu_yaw_deg = round(float(parts[2]), 1)
            except ValueError:
                pass
        self.last_sensor_ts = time.time()

    def poll_sensors(self) -> None:
        """Non-blocking read of pending SENS,<ultra_cm>,<yaw_deg> lines from Mega."""
        if self.simulate or not self._ser or not self.connected:
            return
        try:
            waiting = self._ser.in_waiting
            if waiting <= 0:
                return
            chunk = self._ser.read(waiting).decode("ascii", errors="ignore")
            self._rx_buf += chunk
            while "\n" in self._rx_buf:
                line, self._rx_buf = self._rx_buf.split("\n", 1)
                line = line.strip()
                if line.startswith("SENS,"):
                    self._parse_sensor_line(line)
        except Exception as exc:
            log.debug("Serial sensor read error: %s", exc)

    def zero_imu(self) -> None:
        if self.simulate:
            self.imu_yaw_deg = 0.0
            return
        if self._ser and self.connected:
            try:
                self._ser.write(b"Z\n")
            except Exception:
                pass

    def send_motors(self, left: int, right: int) -> None:
        left = max(-255, min(255, int(left)))
        right = max(-255, min(255, int(right)))
        if left == 0 and right == 0:
            if self.last_cmd != (0, 0):
                self.stop()
            return
        now = time.time()
        if (left, right) == self.last_cmd and (now - self._last_serial_tx_ts) < 0.28:
            return
        self.last_cmd = (left, right)
        self._last_serial_tx_ts = now
        if self.simulate or not self._ser:
            return
        try:
            cmd = f"M,{left},{right}\n".encode("ascii")
            self._ser.write(cmd)
        except Exception as exc:
            log.error("Serial write error: %s", exc)
            self.connected = False
            try:
                if self._ser:
                    self._ser.close()
            except Exception:
                pass
            self._ser = None

    def stop(self) -> None:
        self.last_cmd = (0, 0)
        self._last_serial_tx_ts = time.time()
        if self.simulate or not self._ser:
            return
        try:
            self._ser.write(b"S\n")
            self._ser.flush()
        except Exception:
            pass

    def close(self) -> None:
        self.stop()
        if self._ser:
            self._ser.close()
            self._ser = None


class LoRaBridge:
    """Optional USB serial bridge to the onboard Heltec ESP32 LoRa OLED node."""

    def __init__(self, port: Optional[str] = None, baudrate: int = 115200) -> None:
        self.port = port
        self.baudrate = baudrate
        self._ser: Optional[serial.Serial] = None
        self.connected = False
        self._rx_buf = ""
        self._last_tx_ts = 0.0

    def connect(self) -> bool:
        if not self.port:
            return False
        try:
            self._ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            self._ser.reset_input_buffer()
            self._rx_buf = ""
            self.connected = True
            log.info("Connected to Rover Heltec LoRa OLED on %s", self.port)
            return True
        except Exception as exc:
            log.warning("Heltec LoRa connect failed on %s: %s", self.port, exc)
            self.connected = False
            return False

    def send_status(
        self,
        front_m: Optional[float],
        ultra_cm: Optional[float],
        yaw_deg: Optional[float],
        safety_stop: bool,
        arduino_ok: bool,
        wifi_clients: int,
    ) -> None:
        if not self._ser or not self.connected:
            return
        now = time.time()
        if now - self._last_tx_ts < 0.30:
            return
        self._last_tx_ts = now
        f_txt = f"{front_m:.2f}" if front_m is not None else "-1.0"
        u_txt = f"{ultra_cm:.1f}" if ultra_cm is not None else "-1.0"
        y_txt = f"{yaw_deg:.1f}" if yaw_deg is not None else "NA"
        line = f"STAT,{f_txt},{u_txt},{y_txt},{int(safety_stop)},{int(arduino_ok)},{wifi_clients}\n"
        try:
            self._ser.write(line.encode("ascii"))
        except Exception:
            self.connected = False
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def poll_commands(self) -> Optional[str]:
        if not self._ser or not self.connected:
            return None
        try:
            waiting = self._ser.in_waiting
            if waiting <= 0:
                return None
            self._rx_buf += self._ser.read(waiting).decode("ascii", errors="ignore")
            latest_cmd: Optional[str] = None
            while "\n" in self._rx_buf:
                line, self._rx_buf = self._rx_buf.split("\n", 1)
                line = line.strip()
                if line.startswith("CMD,"):
                    latest_cmd = line[4:].strip().upper()
            return latest_cmd
        except Exception:
            return None

    def close(self) -> None:
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None


class RoverAgent:
    def __init__(
        self,
        arduino: ArduinoBridge,
        lidar: YDLidarG2Reader,
        lora: Optional[LoRaBridge] = None,
        safety_stop_m: float = 0.42,
        ultra_stop_cm: float = 30.0,
        arduino_port_override: Optional[str] = None,
        lidar_port_override: Optional[str] = None,
        lora_port_override: Optional[str] = None,
        simulate: bool = False,
    ) -> None:
        self.arduino = arduino
        self.lidar = lidar
        self.lora = lora or LoRaBridge()
        self.safety_stop_m = safety_stop_m
        self.ultra_stop_cm = ultra_stop_cm
        self.arduino_port_override = arduino_port_override
        self.lidar_port_override = lidar_port_override
        self.lora_port_override = lora_port_override
        self.simulate = simulate
        self.clients: Set[Any] = set()
        self.client_roles: dict[Any, str] = {}
        self._telemetry_tick = 0
        self.target_left = 0
        self.target_right = 0
        self.last_drive_msg_ts = 0.0
        self.safety_enabled = True
        self.safety_triggered = False
        self.safety_reason = ""
        self.auto_explore = False
        self._auto_state = "FORWARD"
        self._auto_state_until = 0.0
        self._auto_state_start = 0.0
        self._auto_turn_dir = 1
        self._hotplug_in_progress = False
        self._last_hotplug_ts = 0.0

    def _compute_onboard_auto(self, scan: Optional[LidarScan]) -> Tuple[int, int]:
        """Stand-alone reactive obstacle avoidance when driven directly from mobile app."""
        if scan is None or not scan.angles or not scan.ranges:
            return (0, 0)

        front, left_w, right_w = [], [], []
        for a, r in zip(scan.angles, scan.ranges):
            if r < self.lidar.min_range_m or r > 10.0:
                continue
            deg = math.degrees(a)
            if -36.0 <= deg <= 36.0:
                front.append(r)
            elif 38.0 < deg <= 125.0:
                left_w.append(r)
            elif -125.0 <= deg < -38.0:
                right_w.append(r)

        front.sort()
        min_f = front[3] if len(front) >= 4 else (front[0] if front else 1.5)
        if self.arduino.ultra_cm is not None and 2.0 <= self.arduino.ultra_cm < 180.0:
            min_f = min(min_f, self.arduino.ultra_cm / 100.0)
        avg_l = sum(left_w) / len(left_w) if left_w else 1.0
        avg_r = sum(right_w) / len(right_w) if right_w else 1.0

        now = time.time()
        if self._auto_state == "BACKING":
            if now < self._auto_state_until:
                return (-150, -150)
            self._auto_state = "TURNING"
            self._auto_turn_dir = 1 if avg_l >= avg_r else -1
            self._auto_state_start = now
            self._auto_state_until = now + 0.55

        if self._auto_state == "TURNING":
            if (now < self._auto_state_until or min_f < 0.85) and (now - self._auto_state_start) < 2.2:
                return (-245, 245) if self._auto_turn_dir > 0 else (245, -245)
            self._auto_state = "FORWARD"

        if min_f < 0.44:
            self._auto_state = "BACKING"
            self._auto_state_start = now
            self._auto_state_until = now + 0.60
            return (-150, -150)

        if min_f < 0.72:
            self._auto_state = "TURNING"
            self._auto_turn_dir = 1 if avg_l >= avg_r else -1
            self._auto_state_start = now
            self._auto_state_until = now + 0.50
            return (-245, 245) if self._auto_turn_dir > 0 else (245, -245)

        steer = 0
        if avg_l < 0.75:
            steer -= int((0.75 - avg_l) * 110)
        if avg_r < 0.75:
            steer += int((0.75 - avg_r) * 110)
        steer = max(-55, min(55, steer))
        return (155 - steer, 155 + steer)

    def _apply_safety_and_drive(self, scan: Optional[LidarScan]) -> None:
        now = time.time()
        if self.auto_explore:
            self.target_left, self.target_right = self._compute_onboard_auto(scan)
            self.last_drive_msg_ts = now
        # Deadman timeout: if laptop/phone stops sending commands for >0.45s, stop motors quickly
        elif now - self.last_drive_msg_ts > 0.45 and (self.target_left != 0 or self.target_right != 0):
            self.target_left = 0
            self.target_right = 0

        left, right = self.target_left, self.target_right
        front_dist = min_front_distance(scan, min_valid_m=self.lidar.min_range_m)
        ultra_cm = self.arduino.ultra_cm

        # Block any forward/curve-forward motion if safety brake enabled and front obstacle too close
        moving_forward = (left + right) > 20 and min(left, right) >= 0
        lidar_hit = front_dist is not None and front_dist < self.safety_stop_m
        ultra_hit = ultra_cm is not None and 2.0 <= ultra_cm < self.ultra_stop_cm

        if self.safety_enabled and moving_forward and (lidar_hit or ultra_hit):
            left, right = 0, 0
            self.safety_triggered = True
            self.safety_reason = "ultrasonic" if ultra_hit and not lidar_hit else "lidar"
        else:
            self.safety_triggered = False
            self.safety_reason = ""

        self.arduino.send_motors(left, right)

    async def ws_handler(self, websocket: Any) -> None:
        peer = websocket.remote_address
        log.info("Base station connected: %s", peer)
        self.clients.add(websocket)
        self.client_roles[websocket] = "station"
        try:
            async for raw in websocket:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    continue

                mtype = msg.get("type")
                if mtype == "hello":
                    self.client_roles[websocket] = str(msg.get("role", "station"))
                elif mtype == "drive":
                    left_cmd = int(msg.get("left", 0))
                    right_cmd = int(msg.get("right", 0))
                    # Ignore idle (0,0) keepalives if onboard Auto-Explore is running
                    if self.auto_explore and left_cmd == 0 and right_cmd == 0:
                        continue
                    self.auto_explore = False
                    self.target_left = left_cmd
                    self.target_right = right_cmd
                    self.last_drive_msg_ts = time.time()
                    self._apply_safety_and_drive(self.lidar.get_latest_scan())
                elif mtype == "stop":
                    self.auto_explore = False
                    self.target_left = 0
                    self.target_right = 0
                    self.arduino.stop()
                elif mtype == "auto":
                    self.auto_explore = bool(msg.get("enabled", False))
                    self._auto_state = "FORWARD"
                    if not self.auto_explore:
                        self.target_left = 0
                        self.target_right = 0
                        self.arduino.stop()
                elif mtype == "zero_imu":
                    self.arduino.zero_imu()
                elif mtype == "safety":
                    self.safety_enabled = bool(msg.get("enabled", True))
                elif mtype == "lidar_config":
                    if "min_range_m" in msg:
                        self.lidar.min_range_m = max(0.15, min(1.0, float(msg["min_range_m"])))
                    if "angle_offset_deg" in msg:
                        self.lidar.angle_offset_rad = math.radians(float(msg["angle_offset_deg"]))
                elif mtype == "ping":
                    await websocket.send(json.dumps({"type": "pong", "ts": time.time()}))
        except websockets.ConnectionClosed:
            pass
        finally:
            self.clients.discard(websocket)
            self.client_roles.pop(websocket, None)
            log.info("Base station disconnected: %s", peer)
            if not self.clients:
                self.auto_explore = False
                self.target_left = 0
                self.target_right = 0
                self.arduino.stop()

    async def _check_hotplug(self) -> None:
        if self.simulate or self._hotplug_in_progress:
            return
        now = time.time()
        min_gap = 8.0 if (self.arduino.connected and self.lidar.is_running) else 3.0
        if now - self._last_hotplug_ts < min_gap:
            return
        self._last_hotplug_ts = now
        self._hotplug_in_progress = True
        try:
            used_ports: Set[str] = set()
            if self.arduino.connected and self.arduino.port:
                used_ports.add(self.arduino.port)
            if self.lidar.is_running and self.lidar.port:
                used_ports.add(self.lidar.port)
            if self.lora.connected and self.lora.port:
                used_ports.add(self.lora.port)

            auto_arduino, auto_lidar, auto_lora = await asyncio.to_thread(detect_ports, used_ports)
            if not self.arduino.connected:
                a_port = self.arduino_port_override or auto_arduino
                if a_port and os.path.exists(a_port):
                    self.arduino.port = a_port
                    await asyncio.to_thread(self.arduino.connect)

            if not self.lidar.is_running:
                l_port = self.lidar_port_override or auto_lidar
                if l_port and os.path.exists(l_port):
                    self.lidar.port = l_port
                    try:
                        await asyncio.to_thread(self.lidar.start)
                    except Exception as exc:
                        log.warning("YDLIDAR G2 hotplug start error: %s", exc)

            if not self.lora.connected:
                lo_port = self.lora_port_override or auto_lora
                if lo_port and os.path.exists(lo_port) and lo_port not in used_ports:
                    self.lora.port = lo_port
                    await asyncio.to_thread(self.lora.connect)
        finally:
            self._hotplug_in_progress = False

    async def telemetry_loop(self) -> None:
        while True:
            if not (self.arduino.connected and self.lidar.is_running and self.lora.connected):
                asyncio.create_task(self._check_hotplug())

            self.arduino.poll_sensors()
            lora_cmd = self.lora.poll_commands()
            if lora_cmd == "STOP":
                self.target_left = 0
                self.target_right = 0
                self.arduino.stop()
                self.safety_triggered = True
                self.safety_reason = "lora_estop"
                log.warning("Emergency STOP triggered via Heltec LoRa link!")

            scan = self.lidar.get_latest_scan()
            self._apply_safety_and_drive(scan)
            front_dist = min_front_distance(scan, min_valid_m=self.lidar.min_range_m)

            self.lora.send_status(
                front_m=front_dist,
                ultra_cm=self.arduino.ultra_cm,
                yaw_deg=self.arduino.imu_yaw_deg,
                safety_stop=self.safety_triggered,
                arduino_ok=self.arduino.connected,
                wifi_clients=len(self.clients),
            )

            if self.clients:
                self._telemetry_tick += 1
                base_payload = {
                    "type": "telemetry",
                    "ts": time.time(),
                    "arduino_connected": self.arduino.connected,
                    "lora_connected": self.lora.connected,
                    "motors": list(self.arduino.last_cmd),
                    "safety_enabled": self.safety_enabled,
                    "safety_stop": self.safety_triggered,
                    "safety_reason": self.safety_reason,
                    "auto_explore": self.auto_explore,
                    "min_front_m": round(front_dist, 3) if front_dist is not None else None,
                    "ultra_cm": self.arduino.ultra_cm,
                    "imu_yaw_deg": self.arduino.imu_yaw_deg,
                }
                station_data: Optional[str] = None
                mobile_data: Optional[str] = None

                async def _send_one(ws_client: Any, raw_msg: str) -> Optional[Any]:
                    try:
                        await asyncio.wait_for(ws_client.send(raw_msg), timeout=0.45)
                        return None
                    except Exception:
                        return ws_client

                tasks = []
                for ws in list(self.clients):
                    role = self.client_roles.get(ws, "station")
                    if role == "mobile":
                        if mobile_data is None:
                            mob = dict(base_payload)
                            if scan and (self._telemetry_tick % 2 == 0):
                                mob["scan"] = {
                                    "angles": [round(a, 3) for a in scan.angles[::3]],
                                    "ranges": [round(r, 2) for r in scan.ranges[::3]],
                                }
                            mobile_data = json.dumps(mob)
                        tasks.append(_send_one(ws, mobile_data))
                    else:
                        if station_data is None:
                            st_p = dict(base_payload)
                            st_p["scan"] = {
                                "angles": scan.angles if scan else [],
                                "ranges": scan.ranges if scan else [],
                            }
                            station_data = json.dumps(st_p)
                        tasks.append(_send_one(ws, station_data))

                if tasks:
                    results = await asyncio.gather(*tasks, return_exceptions=True)
                    for dead in results:
                        if dead is not None and not isinstance(dead, Exception):
                            self.clients.discard(dead)
                            self.client_roles.pop(dead, None)

            await asyncio.sleep(0.1)


class _MobileAppHandler(SimpleHTTPRequestHandler):
    extensions_map = {
        **SimpleHTTPRequestHandler.extensions_map,
        ".webmanifest": "application/manifest+json",
        ".svg": "image/svg+xml",
    }

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, format: str, *args: Any) -> None:
        return


def start_mobile_app_server(http_port: int) -> Optional[ThreadingHTTPServer]:
    if http_port <= 0:
        return None
    app_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mobile_app")
    if not os.path.isdir(app_dir):
        log.warning("Mobile app folder missing (%s); direct phone UI disabled.", app_dir)
        return None
    handler = functools.partial(_MobileAppHandler, directory=app_dir)
    srv = ThreadingHTTPServer(("0.0.0.0", http_port), handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    log.info("Minimalist Mobile Joystick App ready at http://0.0.0.0:%d", http_port)
    return srv


async def main_async(args: argparse.Namespace) -> None:
    http_srv = start_mobile_app_server(args.http_port)

    # Wait briefly on cold boot so USB-serial devices finish enumerating
    auto_arduino, auto_lidar, auto_lora = None, None, None
    if not args.simulate:
        for _ in range(8):
            auto_arduino, auto_lidar, auto_lora = detect_ports()
            if (args.arduino_port or auto_arduino) and (args.lidar_port or auto_lidar):
                break
            await asyncio.sleep(1.0)

    arduino_port = args.arduino_port or auto_arduino
    lidar_port = args.lidar_port or auto_lidar or "/dev/ttyUSB0"
    lora_port = args.lora_port or auto_lora

    log.info("Detected ports -> Arduino: %s | YDLIDAR G2: %s | Heltec LoRa: %s", arduino_port, lidar_port, lora_port)

    arduino = ArduinoBridge(port=arduino_port, simulate=args.simulate)
    arduino.connect()

    lora = LoRaBridge(port=lora_port)
    if lora_port and not args.simulate:
        lora.connect()

    lidar = YDLidarG2Reader(
        port=lidar_port,
        min_range_m=args.min_range,
        angle_offset_deg=args.lidar_offset_deg,
        simulate=args.simulate,
    )
    try:
        if not lidar.start():
            log.warning("YDLIDAR G2 failed to start on %s; continuing without live scans.", lidar_port)
    except Exception as exc:
        log.warning("YDLIDAR G2 error (%s); continuing without live scans.", exc)

    agent = RoverAgent(
        arduino=arduino,
        lidar=lidar,
        lora=lora,
        safety_stop_m=args.safety_stop,
        ultra_stop_cm=args.ultra_stop_cm,
        arduino_port_override=args.arduino_port,
        lidar_port_override=args.lidar_port,
        lora_port_override=args.lora_port,
        simulate=args.simulate,
    )

    stop_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stop_event.set)
        except NotImplementedError:
            pass

    log.info("Starting WebSocket server on ws://0.0.0.0:%d", args.port)
    async with websockets.serve(
        agent.ws_handler,
        "0.0.0.0",
        args.port,
        max_size=2**22,
        compression=None,
        ping_interval=15,
        ping_timeout=15,
    ):
        telemetry_task = asyncio.create_task(agent.telemetry_loop())
        stop_task = asyncio.create_task(stop_event.wait())
        try:
            await asyncio.wait({telemetry_task, stop_task}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            telemetry_task.cancel()
            stop_task.cancel()
            if http_srv:
                http_srv.shutdown()
                http_srv.server_close()
            lidar.stop()
            lora.close()
            arduino.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Raspberry Pi 3 Rover Edge Agent")
    parser.add_argument("--port", type=int, default=8765, help="WebSocket server port")
    parser.add_argument("--http-port", type=int, default=8088, help="Direct Mobile Joystick App HTTP port (0 to disable)")
    parser.add_argument("--arduino-port", type=str, default=None, help="Arduino Mega serial port")
    parser.add_argument("--lidar-port", type=str, default=None, help="YDLIDAR G2 serial port")
    parser.add_argument("--lora-port", type=str, default=None, help="Heltec ESP32 LoRa OLED USB serial port")
    parser.add_argument("--safety-stop", type=float, default=0.42, help="Front LiDAR safety stop (meters)")
    parser.add_argument("--ultra-stop-cm", type=float, default=30.0, help="Front HC-SR04 safety stop (cm)")
    parser.add_argument("--min-range", type=float, default=0.14, help="Ignore LiDAR hits closer than this (meters)")
    parser.add_argument("--lidar-offset-deg", type=float, default=180.0, help="Rotate LiDAR 0-deg heading offset")
    parser.add_argument("--simulate", action="store_true", help="Run with simulated LiDAR/Arduino")
    return parser.parse_args()


if __name__ == "__main__":
    try:
        asyncio.run(main_async(parse_args()))
    except KeyboardInterrupt:
        log.info("Rover agent stopped by user.")
