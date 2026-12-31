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
import base64
import concurrent.futures
import functools
import hashlib
import hmac
import ipaddress
import json
import logging
import math
import os
import re
import secrets
import shutil
import signal
import socket
import threading
import time
import urllib.parse
import urllib.request
from collections import deque
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional, Set, Tuple

import serial
import serial.tools.list_ports
import websockets

from ydlidar_reader import LidarScan, YDLidarG2Reader, min_front_distance

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(levelname)s: %(message)s")
log = logging.getLogger("rover_agent")

CONTROL_PIN_DEFAULT = "2258"
DISCOVERY_TOPIC_DEFAULT = "company-inspection-rover-ajayjadhao-live"
MAX_WS_CLIENTS = 12
ALLOWED_CAM_PORTS = {80, 443, 5000, 8000, 8080, 8081}
SECURITY_HEADERS = {
    "X-Content-Type-Options": "nosniff",
    "X-Frame-Options": "DENY",
    "Referrer-Policy": "no-referrer",
    "Permissions-Policy": "geolocation=(), microphone=(), camera=()",
    "Content-Security-Policy": (
        "default-src 'self'; "
        "img-src 'self' data: blob: http://10.* http://192.168.* http://localhost:* https://*.trycloudflare.com; "
        "connect-src 'self' ws: wss: http://10.* http://192.168.* https://*.trycloudflare.com https://ntfy.sh; "
        "style-src 'self' 'unsafe-inline'; "
        "script-src 'self' 'unsafe-inline'; "
        "frame-ancestors 'none'"
    ),
}
_PRIVATE_ORIGIN_RE = re.compile(
    r"^https?://(localhost|127\.0\.0\.1|roverpi\.local|10\.\d+\.\d+\.\d+|192\.168\.\d+\.\d+|172\.(1[6-9]|2\d|3[01])\.\d+\.\d+)(:\d+)?$",
    re.IGNORECASE,
)


def is_safe_lan_cam_url(url: str) -> bool:
    """Validate that a camera URL targets a private RFC1918 LAN IP (prevents SSRF)."""
    try:
        p = urllib.parse.urlparse(url.strip())
        if p.scheme not in ("http", "https") or not p.hostname:
            return False
        ip = ipaddress.ip_address(p.hostname)
        if not (ip.is_private and not ip.is_loopback and not ip.is_link_local and not ip.is_multicast):
            return False
        port = p.port or (443 if p.scheme == "https" else 80)
        return port in ALLOWED_CAM_PORTS
    except Exception:
        return False


def is_allowed_origin(origin: str, host_hdr: str = "") -> bool:
    """Block cross-site browser attacks (CSWSH / CORS) from untrusted external domains."""
    o = (origin or "").strip().rstrip("/")
    if not o or o == "null" or o.startswith("file://"):
        return True
    try:
        po = urllib.parse.urlparse(o)
        if po.scheme not in ("http", "https") or not po.netloc:
            return False
        if host_hdr and po.netloc.lower() == host_hdr.strip().lower():
            return True
        if po.scheme == "https" and (
            po.hostname in ("rovercontrol.com", "www.rovercontrol.com", "ajayjadhao-rtk.github.io")
            or (po.hostname and po.hostname.endswith(".trycloudflare.com"))
        ):
            return True
        return bool(_PRIVATE_ORIGIN_RE.match(o))
    except Exception:
        return False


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
    """Thread-safe serial bridge to Arduino Mega (motors + encoders + HC-SR04 + MPU-6050 + MQ-2 + GPS + GSM)."""

    def __init__(self, port: Optional[str], baudrate: int = 115200, simulate: bool = False) -> None:
        self.port = port
        self.baudrate = baudrate
        self.simulate = simulate
        self._ser: Optional[serial.Serial] = None
        self.last_cmd: Tuple[int, int] = (0, 0)
        self._last_serial_tx_ts = 0.0
        self._stop_confirm_ticks = 0
        self.connected = False
        self.ultra_cm: Optional[float] = None
        self.imu_yaw_deg: Optional[float] = None
        self.gas_raw: Optional[int] = None
        self.gas_pct: Optional[float] = None
        self.enc_total_l: int = 0
        self.enc_total_r: int = 0
        self.gps_lat: Optional[float] = None
        self.gps_lon: Optional[float] = None
        self.last_sensor_ts = 0.0
        self._rx_buf = ""

    def connect(self) -> bool:
        if self.simulate:
            self.connected = True
            self.ultra_cm = 120.0
            self.imu_yaw_deg = 0.0
            self.gas_raw = 145
            self.gas_pct = 14.2
            self.gps_lat = 18.52043
            self.gps_lon = 73.85674
            log.info("ArduinoBridge running in SIMULATE mode.")
            return True
        if not self.port:
            log.warning("Arduino serial port not found; motor commands disabled.")
            return False
        try:
            self._ser = serial.Serial(self.port, self.baudrate, timeout=0.1, write_timeout=0.15)
            time.sleep(2.0)  # Arduino Mega resets on serial open
            self._ser.reset_input_buffer()
            self._rx_buf = ""
            self._ser.write(b"\nP\n")
            reply = ""
            deadline = time.time() + 1.0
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
        if len(parts) >= 4:
            try:
                raw_g = max(0, min(1023, int(float(parts[3].strip()))))
                self.gas_raw = raw_g
                self.gas_pct = round(raw_g / 1023.0 * 100.0, 1)
            except ValueError:
                pass
        if len(parts) >= 6:
            try:
                self.enc_total_l += int(parts[4].strip())
                self.enc_total_r += int(parts[5].strip())
            except ValueError:
                pass
        if len(parts) >= 8:
            lat_s = parts[6].strip().upper()
            lon_s = parts[7].strip().upper()
            if lat_s != "NA" and lon_s != "NA":
                try:
                    self.gps_lat = round(float(lat_s), 6)
                    self.gps_lon = round(float(lon_s), 6)
                except ValueError:
                    pass
        self.last_sensor_ts = time.time()

    def send_sms(self, phone: str, message: str) -> bool:
        clean_phone = re.sub(r"[^0-9+]", "", (phone or "").strip())
        clean_msg = re.sub(r"[\r\n,]+", " ", (message or "").strip())[:140]
        if len(clean_phone) < 7 or not clean_msg:
            return False
        if self.simulate:
            log.info("SIMULATED GSM SMS to %s: %s", clean_phone, clean_msg)
            return True
        if self._ser and self.connected:
            try:
                self._ser.write(f"SMS,{clean_phone},{clean_msg}\n".encode("ascii", errors="ignore"))
                return True
            except Exception as exc:
                log.warning("GSM SMS send error: %s", exc)
        return False

    def poll_sensors(self) -> None:
        """Non-blocking read of pending SENS,<ultra_cm>,<yaw_deg>,<gas_raw> lines from Mega."""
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
            elif self._stop_confirm_ticks > 0:
                self._stop_confirm_ticks -= 1
                self._write_stop()
            return
        self._stop_confirm_ticks = 0
        now = time.time()
        if (left, right) == self.last_cmd and (now - self._last_serial_tx_ts) < 0.12:
            return
        prev_l, prev_r = self.last_cmd
        reversing = (prev_l * left < 0) or (prev_r * right < 0)
        self.last_cmd = (left, right)
        self._last_serial_tx_ts = now
        if self.simulate or not self._ser:
            return
        try:
            if reversing:
                # Brief zero-cross pause avoids H-bridge shoot-through brownouts & serial glitches
                self._ser.write(b"\nS\n")
                time.sleep(0.02)
            cmd = f"\nM,{left},{right}\n".encode("ascii")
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

    def _write_stop(self) -> None:
        if self.simulate or not self._ser:
            return
        try:
            self._ser.write(b"\nS\n")
        except Exception as exc:
            log.debug("Serial stop write error: %s", exc)

    def stop(self) -> None:
        self.last_cmd = (0, 0)
        self._last_serial_tx_ts = time.time()
        self._stop_confirm_ticks = 3
        self._write_stop()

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
        gas_threshold: int = 420,
        gsm_phone: str = "",
        arduino_port_override: Optional[str] = None,
        lidar_port_override: Optional[str] = None,
        lora_port_override: Optional[str] = None,
        simulate: bool = False,
        control_pin: str = CONTROL_PIN_DEFAULT,
    ) -> None:
        self.arduino = arduino
        self.lidar = lidar
        self.lora = lora or LoRaBridge()
        self.safety_stop_m = safety_stop_m
        self.ultra_stop_cm = ultra_stop_cm
        self.gas_threshold = max(50, min(1023, int(gas_threshold)))
        self.gsm_phone = (gsm_phone or "").strip()
        self._last_gsm_alert_ts = 0.0
        self.arduino_port_override = arduino_port_override
        self.lidar_port_override = lidar_port_override
        self.lora_port_override = lora_port_override
        self.simulate = simulate
        self.control_pin = (control_pin or "").strip()
        self._token_secret = secrets.token_bytes(32)
        self._global_auth_fails = 0
        self._global_auth_lock_until = 0.0
        self.remote_url = ""
        self.clients: Set[Any] = set()
        self.client_roles: dict[Any, str] = {}
        self.authed_clients: Set[Any] = set()
        self._auth_failures: Dict[Any, Tuple[int, float]] = {}
        self._telemetry_tick = 0
        self.target_left = 0
        self.target_right = 0
        self.last_drive_msg_ts = 0.0
        self.safety_enabled = True
        self.safety_triggered = False
        self.safety_reason = ""
        self.stop_seq = 0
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

    def issue_token(self, ttl_s: int = 14400) -> str:
        exp = str(int(time.time()) + ttl_s)
        sig = hmac.new(self._token_secret, exp.encode("ascii"), hashlib.sha256).hexdigest()[:32]
        return f"{exp}.{sig}"

    def verify_token(self, token: str) -> bool:
        if not self.control_pin:
            return True
        if not token or "." not in token:
            return False
        exp, sig = token.split(".", 1)
        try:
            if int(exp) < int(time.time()):
                return False
        except ValueError:
            return False
        expected = hmac.new(self._token_secret, exp.encode("ascii"), hashlib.sha256).hexdigest()[:32]
        return hmac.compare_digest(sig, expected)

    def trigger_stop(self) -> None:
        self.auto_explore = False
        self.target_left = 0
        self.target_right = 0
        self.stop_seq += 1
        self.arduino.stop()

    def _apply_safety_and_drive(self, scan: Optional[LidarScan]) -> None:
        now = time.time()
        if self.auto_explore:
            self.target_left, self.target_right = self._compute_onboard_auto(scan)
            self.last_drive_msg_ts = now
        # Deadman timeout: if laptop/phone stops sending commands for >0.38s, stop motors immediately
        elif now - self.last_drive_msg_ts > 0.38 and (self.target_left != 0 or self.target_right != 0):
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
        if len(self.clients) >= MAX_WS_CLIENTS:
            log.warning("SECURITY: Max WebSocket client cap (%d) reached; rejecting %s", MAX_WS_CLIENTS, websocket.remote_address)
            await websocket.close(1013, "Server busy")
            return
        peer = websocket.remote_address
        log.info("Base station connected: %s", peer)
        self.clients.add(websocket)
        self.client_roles[websocket] = "station"
        require_pin = bool(self.control_pin)
        if not require_pin:
            self.authed_clients.add(websocket)
        msg_window: deque[float] = deque()
        try:
            await websocket.send(json.dumps({
                "type": "auth_status",
                "locked": websocket not in self.authed_clients,
                "pin_required": require_pin,
                "remote_url": self.remote_url if websocket in self.authed_clients else "",
            }))
        except Exception:
            pass
        try:
            async for raw in websocket:
                now_msg = time.time()
                msg_window.append(now_msg)
                while msg_window and (now_msg - msg_window[0]) > 2.0:
                    msg_window.popleft()
                if len(msg_window) > 120:
                    log.warning("SECURITY: Rate limit exceeded by %s; disconnecting", peer)
                    await websocket.close(1008, "Rate limit exceeded")
                    break
                if isinstance(raw, (bytes, str)) and len(raw) > 16384:
                    continue
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    continue

                mtype = msg.get("type")
                if mtype == "hello":
                    self.client_roles[websocket] = str(msg.get("role", "station"))[:16]
                    await websocket.send(json.dumps({
                        "type": "auth_status",
                        "locked": websocket not in self.authed_clients,
                        "pin_required": require_pin,
                        "remote_url": self.remote_url if websocket in self.authed_clients else "",
                    }))
                    continue
                elif mtype == "ping":
                    await websocket.send(json.dumps({"type": "pong", "ts": time.time()}))
                    continue
                elif mtype == "auth":
                    fails, blocked_until = self._auth_failures.get(websocket, (0, 0.0))
                    now = time.time()
                    if now < max(blocked_until, self._global_auth_lock_until):
                        wait_s = int(max(1, max(blocked_until, self._global_auth_lock_until) - now))
                        await websocket.send(json.dumps({
                            "type": "auth_result",
                            "ok": False,
                            "locked": True,
                            "error": f"Locked due to failed attempts. Wait {wait_s}s.",
                        }))
                        continue
                    pin_try = str(msg.get("pin", "")).strip()
                    tok_try = str(msg.get("token", "")).strip()
                    ok_auth = (
                        not require_pin
                        or hmac.compare_digest(pin_try, self.control_pin)
                        or self.verify_token(tok_try)
                    )
                    if ok_auth:
                        self._auth_failures.pop(websocket, None)
                        self._global_auth_fails = 0
                        self._global_auth_lock_until = 0.0
                        self.authed_clients.add(websocket)
                        tok = self.issue_token()
                        await websocket.send(json.dumps({
                            "type": "auth_result",
                            "ok": True,
                            "locked": False,
                            "token": tok,
                            "remote_url": self.remote_url,
                        }))
                        log.info("Client unlocked controls: %s", peer)
                    else:
                        fails += 1
                        self._global_auth_fails += 1
                        wait_until = (now + 15.0) if fails >= 5 else 0.0
                        if self._global_auth_fails >= 10:
                            self._global_auth_lock_until = now + 300.0
                            log.warning("SECURITY: Global 300s PIN lockout triggered by %s", peer)
                        elif self._global_auth_fails >= 5:
                            self._global_auth_lock_until = now + 30.0
                            log.warning("SECURITY: Global 30s PIN lockout triggered by %s", peer)
                        self._auth_failures[websocket] = (0 if fails >= 5 else fails, wait_until)
                        await websocket.send(json.dumps({
                            "type": "auth_result",
                            "ok": False,
                            "locked": True,
                            "error": "Incorrect 4-digit PIN",
                        }))
                    continue
                elif mtype == "lock":
                    self.authed_clients.discard(websocket)
                    self.trigger_stop()
                    await websocket.send(json.dumps({"type": "auth_status", "locked": True, "pin_required": require_pin}))
                    continue
                elif mtype == "stop":
                    # Allow STOP if unlocked OR if local station; remote unauthenticated guests cannot spam stop
                    if not require_pin or websocket in self.authed_clients:
                        self.trigger_stop()
                    continue

                if require_pin and websocket not in self.authed_clients:
                    await websocket.send(json.dumps({
                        "type": "auth_required",
                        "locked": True,
                        "error": "Enter 4-digit Control PIN to unlock",
                    }))
                    continue

                if mtype == "drive":
                    left_cmd = max(-255, min(255, int(msg.get("left", 0))))
                    right_cmd = max(-255, min(255, int(msg.get("right", 0))))
                    # Ignore idle (0,0) keepalives if onboard Auto-Explore is running
                    if self.auto_explore and left_cmd == 0 and right_cmd == 0:
                        continue
                    self.auto_explore = False
                    self.target_left = left_cmd
                    self.target_right = right_cmd
                    self.last_drive_msg_ts = time.time()
                    self._apply_safety_and_drive(self.lidar.get_latest_scan())
                elif mtype == "auto":
                    self.auto_explore = bool(msg.get("enabled", False))
                    self._auto_state = "FORWARD"
                    if not self.auto_explore:
                        self.trigger_stop()
                elif mtype == "zero_imu":
                    self.arduino.zero_imu()
                elif mtype == "safety":
                    self.safety_enabled = bool(msg.get("enabled", True))
                elif mtype == "lidar_config":
                    if "min_range_m" in msg:
                        self.lidar.min_range_m = max(0.15, min(1.0, float(msg["min_range_m"])))
                    if "angle_offset_deg" in msg:
                        self.lidar.angle_offset_rad = math.radians(float(msg["angle_offset_deg"]))
                elif mtype == "cam_config":
                    raw_cam = str(msg.get("url", "")).strip()
                    if is_safe_lan_cam_url(raw_cam) and hasattr(self, "cam_proxy") and self.cam_proxy is not None:
                        self.cam_proxy.set_url(raw_cam)
                elif mtype == "gsm_sms":
                    phone = str(msg.get("phone", self.gsm_phone)).strip()
                    text = str(msg.get("msg", "")).strip()
                    if phone and text:
                        self.arduino.send_sms(phone, text)
        except websockets.ConnectionClosed:
            pass
        finally:
            self.clients.discard(websocket)
            self.client_roles.pop(websocket, None)
            self.authed_clients.discard(websocket)
            self._auth_failures.pop(websocket, None)
            log.info("Base station disconnected: %s", peer)
            if not self.clients:
                self.trigger_stop()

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
                self.trigger_stop()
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

            if self.simulate:
                l_cmd, r_cmd = self.arduino.last_cmd
                self.arduino.enc_total_l += int(round((l_cmd / 255.0) * 80))
                self.arduino.enc_total_r += int(round((r_cmd / 255.0) * 80))

            gas_alert_now = bool(self.arduino.gas_raw is not None and self.arduino.gas_raw >= self.gas_threshold)
            if gas_alert_now and self.gsm_phone and (time.time() - self._last_gsm_alert_ts) > 60.0:
                self._last_gsm_alert_ts = time.time()
                pct_val = self.arduino.gas_pct if self.arduino.gas_pct is not None else 0.0
                self.arduino.send_sms(self.gsm_phone, f"AEGISTRACK GAS ALERT! Level {pct_val:.1f}% (ADC {self.arduino.gas_raw})")

            if self.clients:
                self._telemetry_tick += 1
                cam_p = getattr(self, "cam_proxy", None)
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
                    "stop_seq": self.stop_seq,
                    "pin_required": bool(self.control_pin),
                    "remote_url": self.remote_url,
                    "cam_available": bool(cam_p and cam_p.has_camera),
                    "min_front_m": round(front_dist, 3) if front_dist is not None else None,
                    "ultra_cm": self.arduino.ultra_cm,
                    "imu_yaw_deg": self.arduino.imu_yaw_deg,
                    "gas_raw": self.arduino.gas_raw,
                    "gas_pct": self.arduino.gas_pct,
                    "gas_alert": gas_alert_now,
                    "enc_l": self.arduino.enc_total_l,
                    "enc_r": self.arduino.enc_total_r,
                    "gps_lat": self.arduino.gps_lat,
                    "gps_lon": self.arduino.gps_lon,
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


class LanCameraProxy:
    """Streams local Pi 5 CSI (picamera2) / USB webcam first, or falls back to LAN IP Webcam (:8080/shot.jpg)."""

    def __init__(self, explicit_base: str = "") -> None:
        self.base_url = explicit_base.rstrip("/")
        self._lock = threading.Lock()
        self._last_scan_ts = 0.0
        self._scanning = False
        self._fail_count = 0
        self._cache_ts = 0.0
        self._cache_bytes = b""
        self._local_bytes = b""
        self._local_ts = 0.0
        self._local_kind = ""
        self._local_stop = False

    @property
    def has_camera(self) -> bool:
        return bool(self._local_kind and (time.time() - self._local_ts) < 5.0) or bool(self.base_url)

    def start_local_camera(self) -> None:
        threading.Thread(target=self._local_cam_loop, daemon=True).start()

    def _local_cam_loop(self) -> None:
        # 1. Try Raspberry Pi 5 / Pi CSI camera via picamera2 first
        try:
            import io
            from picamera2 import Picamera2  # type: ignore

            picam = Picamera2()
            picam.configure(picam.create_preview_configuration(main={"size": (640, 480), "format": "RGB888"}))
            picam.start()
            self._local_kind = "picamera2"
            log.info("Local Pi CSI Camera active via picamera2 (640x480).")
            try:
                import cv2  # type: ignore

                while not self._local_stop:
                    arr = picam.capture_array()
                    ok, buf = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
                    if ok:
                        self._local_bytes = buf.tobytes()
                        self._local_ts = time.time()
                    time.sleep(0.06)
            except ImportError:
                from PIL import Image  # type: ignore

                while not self._local_stop:
                    arr = picam.capture_array()
                    bio = io.BytesIO()
                    Image.fromarray(arr).save(bio, format="JPEG", quality=78)
                    self._local_bytes = bio.getvalue()
                    self._local_ts = time.time()
                    time.sleep(0.06)
            finally:
                picam.stop()
            return
        except Exception:
            pass

        # 2. Fallback to USB V4L2 Webcam (/dev/video0..3) via OpenCV
        try:
            import cv2  # type: ignore

            cap = None
            for idx in (0, 1, 2, 8):
                cand = cv2.VideoCapture(idx)
                if cand is not None and cand.isOpened():
                    ok, frame = cand.read()
                    if ok and frame is not None:
                        cap = cand
                        self._local_kind = f"usb:{idx}"
                        log.info("Local USB Webcam active on /dev/video%d.", idx)
                        break
                if cand is not None:
                    cand.release()
            if cap is not None:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                while not self._local_stop:
                    ok, frame = cap.read()
                    if ok and frame is not None:
                        enc_ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
                        if enc_ok:
                            self._local_bytes = buf.tobytes()
                            self._local_ts = time.time()
                    time.sleep(0.06)
                cap.release()
        except Exception:
            pass

    def set_url(self, url: str) -> None:
        if not is_safe_lan_cam_url(url):
            log.warning("SECURITY: Blocked unsafe camera URL: %s", url)
            return
        base = url.split("?")[0].rstrip("/")
        for suffix in ("/video", "/shot.jpg", "/videofeed"):
            if base.endswith(suffix):
                base = base[:-len(suffix)]
        with self._lock:
            self.base_url = base
            self._fail_count = 0
        log.info("LAN camera proxy target set to: %s", base)

    def _gateway_ip(self) -> Optional[str]:
        try:
            with open("/proc/net/route", "r", encoding="utf-8") as f:
                for line in f.readlines()[1:]:
                    cols = line.strip().split()
                    if len(cols) >= 3 and cols[1] == "00000000":
                        hx = int(cols[2], 16)
                        return ".".join(str((hx >> (8 * i)) & 0xFF) for i in range(4))
        except Exception:
            pass
        return None

    def _local_prefixes(self) -> list[str]:
        prefixes: list[str] = []
        for probe_dst in (("8.8.8.8", 80), ("10.255.255.255", 1)):
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.connect(probe_dst)
                ip = s.getsockname()[0]
                s.close()
                if ip and "." in ip and not ip.startswith("127."):
                    p = ".".join(ip.split(".")[:3]) + "."
                    if p not in prefixes:
                        prefixes.append(p)
            except Exception:
                pass
        try:
            for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                ip = info[4][0]
                if ip and "." in ip and not ip.startswith("127."):
                    p = ".".join(ip.split(".")[:3]) + "."
                    if p not in prefixes:
                        prefixes.append(p)
        except Exception:
            pass
        return prefixes

    def _probe_ip(self, ip: str) -> str:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(0.18)
        try:
            if s.connect_ex((ip, 8080)) != 0:
                return ""
        finally:
            s.close()
        try:
            r = urllib.request.urlopen(f"http://{ip}:8080/shot.jpg", timeout=0.6)
            if r.status == 200 and "image" in (r.headers.get("Content-Type") or "").lower():
                return f"http://{ip}:8080"
        except Exception:
            pass
        return ""

    def quick_discover(self) -> str:
        """Check only high-probability hosts (gateway, .215, .12) with zero ARP flood."""
        candidates: list[str] = []
        gw = self._gateway_ip()
        if gw:
            candidates.append(gw)
        for p in self._local_prefixes():
            for pri in (215, 12, 100, 101, 2):
                ip = f"{p}{pri}"
                if ip not in candidates:
                    candidates.append(ip)
        for ip in candidates:
            found = self._probe_ip(ip)
            if found:
                with self._lock:
                    self.base_url = found
                    self._fail_count = 0
                log.info("Auto-discovered LAN camera for remote proxy: %s", found)
                return found
        return ""

    def discover(self) -> str:
        with self._lock:
            now = time.time()
            if self._scanning or (now - self._last_scan_ts < 15.0 and not self.base_url):
                return self.base_url
            self._scanning = True
            self._last_scan_ts = now
        try:
            fast = self.quick_discover()
            if fast:
                return fast
            candidates: list[str] = []
            for p in self._local_prefixes():
                for h in range(1, 255):
                    ip = f"{p}{h}"
                    if ip not in candidates:
                        candidates.append(ip)

            with concurrent.futures.ThreadPoolExecutor(max_workers=8) as ex:
                for found in ex.map(self._probe_ip, candidates):
                    if found:
                        with self._lock:
                            self.base_url = found
                            self._fail_count = 0
                        log.info("Auto-discovered LAN camera for remote proxy: %s", found)
                        return found
        finally:
            with self._lock:
                self._scanning = False
        return ""

    def fetch_shot(self) -> Optional[bytes]:
        now = time.time()
        if self._local_bytes and (now - self._local_ts) < 2.0:
            return self._local_bytes
        if self._cache_bytes and (now - self._cache_ts) < 0.08:
            return self._cache_bytes
        if not self.base_url:
            self.discover()
        if not self.base_url:
            return None
        try:
            r = urllib.request.urlopen(f"{self.base_url}/shot.jpg", timeout=1.2)
            data = r.read()
            if r.status == 200 and data:
                self._cache_bytes = data
                self._cache_ts = time.time()
                self._fail_count = 0
                return data
        except Exception:
            self._fail_count += 1
            if self._fail_count >= 3:
                self.base_url = ""
                threading.Thread(target=self.discover, daemon=True).start()
        return self._cache_bytes if (now - self._cache_ts) < 1.5 and self._cache_bytes else None


class RemoteTunnelManager:
    """Starts Cloudflare Quick Tunnel (cloudflared) and publishes live URL to discovery topic."""

    _URL_RE = re.compile(r"https://[a-zA-Z0-9-]+\.trycloudflare\.com")

    def __init__(self, target_port: int, discovery_topic: str, agent: RoverAgent) -> None:
        self.target_port = target_port
        self.discovery_topic = (discovery_topic or "").strip()
        self.agent = agent
        self.proc: Optional[asyncio.subprocess.Process] = None
        self._published_url = ""
        self._last_pub_ts = 0.0
        self.bin_path = shutil.which("cloudflared") or (
            "/usr/local/bin/cloudflared" if os.path.exists("/usr/local/bin/cloudflared") else None
        )

    def _publish_sync(self, url: str) -> bool:
        if not url or not self.discovery_topic:
            return False
        try:
            with open("/tmp/rover_remote_url.txt", "w", encoding="utf-8") as f:
                f.write(url + "\n")
        except Exception:
            pass
        # Check Cloudflare DoH before publishing so clients do not cache premature NXDOMAIN
        host = url.replace("https://", "").replace("http://", "").split("/")[0]
        time.sleep(4.0)
        for _ in range(5):
            try:
                doh = urllib.request.Request(
                    f"https://cloudflare-dns.com/dns-query?name={host}&type=A",
                    headers={"Accept": "application/dns-json", "User-Agent": "InspectionRoverPi/1.0"},
                )
                with urllib.request.urlopen(doh, timeout=4) as r:
                    info = json.loads(r.read().decode("utf-8", "ignore"))
                    if info.get("Answer"):
                        break
            except Exception:
                pass
            time.sleep(2.0)

        payload = json.dumps({"url": url, "ts": time.time(), "host": "roverpi"}).encode("utf-8")
        req = urllib.request.Request(
            f"https://ntfy.sh/{self.discovery_topic}",
            data=payload,
            method="POST",
            headers={
                "Title": "Inspection Rover Remote URL",
                "Tags": "robot",
                "User-Agent": "InspectionRoverPi/1.0",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=8) as resp:
                if 200 <= resp.status < 300:
                    self._published_url = url
                    self._last_pub_ts = time.time()
                    log.info("Published remote URL (%s) -> HTTP %d", url, resp.status)
                    return True
        except Exception as exc:
            log.warning("Remote URL publish retry pending (%s): %s", url, exc)
        return False

    async def run(self, stop_event: asyncio.Event) -> None:
        if not self.bin_path:
            log.info("cloudflared not installed; remote anywhere tunnel disabled. Run setup_remote_tunnel.sh to enable.")
            return
        while not stop_event.is_set():
            try:
                log.info("Starting Cloudflare Remote Tunnel -> http://127.0.0.1:%d", self.target_port)
                self.proc = await asyncio.create_subprocess_exec(
                    self.bin_path,
                    "tunnel",
                    "--no-autoupdate",
                    "--url",
                    f"http://127.0.0.1:{self.target_port}",
                    stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.STDOUT,
                )
                assert self.proc.stdout is not None
                pub_task: Optional[asyncio.Task[Any]] = None
                while not stop_event.is_set():
                    try:
                        line_b = await asyncio.wait_for(self.proc.stdout.readline(), timeout=10.0)
                    except asyncio.TimeoutError:
                        u = self.agent.remote_url
                        need_pub = bool(u) and (
                            self._published_url != u or (time.time() - self._last_pub_ts) > 600.0
                        )
                        if need_pub and (pub_task is None or pub_task.done()):
                            pub_task = asyncio.create_task(asyncio.to_thread(self._publish_sync, u))
                        continue
                    if not line_b:
                        break
                    line = line_b.decode("utf-8", errors="ignore").strip()
                    m = self._URL_RE.search(line)
                    if m:
                        url = m.group(0)
                        if url != self.agent.remote_url:
                            self.agent.remote_url = url
                            self._published_url = ""
                            log.info("REMOTE ACCESS READY FROM ANYWHERE: %s", url)
                            pub_task = asyncio.create_task(asyncio.to_thread(self._publish_sync, url))
            except Exception as exc:
                log.warning("Remote tunnel error (%s); retrying in 12s...", exc)
            finally:
                await self.stop()
            if not stop_event.is_set():
                await asyncio.sleep(12.0)

    async def stop(self) -> None:
        if self.proc and self.proc.returncode is None:
            try:
                self.proc.terminate()
                await asyncio.wait_for(self.proc.wait(), timeout=3.0)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
        self.proc = None


_STATIC_MIME = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".webmanifest": "application/manifest+json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".json": "application/json; charset=utf-8",
}


_STATIC_ALLOWLIST = {
    "/": "index.html",
    "/index.html": "index.html",
    "/face": "face.html",
    "/face.html": "face.html",
    "/manifest.webmanifest": "manifest.webmanifest",
    "/icon.svg": "icon.svg",
    "/sw.js": "sw.js",
}


def _extract_token(req_path: str, headers: Any) -> str:
    q = urllib.parse.urlparse(req_path).query
    if q:
        params = urllib.parse.parse_qs(q)
        tok = (params.get("token") or [""])[0].strip()
        if tok:
            return tok
    auth_hdr = str(headers.get("Authorization", "") if hasattr(headers, "get") else "")
    if auth_hdr.lower().startswith("bearer "):
        return auth_hdr[7:].strip()
    return str(headers.get("X-Rover-Token", "") if hasattr(headers, "get") else "").strip()


async def build_http_response(
    agent: RoverAgent, cam_proxy: LanCameraProxy, app_dir: str, req_path: str, headers: Any = None
) -> Tuple[int, Dict[str, str], bytes]:
    clean_path = req_path.split("?", 1)[0] or "/"
    hdrs = headers if headers is not None else {}
    origin = str(hdrs.get("Origin", "") if hasattr(hdrs, "get") else "")
    host_hdr = str(hdrs.get("Host", "") if hasattr(hdrs, "get") else "")
    base_headers: Dict[str, str] = {
        "Cache-Control": "no-store",
        **SECURITY_HEADERS,
    }
    if origin and is_allowed_origin(origin, host_hdr):
        base_headers["Access-Control-Allow-Origin"] = origin
        base_headers["Vary"] = "Origin"

    tok = _extract_token(req_path, hdrs)
    authed = agent.verify_token(tok)

    if clean_path == "/api/stop":
        if agent.control_pin and not authed:
            return 401, {**base_headers, "Content-Type": "application/json; charset=utf-8"}, b'{"ok":false,"error":"Unauthorized"}'
        agent.trigger_stop()
        body = json.dumps({"ok": True, "stop_seq": agent.stop_seq}).encode("utf-8")
        return 200, {**base_headers, "Content-Type": "application/json; charset=utf-8"}, body

    if clean_path == "/api/info":
        payload: Dict[str, Any] = {
            "ok": True,
            "pin_required": bool(agent.control_pin),
            "locked": not authed,
            "arduino_connected": agent.arduino.connected,
            "lora_connected": agent.lora.connected,
        }
        if authed:
            payload["remote_url"] = agent.remote_url
            payload["cam_available"] = bool(cam_proxy.has_camera)
        body = json.dumps(payload).encode("utf-8")
        return 200, {**base_headers, "Content-Type": "application/json; charset=utf-8"}, body

    if clean_path == "/cam/shot.jpg":
        if agent.control_pin and not authed:
            return 401, {**base_headers, "Content-Type": "text/plain"}, b"Unauthorized: enter PIN"
        shot = await asyncio.to_thread(cam_proxy.fetch_shot)
        if not shot:
            return 503, {**base_headers, "Content-Type": "text/plain"}, b"Camera offline"
        return 200, {**base_headers, "Content-Type": "image/jpeg"}, shot

    allowed_file = _STATIC_ALLOWLIST.get(clean_path)
    if not allowed_file:
        return 404, {**base_headers, "Content-Type": "text/plain"}, b"Not found"
    fpath = os.path.join(app_dir, allowed_file)
    if not os.path.isfile(fpath):
        return 404, {**base_headers, "Content-Type": "text/plain"}, b"Not found"
    ext = os.path.splitext(fpath)[1].lower()
    ctype = _STATIC_MIME.get(ext, "application/octet-stream")
    with open(fpath, "rb") as f:
        return 200, {**base_headers, "Content-Type": ctype}, f.read()


def make_ws_http_handler(agent: RoverAgent, cam_proxy: LanCameraProxy, app_dir: str):
    """Adapter supporting both websockets>=13 (connection, request) and websockets<=12 (path, headers)."""

    async def _process_request(arg1: Any, arg2: Any = None) -> Any:
        is_legacy = isinstance(arg1, str)
        raw_path = arg1 if is_legacy else getattr(arg2, "path", "/")
        headers = arg2 if is_legacy else getattr(arg2, "headers", {})
        origin = str(headers.get("Origin", "") if hasattr(headers, "get") else "")
        host_hdr = str(headers.get("Host", "") if hasattr(headers, "get") else "")

        if str(headers.get("Upgrade", "")).lower() == "websocket":
            if origin and not is_allowed_origin(origin, host_hdr):
                log.warning("SECURITY: Rejected untrusted WebSocket Origin: %s", origin)
                if is_legacy:
                    return (HTTPStatus.FORBIDDEN, [("Content-Type", "text/plain")], b"Forbidden Origin")
                from websockets.datastructures import Headers
                from websockets.http11 import Response
                return Response(403, "Forbidden", Headers([("Content-Type", "text/plain")]), b"Forbidden Origin")
            return None

        status, resp_headers, body = await build_http_response(agent, cam_proxy, app_dir, raw_path, headers=headers)
        if is_legacy:
            return (HTTPStatus(status), list(resp_headers.items()), body)
        from websockets.datastructures import Headers
        from websockets.http11 import Response
        return Response(status, HTTPStatus(status).phrase, Headers(list(resp_headers.items())), body)

    return _process_request


class _MobileAppHandler(SimpleHTTPRequestHandler):
    agent_ref: Optional[RoverAgent] = None
    cam_proxy_ref: Optional[LanCameraProxy] = None
    extensions_map = {
        **SimpleHTTPRequestHandler.extensions_map,
        ".webmanifest": "application/manifest+json",
        ".svg": "image/svg+xml",
    }

    def do_GET(self) -> None:
        clean = self.path.split("?", 1)[0] or "/"
        tok = _extract_token(self.path, self.headers)
        authed = self.agent_ref.verify_token(tok) if self.agent_ref is not None else False
        if clean == "/api/stop" and self.agent_ref is not None:
            if self.agent_ref.control_pin and not authed:
                self.send_response(401)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.end_headers()
                self.wfile.write(b'{"ok":false,"error":"Unauthorized"}')
                return
            self.agent_ref.trigger_stop()
            body = json.dumps({"ok": True, "stop_seq": self.agent_ref.stop_seq}).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.end_headers()
            self.wfile.write(body)
            return
        if clean == "/api/info" and self.agent_ref is not None:
            payload: Dict[str, Any] = {
                "ok": True,
                "pin_required": bool(self.agent_ref.control_pin),
                "locked": not authed,
                "arduino_connected": self.agent_ref.arduino.connected,
                "lora_connected": self.agent_ref.lora.connected,
            }
            if authed:
                payload["remote_url"] = self.agent_ref.remote_url
                payload["cam_available"] = bool(self.cam_proxy_ref and self.cam_proxy_ref.has_camera)
            body = json.dumps(payload).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.end_headers()
            self.wfile.write(body)
            return
        if clean == "/cam/shot.jpg" and self.cam_proxy_ref is not None:
            if self.agent_ref is not None and self.agent_ref.control_pin and not authed:
                self.send_response(401)
                self.end_headers()
                self.wfile.write(b"Unauthorized")
                return
            shot = self.cam_proxy_ref.fetch_shot()
            if not shot:
                self.send_response(503)
                self.end_headers()
                self.wfile.write(b"Camera offline")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.end_headers()
            self.wfile.write(shot)
            return
        if clean not in _STATIC_ALLOWLIST:
            self.send_response(404)
            self.end_headers()
            self.wfile.write(b"Not found")
            return
        super().do_GET()

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        for k, v in SECURITY_HEADERS.items():
            self.send_header(k, v)
        origin = str(self.headers.get("Origin", ""))
        host_hdr = str(self.headers.get("Host", ""))
        if origin and is_allowed_origin(origin, host_hdr):
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Vary", "Origin")
        super().end_headers()

    def log_message(self, format: str, *args: Any) -> None:
        return


def start_mobile_app_server(
    http_port: int, agent: Optional[RoverAgent] = None, cam_proxy: Optional[LanCameraProxy] = None
) -> Optional[ThreadingHTTPServer]:
    if http_port <= 0:
        return None
    app_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mobile_app")
    if not os.path.isdir(app_dir):
        log.warning("Mobile app folder missing (%s); direct phone UI disabled.", app_dir)
        return None
    _MobileAppHandler.agent_ref = agent
    _MobileAppHandler.cam_proxy_ref = cam_proxy
    handler = functools.partial(_MobileAppHandler, directory=app_dir)
    srv = ThreadingHTTPServer(("0.0.0.0", http_port), handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    log.info("Minimalist Mobile Joystick App ready at http://0.0.0.0:%d", http_port)
    return srv


async def main_async(args: argparse.Namespace) -> None:
    app_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mobile_app")
    cam_proxy = LanCameraProxy()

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
        gas_threshold=args.gas_threshold,
        gsm_phone=args.gsm_phone,
        arduino_port_override=args.arduino_port,
        lidar_port_override=args.lidar_port,
        lora_port_override=args.lora_port,
        simulate=args.simulate,
        control_pin=args.pin,
    )
    agent.cam_proxy = cam_proxy  # type: ignore[attr-defined]
    if not args.simulate:
        cam_proxy.start_local_camera()
        threading.Thread(target=cam_proxy.quick_discover, daemon=True).start()
    http_srv = start_mobile_app_server(args.http_port, agent=agent, cam_proxy=cam_proxy)

    stop_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stop_event.set)
        except NotImplementedError:
            pass

    tunnel_mgr = (
        RemoteTunnelManager(args.port, args.discovery_topic, agent)
        if args.remote_tunnel
        else None
    )

    log.info(
        "Starting Unified WebSocket+HTTP server on port %d (PIN lock: %s)",
        args.port,
        "ENABLED" if agent.control_pin else "DISABLED",
    )
    async with websockets.serve(
        agent.ws_handler,
        "0.0.0.0",
        args.port,
        process_request=make_ws_http_handler(agent, cam_proxy, app_dir),
        max_size=65536,
        compression=None,
        ping_interval=15,
        ping_timeout=15,
    ):
        telemetry_task = asyncio.create_task(agent.telemetry_loop())
        tunnel_task = asyncio.create_task(tunnel_mgr.run(stop_event)) if tunnel_mgr else None
        stop_task = asyncio.create_task(stop_event.wait())
        wait_set = {telemetry_task, stop_task}
        try:
            await asyncio.wait(wait_set, return_when=asyncio.FIRST_COMPLETED)
        finally:
            stop_event.set()
            telemetry_task.cancel()
            if tunnel_task:
                tunnel_task.cancel()
            if tunnel_mgr:
                await tunnel_mgr.stop()
            stop_task.cancel()
            if http_srv:
                http_srv.shutdown()
                http_srv.server_close()
            lidar.stop()
            lora.close()
            arduino.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Raspberry Pi 3 Rover Edge Agent")
    parser.add_argument("--port", type=int, default=8765, help="Unified WebSocket + HTTP tunnel port")
    parser.add_argument("--http-port", type=int, default=8088, help="Direct Mobile Joystick App HTTP port (0 to disable)")
    parser.add_argument("--pin", type=str, default=CONTROL_PIN_DEFAULT, help="4-digit Control PIN (empty string disables)")
    parser.add_argument(
        "--remote-tunnel",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Auto-start Cloudflare Quick Tunnel when cloudflared is installed",
    )
    parser.add_argument(
        "--discovery-topic",
        type=str,
        default=DISCOVERY_TOPIC_DEFAULT,
        help="Public ntfy discovery topic for auto-finding the live remote tunnel URL",
    )
    parser.add_argument("--arduino-port", type=str, default=None, help="Arduino Mega serial port")
    parser.add_argument("--lidar-port", type=str, default=None, help="YDLIDAR G2 serial port")
    parser.add_argument("--lora-port", type=str, default=None, help="Heltec ESP32 LoRa OLED USB serial port")
    parser.add_argument("--safety-stop", type=float, default=0.42, help="Front LiDAR safety stop (meters)")
    parser.add_argument("--ultra-stop-cm", type=float, default=30.0, help="Front HC-SR04 safety stop (cm)")
    parser.add_argument("--gas-threshold", type=int, default=420, help="MQ-2 ADC threshold (0..1023) for gas alert")
    parser.add_argument("--gsm-phone", type=str, default="", help="Optional emergency phone for GSM SMS gas alerts")
    parser.add_argument("--min-range", type=float, default=0.14, help="Ignore LiDAR hits closer than this (meters)")
    parser.add_argument("--lidar-offset-deg", type=float, default=180.0, help="Rotate LiDAR 0-deg heading offset")
    parser.add_argument("--simulate", action="store_true", help="Run with simulated LiDAR/Arduino")
    return parser.parse_args()


if __name__ == "__main__":
    try:
        asyncio.run(main_async(parse_args()))
    except KeyboardInterrupt:
        log.info("Rover agent stopped by user.")
