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
import json
import logging
import math
import os
import signal
import time
from typing import Any, Optional, Set, Tuple

import serial
import serial.tools.list_ports
import websockets

from ydlidar_reader import LidarScan, YDLidarG2Reader, min_front_distance

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(levelname)s: %(message)s")
log = logging.getLogger("rover_agent")


def detect_ports() -> Tuple[Optional[str], Optional[str]]:
    """
    Auto-detect Arduino Mega and YDLIDAR G2 serial ports on Linux.
    - YDLIDAR G2 uses Silicon Labs CP2102 (VID 0x10C4).
    - Arduino Mega uses Atmega16U2 (VID 0x2341 / 0x2A03) or CH340 (VID 0x1A86).
    """
    arduino_port: Optional[str] = None
    lidar_port: Optional[str] = None

    for port in serial.tools.list_ports.comports():
        vid = port.vid
        dev = port.device
        desc = (port.description or "").lower()
        if vid == 0x10C4 or "cp210" in desc:
            lidar_port = dev
        elif vid in (0x2341, 0x2A03, 0x1A86) or "arduino" in desc or "ttyacm" in dev.lower():
            arduino_port = dev

    return arduino_port, lidar_port


class ArduinoBridge:
    """Thread-safe serial bridge to the Arduino Mega motor driver."""

    def __init__(self, port: Optional[str], baudrate: int = 115200, simulate: bool = False) -> None:
        self.port = port
        self.baudrate = baudrate
        self.simulate = simulate
        self._ser: Optional[serial.Serial] = None
        self.last_cmd: Tuple[int, int] = (0, 0)
        self.connected = False

    def connect(self) -> bool:
        if self.simulate:
            self.connected = True
            log.info("ArduinoBridge running in SIMULATE mode.")
            return True
        if not self.port:
            log.warning("Arduino serial port not found; motor commands disabled.")
            return False
        try:
            self._ser = serial.Serial(self.port, self.baudrate, timeout=0.2)
            time.sleep(2.0)  # Arduino Mega resets on serial open
            self._ser.reset_input_buffer()
            self._ser.write(b"P\n")
            reply = self._ser.readline().decode(errors="ignore").strip()
            self.connected = True
            log.info("Connected to Arduino Mega on %s (reply=%s)", self.port, reply or "none")
            return True
        except Exception as exc:
            log.error("Failed to connect to Arduino on %s: %s", self.port, exc)
            self.connected = False
            return False

    def send_motors(self, left: int, right: int) -> None:
        left = max(-255, min(255, int(left)))
        right = max(-255, min(255, int(right)))
        self.last_cmd = (left, right)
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
        if self.simulate or not self._ser:
            return
        try:
            self._ser.write(b"S\n")
        except Exception:
            pass

    def close(self) -> None:
        self.stop()
        if self._ser:
            self._ser.close()
            self._ser = None


class RoverAgent:
    def __init__(
        self,
        arduino: ArduinoBridge,
        lidar: YDLidarG2Reader,
        safety_stop_m: float = 0.35,
        arduino_port_override: Optional[str] = None,
        lidar_port_override: Optional[str] = None,
        simulate: bool = False,
    ) -> None:
        self.arduino = arduino
        self.lidar = lidar
        self.safety_stop_m = safety_stop_m
        self.arduino_port_override = arduino_port_override
        self.lidar_port_override = lidar_port_override
        self.simulate = simulate
        self.clients: Set[Any] = set()
        self.target_left = 0
        self.target_right = 0
        self.last_drive_msg_ts = 0.0
        self.safety_enabled = True
        self.safety_triggered = False
        self._hotplug_in_progress = False
        self._last_hotplug_ts = 0.0

    def _apply_safety_and_drive(self, scan: Optional[LidarScan]) -> None:
        now = time.time()
        # Deadman timeout: if laptop stops sending commands for >1.5s, stop motors
        if now - self.last_drive_msg_ts > 1.5 and (self.target_left != 0 or self.target_right != 0):
            self.target_left = 0
            self.target_right = 0

        left, right = self.target_left, self.target_right
        front_dist = min_front_distance(scan, min_valid_m=self.lidar.min_range_m)

        # Block any forward/curve-forward motion if safety brake enabled and obstacle < safety_stop_m
        moving_forward = (left + right) > 20 and min(left, right) >= 0
        if (
            self.safety_enabled
            and front_dist is not None
            and front_dist < self.safety_stop_m
            and moving_forward
        ):
            left, right = 0, 0
            self.safety_triggered = True
        else:
            self.safety_triggered = False

        self.arduino.send_motors(left, right)

    async def ws_handler(self, websocket: Any) -> None:
        peer = websocket.remote_address
        log.info("Base station connected: %s", peer)
        self.clients.add(websocket)
        try:
            async for raw in websocket:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    continue

                mtype = msg.get("type")
                if mtype == "drive":
                    self.target_left = int(msg.get("left", 0))
                    self.target_right = int(msg.get("right", 0))
                    self.last_drive_msg_ts = time.time()
                elif mtype == "stop":
                    self.target_left = 0
                    self.target_right = 0
                    self.arduino.stop()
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
            log.info("Base station disconnected: %s", peer)
            if not self.clients:
                self.target_left = 0
                self.target_right = 0
                self.arduino.stop()

    async def _check_hotplug(self) -> None:
        if self.simulate or self._hotplug_in_progress:
            return
        now = time.time()
        if now - self._last_hotplug_ts < 3.0:
            return
        if self.arduino.connected and self.lidar.is_running:
            return

        self._last_hotplug_ts = now
        self._hotplug_in_progress = True
        try:
            auto_arduino, auto_lidar = detect_ports()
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
        finally:
            self._hotplug_in_progress = False

    async def telemetry_loop(self) -> None:
        while True:
            if not (self.arduino.connected and self.lidar.is_running):
                asyncio.create_task(self._check_hotplug())

            scan = self.lidar.get_latest_scan()
            self._apply_safety_and_drive(scan)

            if self.clients:
                front_dist = min_front_distance(scan, min_valid_m=self.lidar.min_range_m)
                payload = {
                    "type": "telemetry",
                    "ts": time.time(),
                    "arduino_connected": self.arduino.connected,
                    "motors": list(self.arduino.last_cmd),
                    "safety_enabled": self.safety_enabled,
                    "safety_stop": self.safety_triggered,
                    "min_front_m": round(front_dist, 3) if front_dist is not None else None,
                    "scan": {
                        "angles": scan.angles if scan else [],
                        "ranges": scan.ranges if scan else [],
                    },
                }
                data = json.dumps(payload)
                stale = []
                for ws in list(self.clients):
                    try:
                        await ws.send(data)
                    except Exception:
                        stale.append(ws)
                for ws in stale:
                    self.clients.discard(ws)

            await asyncio.sleep(0.1)


async def main_async(args: argparse.Namespace) -> None:
    # Wait briefly on cold boot so USB-serial devices finish enumerating
    auto_arduino, auto_lidar = None, None
    if not args.simulate:
        for _ in range(8):
            auto_arduino, auto_lidar = detect_ports()
            if (args.arduino_port or auto_arduino) and (args.lidar_port or auto_lidar):
                break
            await asyncio.sleep(1.0)

    arduino_port = args.arduino_port or auto_arduino
    lidar_port = args.lidar_port or auto_lidar or "/dev/ttyUSB0"

    log.info("Detected ports -> Arduino: %s | YDLIDAR G2: %s", arduino_port, lidar_port)

    arduino = ArduinoBridge(port=arduino_port, simulate=args.simulate)
    arduino.connect()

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
        safety_stop_m=args.safety_stop,
        arduino_port_override=args.arduino_port,
        lidar_port_override=args.lidar_port,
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
    async with websockets.serve(agent.ws_handler, "0.0.0.0", args.port, max_size=2**22):
        telemetry_task = asyncio.create_task(agent.telemetry_loop())
        stop_task = asyncio.create_task(stop_event.wait())
        try:
            await asyncio.wait({telemetry_task, stop_task}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            telemetry_task.cancel()
            stop_task.cancel()
            lidar.stop()
            arduino.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Raspberry Pi 3 Rover Edge Agent")
    parser.add_argument("--port", type=int, default=8765, help="WebSocket server port")
    parser.add_argument("--arduino-port", type=str, default=None, help="Arduino Mega serial port")
    parser.add_argument("--lidar-port", type=str, default=None, help="YDLIDAR G2 serial port")
    parser.add_argument("--safety-stop", type=float, default=0.42, help="Front safety stop (meters)")
    parser.add_argument("--min-range", type=float, default=0.14, help="Ignore LiDAR hits closer than this (meters)")
    parser.add_argument("--lidar-offset-deg", type=float, default=180.0, help="Rotate LiDAR 0-deg heading offset")
    parser.add_argument("--simulate", action="store_true", help="Run with simulated LiDAR/Arduino")
    return parser.parse_args()


if __name__ == "__main__":
    try:
        asyncio.run(main_async(parse_args()))
    except KeyboardInterrupt:
        log.info("Rover agent stopped by user.")
