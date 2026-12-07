"""
Optional USB Serial Bridge for the Laptop-Side Heltec ESP32 LoRa OLED Base Gateway.
Receives long-range backup telemetry (`LORA,<rssi>,<snr>,STAT,...`) and sends `TX,CMD,STOP`.
"""

from __future__ import annotations

import logging
import time
from typing import Optional

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover - optional fallback if pyserial missing
    serial = None  # type: ignore

log = logging.getLogger("lora_gateway")


class LoRaBaseGateway:
    """Non-blocking USB bridge to Heltec Base Gateway ESP32."""

    def __init__(self, port: Optional[str] = None, baudrate: int = 115200) -> None:
        self._explicit_port = port
        self.port = port
        self.baudrate = baudrate
        self._ser = None
        self.connected = False
        self._rx_buf = ""
        self._last_probe_ts = 0.0

        self.rssi_dbm: Optional[float] = None
        self.snr_db: Optional[float] = None
        self.last_rx_ts: float = 0.0
        self.front_m: Optional[float] = None
        self.ultra_cm: Optional[float] = None
        self.yaw_deg: Optional[float] = None
        self.safety_stop: bool = False

    def _auto_find_port(self) -> Optional[str]:
        if serial is None:
            return None
        for p in serial.tools.list_ports.comports():
            desc = (p.description or "").lower()
            manu = (p.manufacturer or "").lower()
            if p.vid in (0x10C4, 0x303A) or "cp210" in desc or "espressif" in manu or "heltec" in desc or "ch910" in desc:
                return p.device
        return None

    def connect(self) -> bool:
        if serial is None:
            return False
        target = self.port or self._auto_find_port()
        if not target:
            return False
        try:
            self._ser = serial.Serial(target, self.baudrate, timeout=0.05)
            self._ser.reset_input_buffer()
            self._rx_buf = ""
            self.port = target
            self.connected = True
            log.info("Heltec Base LoRa Gateway connected on %s", target)
            return True
        except Exception as exc:
            log.debug("Heltec Base LoRa connect skipped on %s: %s", target, exc)
            self.connected = False
            self._ser = None
            return False

    def _parse_line(self, line: str) -> None:
        if not line.startswith("LORA,"):
            return
        parts = line.split(",")
        if len(parts) < 10 or parts[3] != "STAT":
            return
        try:
            self.rssi_dbm = round(float(parts[1]), 1)
            self.snr_db = round(float(parts[2]), 1)
            f = float(parts[4])
            u = float(parts[5])
            self.front_m = round(f, 2) if f > 0 else None
            self.ultra_cm = round(u, 1) if u > 0 else None
            self.yaw_deg = None if parts[6] == "NA" else round(float(parts[6]), 1)
            self.safety_stop = parts[7] == "1"
            self.last_rx_ts = time.time()
        except ValueError:
            pass

    def poll(self) -> None:
        if serial is None:
            return
        now = time.time()
        if not self.connected:
            if now - self._last_probe_ts >= 4.0:
                self._last_probe_ts = now
                if not self._explicit_port:
                    self.port = None
                self.connect()
            return
        if not self._ser:
            self.connected = False
            return
        try:
            waiting = self._ser.in_waiting
            if waiting <= 0:
                return
            self._rx_buf += self._ser.read(waiting).decode("ascii", errors="ignore")
            while "\n" in self._rx_buf:
                line, self._rx_buf = self._rx_buf.split("\n", 1)
                self._parse_line(line.strip())
        except Exception:
            self.connected = False
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def send_estop(self) -> bool:
        if not self.connected or not self._ser:
            return False
        try:
            self._ser.write(b"TX,CMD,STOP\n")
            return True
        except Exception:
            return False

    def close(self) -> None:
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        self.connected = False
