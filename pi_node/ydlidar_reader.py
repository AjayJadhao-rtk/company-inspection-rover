"""
YDLIDAR G2 Reader wrapper using the official YDLidar-SDK Python bindings.
Provides a thread-safe background scan reader and an optional simulation mode.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple


@dataclass
class LidarScan:
    timestamp: float
    angles: List[float]  # radians, [-pi, pi]
    ranges: List[float]  # meters


class YDLidarG2Reader:
    """Reads 360-degree 2D scans from a YDLIDAR G2 in a background thread."""

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baudrate: int = 230400,
        scan_frequency: float = 10.0,
        min_range_m: float = 0.30,
        angle_offset_deg: float = 0.0,
        simulate: bool = False,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.scan_frequency = scan_frequency
        self.min_range_m = min_range_m
        self.angle_offset_rad = math.radians(angle_offset_deg)
        self.simulate = simulate

        self._lock = threading.Lock()
        self._latest_scan: Optional[LidarScan] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._laser = None
        self._ydlidar = None
        self._sim_phase = 0.0

    @property
    def is_running(self) -> bool:
        return self._running

    def start(self) -> bool:
        if self._running:
            return True

        if not self.simulate:
            try:
                import ydlidar  # type: ignore
            except ImportError as exc:
                raise RuntimeError(
                    "ydlidar Python module not found. Run setup_pi.sh to install YDLidar-SDK."
                ) from exc

            self._ydlidar = ydlidar
            ydlidar.os_init()
            laser = ydlidar.CYdLidar()
            laser.setlidaropt(ydlidar.LidarPropSerialPort, self.port)
            laser.setlidaropt(ydlidar.LidarPropSerialBaudrate, self.baudrate)
            laser.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE)
            laser.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
            laser.setlidaropt(ydlidar.LidarPropScanFrequency, self.scan_frequency)
            laser.setlidaropt(ydlidar.LidarPropSampleRate, 5)
            laser.setlidaropt(ydlidar.LidarPropSingleChannel, False)
            laser.setlidaropt(ydlidar.LidarPropMaxAngle, 180.0)
            laser.setlidaropt(ydlidar.LidarPropMinAngle, -180.0)
            laser.setlidaropt(ydlidar.LidarPropMaxRange, 16.0)
            laser.setlidaropt(ydlidar.LidarPropMinRange, 0.28)
            laser.setlidaropt(ydlidar.LidarPropIntenstiy, False)
            laser.setlidaropt(ydlidar.LidarPropAutoReconnect, True)

            if not laser.initialize():
                return False
            if not laser.turnOn():
                laser.disconnecting()
                return False
            self._laser = laser

        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return True

    def _loop(self) -> None:
        if self.simulate:
            while self._running:
                self._sim_phase += 0.05
                angles: List[float] = []
                ranges: List[float] = []
                for deg in range(0, 360, 2):
                    rad = math.radians(deg - 180)
                    # Simulated rectangular room (~6m x 4m) with a machine obstacle
                    dx = 3.0 / max(abs(math.cos(rad)), 1e-3)
                    dy = 2.0 / max(abs(math.sin(rad)), 1e-3)
                    dist = min(dx, dy)
                    if 0.25 < rad < 0.75:
                        dist = min(dist, 1.4 + 0.05 * math.sin(self._sim_phase))
                    angles.append(round(rad, 4))
                    ranges.append(round(dist, 3))
                with self._lock:
                    self._latest_scan = LidarScan(time.time(), angles, ranges)
                time.sleep(0.1)
            return

        assert self._ydlidar is not None and self._laser is not None
        scan = self._ydlidar.LaserScan()
        while self._running and self._ydlidar.os_isOk():
            if self._laser.doProcessSimple(scan):
                angles = []
                ranges = []
                for pt in scan.points:
                    if self.min_range_m <= pt.range <= 16.0:
                        ang = math.atan2(
                            math.sin(float(pt.angle) + self.angle_offset_rad),
                            math.cos(float(pt.angle) + self.angle_offset_rad),
                        )
                        angles.append(round(ang, 4))
                        ranges.append(round(float(pt.range), 3))
                if angles:
                    with self._lock:
                        self._latest_scan = LidarScan(time.time(), angles, ranges)
            else:
                time.sleep(0.01)

    def get_latest_scan(self) -> Optional[LidarScan]:
        with self._lock:
            return self._latest_scan

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._laser is not None:
            try:
                self._laser.turnOff()
                self._laser.disconnecting()
            except Exception:
                pass
            self._laser = None


def min_front_distance(
    scan: Optional[LidarScan],
    half_angle_deg: float = 24.0,
    min_cluster_points: int = 4,
    min_valid_m: float = 0.30,
) -> Optional[float]:
    """
    Return reliable minimum distance (meters) in the front sector around 0 rad.
    Requires at least `min_cluster_points` valid hits so single noisy specks
    or chassis reflections below `min_valid_m` do not trigger phantom stops.
    """
    if scan is None or not scan.ranges:
        return None
    half_rad = math.radians(half_angle_deg)
    front_ranges = sorted(
        r for a, r in zip(scan.angles, scan.ranges)
        if -half_rad <= a <= half_rad and r >= min_valid_m
    )
    if len(front_ranges) < min_cluster_points:
        return front_ranges[0] if len(front_ranges) > 0 and front_ranges[0] >= 0.45 else None
    # Use 3rd closest point to reject isolated 1-2 point outliers
    return front_ranges[2]
