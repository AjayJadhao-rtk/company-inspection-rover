"""
YDLIDAR G2 Reader wrapper using the official YDLidar-SDK Python bindings.
Provides a thread-safe background scan reader and an optional simulation mode.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple


@dataclass
class LidarScan:
    timestamp: float
    angles: List[float]  # radians, [-pi, pi]
    ranges: List[float]  # meters


def _run_ydlidar_worker(
    port: str, baudrate: int, scan_frequency: float, min_range_m: float, angle_offset_rad: float
) -> None:
    """Dedicated OS process for YDLidar-SDK so C++ SWIG calls never hold the parent asyncio GIL."""
    try:
        import ydlidar  # type: ignore
    except ImportError:
        sys.stderr.write("ydlidar Python module not found\n")
        sys.stderr.flush()
        sys.exit(2)

    ydlidar.os_init()
    fail_streak = 0
    laser = None

    def _open_laser():
        l = ydlidar.CYdLidar()
        l.setlidaropt(ydlidar.LidarPropSerialPort, port)
        l.setlidaropt(ydlidar.LidarPropSerialBaudrate, baudrate)
        l.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE)
        l.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
        l.setlidaropt(ydlidar.LidarPropScanFrequency, scan_frequency)
        l.setlidaropt(ydlidar.LidarPropSampleRate, 5)
        l.setlidaropt(ydlidar.LidarPropSingleChannel, False)
        l.setlidaropt(ydlidar.LidarPropMaxAngle, 180.0)
        l.setlidaropt(ydlidar.LidarPropMinAngle, -180.0)
        l.setlidaropt(ydlidar.LidarPropMaxRange, 16.0)
        l.setlidaropt(ydlidar.LidarPropMinRange, 0.12)
        l.setlidaropt(ydlidar.LidarPropIntenstiy, False)
        l.setlidaropt(ydlidar.LidarPropAutoReconnect, True)
        if not l.initialize():
            return None
        if not l.turnOn():
            l.disconnecting()
            return None
        return l

    laser = _open_laser()
    if laser is None:
        sys.exit(3)

    # Signal ready to parent
    sys.stdout.write("READY\n")
    sys.stdout.flush()

    scan = ydlidar.LaserScan()
    try:
        while ydlidar.os_isOk():
            if laser.doProcessSimple(scan):
                fail_streak = 0
                angles = []
                ranges = []
                for pt in scan.points:
                    if min_range_m <= pt.range <= 16.0:
                        ang = math.atan2(
                            math.sin(float(pt.angle) + angle_offset_rad),
                            math.cos(float(pt.angle) + angle_offset_rad),
                        )
                        angles.append(round(ang, 4))
                        ranges.append(round(float(pt.range), 3))
                if angles:
                    sys.stdout.write(json.dumps({"t": time.time(), "a": angles, "r": ranges}) + "\n")
                    sys.stdout.flush()
            else:
                fail_streak += 1
                if fail_streak >= 6:
                    fail_streak = 0
                    try:
                        laser.turnOff()
                        laser.disconnecting()
                    except Exception:
                        pass
                    time.sleep(0.4)
                    laser = _open_laser()
                    if laser is None:
                        time.sleep(1.5)
                        laser = _open_laser()
                        if laser is None:
                            break
                else:
                    time.sleep(0.01)
    finally:
        if laser is not None:
            try:
                laser.turnOff()
                laser.disconnecting()
            except Exception:
                pass


class YDLidarG2Reader:
    """Reads 360-degree 2D scans from a YDLIDAR G2 in an isolated worker process/thread."""

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baudrate: int = 230400,
        scan_frequency: float = 10.0,
        min_range_m: float = 0.14,
        angle_offset_deg: float = 180.0,
        simulate: bool = False,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.scan_frequency = scan_frequency
        self.min_range_m = min_range_m
        self.angle_offset_rad = math.radians(angle_offset_deg)
        self._worker_base_off = self.angle_offset_rad
        self.simulate = simulate

        self._lock = threading.Lock()
        self._latest_scan: Optional[LidarScan] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._proc: Optional[subprocess.Popen[str]] = None
        self._sim_phase = 0.0

    @property
    def is_running(self) -> bool:
        return self._running

    def start(self) -> bool:
        if self._running:
            return True

        if not self.simulate:
            try:
                import ydlidar  # noqa: F401
            except ImportError as exc:
                raise RuntimeError(
                    "ydlidar Python module not found. Run setup_pi.sh to install YDLidar-SDK."
                ) from exc

            self._worker_base_off = self.angle_offset_rad
            cmd = [
                sys.executable,
                os.path.abspath(__file__),
                "--worker",
                self.port,
                str(self.baudrate),
                str(self.scan_frequency),
                "0.12",
                str(self._worker_base_off),
            ]
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                bufsize=1,
            )
            assert self._proc.stdout is not None
            # Wait briefly for READY or immediate exit
            ready_line = ""
            deadline = time.time() + 4.5
            while time.time() < deadline:
                if self._proc.poll() is not None:
                    self._proc = None
                    return False
                line = self._proc.stdout.readline()
                if line:
                    ready_line = line.strip()
                    break
                time.sleep(0.05)
            if ready_line != "READY":
                self.stop()
                return False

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

        proc = self._proc
        if proc is None or proc.stdout is None:
            self._running = False
            return
        try:
            for raw in proc.stdout:
                if not self._running:
                    break
                raw = raw.strip()
                if not raw or raw == "READY":
                    continue
                try:
                    pkt = json.loads(raw)
                    base_off = self.angle_offset_rad
                    angles = pkt["a"]
                    ranges = pkt["r"]
                    if abs(base_off - self._worker_base_off) > 1e-4:
                        delta = base_off - self._worker_base_off
                        angles = [
                            round(math.atan2(math.sin(a + delta), math.cos(a + delta)), 4)
                            for a in angles
                        ]
                    with self._lock:
                        self._latest_scan = LidarScan(float(pkt.get("t", time.time())), angles, ranges)
                except Exception:
                    continue
        finally:
            self._running = False

    def get_latest_scan(self) -> Optional[LidarScan]:
        with self._lock:
            return self._latest_scan

    def stop(self) -> None:
        self._running = False
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=1.5)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None
        if self._thread is not None:
            self._thread.join(timeout=1.0)


def min_front_distance(
    scan: Optional[LidarScan],
    half_angle_deg: float = 36.0,
    min_cluster_points: int = 4,
    min_valid_m: float = 0.14,
) -> Optional[float]:
    """
    Return reliable minimum distance (meters) in the front sector around 0 rad.
    Requires at least `min_cluster_points` hits to reject 1-3 isolated wire specks,
    while preserving close walls (0.14m - 0.35m) so the rover never goes blind near walls.
    """
    if scan is None or not scan.ranges:
        return None
    half_rad = math.radians(half_angle_deg)
    front_ranges = sorted(
        r for a, r in zip(scan.angles, scan.ranges)
        if -half_rad <= a <= half_rad and r >= min_valid_m
    )
    if not front_ranges:
        return None
    if len(front_ranges) < min_cluster_points:
        return front_ranges[0] if front_ranges[0] >= 0.45 else None
    return front_ranges[3]


if __name__ == "__main__" and len(sys.argv) >= 7 and sys.argv[1] == "--worker":
    _run_ydlidar_worker(
        port=sys.argv[2],
        baudrate=int(sys.argv[3]),
        scan_frequency=float(sys.argv[4]),
        min_range_m=float(sys.argv[5]),
        angle_offset_rad=float(sys.argv[6]),
    )
