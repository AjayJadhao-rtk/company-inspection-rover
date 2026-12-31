"""
Windows Laptop Base Station Server for Company Inspection Rover.
Run:
  python server.py --pi-ip <RASPBERRY_PI_IP> --phone-url http://<PHONE_IP>:8080/video
Or test immediately without hardware:
  python server.py --simulate
"""

from __future__ import annotations

import argparse
import asyncio
import concurrent.futures
import hashlib
import hmac
import ipaddress
import json
import logging
import math
import os
import secrets
import socket
import sys
import time
import urllib.request
from contextlib import asynccontextmanager
from typing import AsyncIterator, Dict, List, Optional, Tuple
from urllib.parse import urlparse, urlunparse

import uvicorn
import websockets
from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response, StreamingResponse
from pydantic import BaseModel

from frontier_planner import FrontierPurePursuitPlanner
from lora_gateway import LoRaBaseGateway
from report_generator import generate_inspection_report
from slam_mapper import OccupancyGridSLAM
from vision_inspector import VisionInspector

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(levelname)s: %(message)s")
log = logging.getLogger("laptop_station")

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
REPORTS_DIR = os.path.join(BASE_DIR, "reports")
RECORDINGS_DIR = os.path.join(REPORTS_DIR, "recordings")
SNAPSHOTS_DIR = os.path.join(REPORTS_DIR, "snapshots")
STATIC_DIR = os.path.join(BASE_DIR, "static")


def discover_ip_webcam() -> Optional[str]:
    """Scan active local IPv4 /24 subnets for Android IP Webcam on port 8080 (/shot.jpg)."""
    prefixes = []
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.connect(("8.8.8.8", 80))
        local_ip = sock.getsockname()[0]
        sock.close()
        if local_ip and "." in local_ip and not local_ip.startswith("127."):
            prefixes.append(".".join(local_ip.split(".")[:3]) + ".")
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

    candidates = []
    for p in prefixes:
        for priority in (215, 12, 100, 101):
            candidates.append(f"{p}{priority}")
        for host in range(1, 255):
            ip = f"{p}{host}"
            if ip not in candidates:
                candidates.append(ip)

    def probe(ip: str) -> Optional[str]:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(0.22)
        try:
            if s.connect_ex((ip, 8080)) != 0:
                return None
        finally:
            s.close()
        try:
            r = urllib.request.urlopen(f"http://{ip}:8080/shot.jpg", timeout=0.9)
            ctype = (r.headers.get("Content-Type") or "").lower()
            if r.status == 200 and "image" in ctype:
                return f"http://{ip}:8080/video"
        except Exception:
            pass
        return None

    with concurrent.futures.ThreadPoolExecutor(max_workers=40) as ex:
        for res in ex.map(probe, candidates):
            if res:
                return res
    return None


class DriveReq(BaseModel):
    left: int
    right: int


class AutoReq(BaseModel):
    enabled: bool


class PiConnectReq(BaseModel):
    pi_url: str


class AuthReq(BaseModel):
    pin: str


def _is_safe_lan_cam_url(url: str) -> bool:
    """Only allow private RFC1918 LAN HTTP(S) camera streams (blocks local files, loopback & metadata SSRF)."""
    if not url:
        return True
    try:
        p = urlparse(url.strip())
        if p.scheme not in ("http", "https") or not p.hostname:
            return False
        ip = ipaddress.ip_address(p.hostname)
        if not (ip.is_private and not ip.is_loopback and not ip.is_link_local and not ip.is_multicast):
            return False
        port = p.port or (443 if p.scheme == "https" else 80)
        return port in (80, 443, 5000, 8000, 8080, 8081)
    except Exception:
        return False


class CameraReq(BaseModel):
    camera_url: str


class ReportReq(BaseModel):
    company_name: str = "Company Facility Inspection"


class PatrolReq(BaseModel):
    enabled: bool
    duration_sec: int = 90
    company_name: str = "Company Facility Inspection"


class SafetyReq(BaseModel):
    enabled: bool


class DatasetReq(BaseModel):
    enabled: bool


class RecordReq(BaseModel):
    enabled: bool


class ModeReq(BaseModel):
    mode: str  # "manual" | "auto" | "patrol" | "follow" | "maintain"
    maintain_dist_m: Optional[float] = None


class LidarOffsetReq(BaseModel):
    angle_offset_deg: float


class RoverStationState:
    def __init__(
        self,
        pi_url: str,
        camera_url: str,
        simulate: bool,
        lora_port: Optional[str] = None,
        control_pin: str = "2258",
    ) -> None:
        self.pi_url = pi_url
        self.simulate = simulate
        self.control_pin = (control_pin or "").strip()
        self._token_secret = secrets.token_bytes(32)
        self._auth_fails = 0
        self._auth_lock_until = 0.0
        self.lora_gw = LoRaBaseGateway(port=lora_port)
        self.pi_connected = False
        self.arduino_connected = False
        self.auto_explore = False
        self.patrol_active = False
        self.behavior_mode = "manual"
        self.maintain_dist_m = 1.00
        self.patrol_end_ts = 0.0
        self.patrol_company = "Company Facility Inspection"
        self._last_patrol_pause_ts = 0.0
        self._patrol_pause_until = 0.0
        self.safety_enabled = True
        self.safety_stop = False
        self.safety_reason = ""
        self.lidar_offset_deg = 180.0
        self.min_front_m: Optional[float] = None
        self.ultra_cm: Optional[float] = None
        self.imu_yaw_deg: Optional[float] = None
        self.gas_raw: Optional[int] = 145 if simulate else None
        self.gas_pct: Optional[float] = 14.2 if simulate else None
        self.gas_alert: bool = False
        self.enc_l: int = 0
        self.enc_r: int = 0
        self.gps_lat: Optional[float] = 18.52043 if simulate else None
        self.gps_lon: Optional[float] = 73.85674 if simulate else None
        self.lora_connected = False
        self.last_motors: Tuple[int, int] = (0, 0)
        self.target_motors: Tuple[int, int] = (0, 0)
        self._last_manual_drive_ts = 0.0
        self._sent_idle_stop = True
        self.latest_angles: List[float] = []
        self.latest_ranges: List[float] = []
        self.mission_start_ts = time.time()
        self.last_report_filename: Optional[str] = None
        self.min_clearance_seen_m: Optional[float] = None

        self._auto_state = "FORWARD"
        self._auto_turn_dir = 1  # +1 = left, -1 = right
        self._auto_state_start = 0.0
        self._auto_state_until = 0.0
        self._planned_path: List[Tuple[float, float]] = []
        self._frontier_goal: Optional[Tuple[float, float]] = None
        self._last_plan_ts = 0.0
        self._exploration_complete = False

        self.slam = OccupancyGridSLAM(size_m=24.0, resolution=0.04)
        self.planner = FrontierPurePursuitPlanner()
        self.inspector = VisionInspector(snapshot_dir=SNAPSHOTS_DIR, simulate=simulate)
        if camera_url:
            self.inspector.set_camera_source(camera_url)
        self.inspector.pose_provider = self._get_pose_and_dist
        self.inspector.marker_callback = self.slam.add_marker

        self._ws: Optional[websockets.WebSocketClientProtocol] = None
        self._sim_pose = [0.0, 0.0, 0.0]
        self._last_stop_seq: Optional[int] = None
        self._last_synced_cam: str = ""
        self._last_cam_discover_ts = 0.0
        self._cam_discovering = False

    async def _maybe_discover_camera(self) -> None:
        if self.simulate or self._cam_discovering:
            return
        if self.inspector._cap is not None and self.inspector._cap.isOpened():
            return
        now = time.time()
        if now - self._last_cam_discover_ts < 12.0:
            return
        self._last_cam_discover_ts = now
        self._cam_discovering = True
        try:
            found = await asyncio.to_thread(discover_ip_webcam)
            if found and found != self.inspector.camera_source:
                log.info("Auto-discovered Phone Camera: %s", found)
                self.inspector.set_camera_source(found)
        finally:
            self._cam_discovering = False

    def issue_web_token(self, ttl_s: int = 14400) -> str:
        exp = str(int(time.time()) + ttl_s)
        sig = hmac.new(self._token_secret, exp.encode("ascii"), hashlib.sha256).hexdigest()[:32]
        return f"{exp}.{sig}"

    def verify_web_token(self, token: str) -> bool:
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

    def _get_pose_and_dist(self) -> Tuple[float, float, Optional[float]]:
        p = self.slam.get_pose()
        return p.x, p.y, self.min_front_m

    def _choose_turn_dir(self, left_clear: float, right_clear: float) -> int:
        """Pick turn direction (+1 left, -1 right) using clearance + unexplored frontier."""
        bias = self.slam.get_unexplored_bias_angle()
        left_score = left_clear + (0.45 if bias is not None and bias > 0.25 else 0.0)
        right_score = right_clear + (0.45 if bias is not None and bias < -0.25 else 0.0)
        return 1 if left_score >= right_score else -1

    def compute_auto_drive(self, angles: List[float], ranges: List[float]) -> Tuple[int, int]:
        """Frontier Exploration + Costmap A* + Pure Pursuit with wide local safety shield."""
        if not angles or not ranges:
            return (0, 0)

        front, left_wide, right_wide, left_diag, right_diag = [], [], [], [], []
        for a, r in zip(angles, ranges):
            if r < 0.14:
                continue
            deg = math.degrees(a)
            if -38.0 <= deg <= 38.0:
                front.append(r)
            if 38.0 < deg <= 130.0:
                left_wide.append(r)
            if -130.0 <= deg < -38.0:
                right_wide.append(r)
            if 30.0 < deg <= 72.0:
                left_diag.append(r)
            if -72.0 <= deg < -30.0:
                right_diag.append(r)

        front.sort()
        # Use 4th closest point to ignore isolated 1-3 point noise specks while catching walls >= 0.14m
        min_f = front[3] if len(front) >= 4 else (front[0] if front else 0.0)
        if self.ultra_cm is not None and 2.0 <= self.ultra_cm < 180.0:
            ultra_m = self.ultra_cm / 100.0
            min_f = ultra_m if min_f <= 0.0 else min(min_f, ultra_m)
        avg_l = sum(left_wide) / len(left_wide) if left_wide else 1.0
        avg_r = sum(right_wide) / len(right_wide) if right_wide else 1.0
        left_diag.sort()
        right_diag.sort()
        min_ld = left_diag[2] if len(left_diag) >= 3 else (left_diag[0] if left_diag else 2.5)
        min_rd = right_diag[2] if len(right_diag) >= 3 else (right_diag[0] if right_diag else 2.5)

        now = time.time()

        # Local reactive safety shield (wide margins so rover never strikes walls/corners)
        if self._auto_state == "BACKING":
            if now < self._auto_state_until:
                return (-150, -150)
            self._auto_state = "TURNING"
            self._auto_turn_dir = self._choose_turn_dir(avg_l, avg_r)
            self._auto_state_start = now
            self._auto_state_until = now + 0.65

        if self._auto_state == "TURNING":
            elapsed = now - self._auto_state_start
            if (now < self._auto_state_until or min_f < 0.90) and elapsed < 2.2:
                return (-245, 245) if self._auto_turn_dir > 0 else (245, -245)
            self._auto_state = "FORWARD"
            self._last_plan_ts = 0.0  # force replan after clearing obstacle

        if min_f < 0.45:
            self._auto_state = "BACKING"
            self._auto_state_start = now
            self._auto_state_until = now + 0.65
            return (-150, -150)

        if min_f < 0.72 or min_ld < 0.42 or min_rd < 0.42:
            self._auto_state = "TURNING"
            if min_ld < 0.42 and min_rd >= 0.42:
                self._auto_turn_dir = -1  # obstacle on front-left -> turn right
            elif min_rd < 0.42 and min_ld >= 0.42:
                self._auto_turn_dir = 1   # obstacle on front-right -> turn left
            else:
                self._auto_turn_dir = self._choose_turn_dir(avg_l, avg_r)
            self._auto_state_start = now
            self._auto_state_until = now + 0.50
            return (-245, 245) if self._auto_turn_dir > 0 else (245, -245)

        # Frontier + Costmap A* replanning
        grid, res_m, origin_cell, pose = self.slam.get_grid_snapshot()
        near_goal = (
            self._frontier_goal is not None
            and math.hypot(self._frontier_goal[0] - pose.x, self._frontier_goal[1] - pose.y) < 0.35
        )
        if (not self._planned_path) or near_goal or (now - self._last_plan_ts >= 0.85):
            self._last_plan_ts = now
            plan = self.planner.plan_to_best_frontier(grid, res_m, origin_cell, pose.x, pose.y)
            self._planned_path = plan.path_world
            self._frontier_goal = plan.frontier_world
            self._exploration_complete = bool(plan.all_explored and self.slam.scan_count > 40)

        if self._planned_path:
            (left, right), lookahead = self.planner.pure_pursuit_drive(
                pose.x, pose.y, pose.theta, self._planned_path, base_pwm=145
            )
            self.slam.set_plan_overlay(self._planned_path, self._frontier_goal, lookahead)
            return (left, right)

        self.slam.set_plan_overlay([], None, None)

        # Fallback smooth forward wall-centering
        base = 145
        steer = 0
        if min_ld < 0.65:
            steer -= int((0.65 - min_ld) * 120)
        if min_rd < 0.65:
            steer += int((0.65 - min_rd) * 120)
        steer = max(-50, min(50, steer))
        return (base - steer, base + steer)

    def _sim_room_scan(self) -> Tuple[List[float], List[float]]:
        """Ray-cast a simulated 8m x 6m facility room with internal machine pillars."""
        rx, ry, rtheta = self._sim_pose
        # Update simulated pose from target_motors
        vl = (self.target_motors[0] / 255.0) * 0.45
        vr = (self.target_motors[1] / 255.0) * 0.45
        v = 0.5 * (vl + vr)
        omega = (vr - vl) / 0.24
        dt = 0.1
        new_x = rx + v * math.cos(rtheta) * dt
        new_y = ry + v * math.sin(rtheta) * dt
        new_theta = rtheta + omega * dt

        # Keep inside 8m x 6m room bounds [-3.6..3.6, -2.6..2.6]
        if -3.5 < new_x < 3.5 and -2.5 < new_y < 2.5:
            self._sim_pose = [new_x, new_y, new_theta]
        else:
            self._sim_pose[2] = new_theta

        rx, ry, rtheta = self._sim_pose
        angles, ranges = [], []
        # Walls: x in [-4, 4], y in [-3, 3], plus two machine boxes
        boxes = [(-1.8, -0.8, 1.0, 1.8), (1.3, 2.3, -1.7, -0.5)]

        for deg in range(-180, 180, 2):
            a_rel = math.radians(deg)
            a_world = rtheta + a_rel
            ca, sa = math.cos(a_world), math.sin(a_world)
            best_d = 12.0

            if ca > 1e-4:
                best_d = min(best_d, (4.0 - rx) / ca)
            elif ca < -1e-4:
                best_d = min(best_d, (-4.0 - rx) / ca)
            if sa > 1e-4:
                best_d = min(best_d, (3.0 - ry) / sa)
            elif sa < -1e-4:
                best_d = min(best_d, (-3.0 - ry) / sa)

            # Raymarch short steps for machine obstacles
            for step in range(4, 100):
                d = step * 0.08
                if d >= best_d:
                    break
                px = rx + d * ca
                py = ry + d * sa
                hit = False
                for x0, x1, y0, y1 in boxes:
                    if x0 <= px <= x1 and y0 <= py <= y1:
                        best_d = d
                        hit = True
                        break
                if hit:
                    break

            angles.append(round(a_rel, 4))
            ranges.append(round(max(0.18, best_d), 3))
        return angles, ranges

    def _process_scan(self, angles: List[float], ranges: List[float], left: int, right: int, ts: float) -> None:
        self.latest_angles = angles
        self.latest_ranges = ranges
        front = sorted(r for a, r in zip(angles, ranges) if -0.63 <= a <= 0.63 and r >= 0.14)
        self.min_front_m = front[3] if len(front) >= 4 else (front[0] if front and front[0] >= 0.45 else None)
        if self.min_front_m is not None:
            if self.min_clearance_seen_m is None or self.min_front_m < self.min_clearance_seen_m:
                self.min_clearance_seen_m = self.min_front_m
        self.slam.update(
            angles,
            ranges,
            left_pwm=left,
            right_pwm=right,
            timestamp=ts,
            imu_yaw_deg=self.imu_yaw_deg,
            enc_l=self.enc_l,
            enc_r=self.enc_r,
        )

        is_moving = abs(left) >= 15 or abs(right) >= 15
        if is_moving and self.min_front_m is not None and self.min_front_m < 0.42:
            self.inspector.log_lidar_alert(self.min_front_m)
        if is_moving and self.ultra_cm is not None and 2.0 <= self.ultra_cm < 30.0:
            self.inspector.log_ultrasonic_alert(self.ultra_cm / 100.0)

    async def send_drive_to_pi(self, left: int, right: int) -> None:
        self.target_motors = (max(-255, min(255, left)), max(-255, min(255, right)))
        if self.simulate or self._ws is None:
            return
        try:
            await self._ws.send(json.dumps({
                "type": "drive",
                "left": self.target_motors[0],
                "right": self.target_motors[1],
            }))
        except Exception:
            pass

    def _rear_clearance(self, angles: List[float], ranges: List[float]) -> Optional[float]:
        rear = sorted(
            r for a, r in zip(angles, ranges)
            if abs(math.degrees(a)) >= 145.0 and r >= 0.30
        )
        if len(rear) >= 3:
            return rear[1]
        return rear[0] if rear else None

    def compute_follow_person(self, angles: List[float], ranges: List[float]) -> Tuple[int, int]:
        """Follow locked Person target only; ignore all other objects."""
        target = self.inspector.get_person_target(max_age_s=1.2)
        if target is None:
            return (0, 0)

        cx = float(target["cx_norm"])
        area = float(target["area_frac"])
        front_dist = self.min_front_m
        rear_dist = self._rear_clearance(angles, ranges)

        steer = 0 if abs(cx) < 0.10 else int(max(-95, min(95, cx * 105)))

        if front_dist is not None and front_dist < 0.55:
            if rear_dist is None or rear_dist > 0.45:
                return (-125, -125)
            return (0, 0)

        if (front_dist is not None and front_dist <= 0.90) or area >= 0.28:
            # At comfortable following range: rotate firmly in place if person steps sideways
            if abs(cx) > 0.18:
                mag = max(210, min(250, int(abs(cx) * 260)))
                turn = mag if cx > 0 else -mag
                return (turn, -turn)
            return (0, 0)

        base = 155
        left = max(-240, min(240, base + steer))
        right = max(-240, min(240, base - steer))
        return (left, right)

    def compute_maintain_distance(self, angles: List[float], ranges: List[float]) -> Tuple[int, int]:
        """Hold rover position and back off safely when a person enters maintenance distance."""
        target = self.inspector.get_person_target(max_age_s=1.2)
        front_dist = self.min_front_m
        rear_dist = self._rear_clearance(angles, ranges)

        too_close_lidar = front_dist is not None and front_dist < (self.maintain_dist_m - 0.10)
        too_close_cam = target is not None and float(target["area_frac"]) >= 0.22

        # Only react if person is detected or front clearance drops sharply below maintenance threshold
        if (target is not None and too_close_lidar) or too_close_cam or (too_close_lidar and front_dist < 0.70):
            if rear_dist is None or rear_dist > 0.45:
                return (-140, -140)
            # Rear is blocked: turn firmly toward clearer side to create side clearance
            left_pts = [r for a, r in zip(angles, ranges) if 45.0 <= math.degrees(a) <= 120.0 and r >= 0.30]
            right_pts = [r for a, r in zip(angles, ranges) if -120.0 <= math.degrees(a) <= -45.0 and r >= 0.30]
            avg_l = sum(left_pts) / len(left_pts) if left_pts else 1.0
            avg_r = sum(right_pts) / len(right_pts) if right_pts else 1.0
            return (-245, 245) if avg_l >= avg_r else (245, -245)

        return (0, 0)

    def _step_patrol_and_auto(self, angles: List[float], ranges: List[float]) -> Optional[Tuple[int, int]]:
        """Handle active autonomous behavior mode (Patrol, Auto-Explore, Follow Person, Maintain Distance)."""
        now = time.time()
        if self.behavior_mode == "follow":
            return self.compute_follow_person(angles, ranges)
        if self.behavior_mode == "maintain":
            return self.compute_maintain_distance(angles, ranges)
        if self.patrol_active:
            if now >= self.patrol_end_ts or self._exploration_complete:
                self.patrol_active = False
                self.auto_explore = False
                self.behavior_mode = "manual"
                self._exploration_complete = False
                self._auto_state = "FORWARD"
                self.slam.set_plan_overlay([], None, None)
                map_png = self.slam.render_png(self.latest_angles, self.latest_ranges)
                out_path = generate_inspection_report(
                    output_dir=REPORTS_DIR,
                    map_png_bytes=map_png,
                    events=self.inspector.get_events(),
                    area_m2=self.slam.get_explored_area_m2(),
                    distance_m=round(self.slam.total_distance_m, 2),
                    scan_count=self.slam.scan_count,
                    min_clearance_m=self.min_clearance_seen_m,
                    mission_seconds=now - self.mission_start_ts,
                    detector_name=self.inspector.detector_name,
                    company_name=self.patrol_company,
                )
                self.last_report_filename = os.path.basename(out_path)
                return (0, 0)
            if now - self._last_patrol_pause_ts >= 18.0:
                self._last_patrol_pause_ts = now
                self._patrol_pause_until = now + 1.2
            if now < self._patrol_pause_until:
                return (0, 0)

        if self.auto_explore:
            return self.compute_auto_drive(angles, ranges)
        return None

    async def background_loop(self) -> None:
        while True:
            if self.simulate:
                self.pi_connected = True
                self.arduino_connected = True
                auto_cmd = self._step_patrol_and_auto(self.latest_angles, self.latest_ranges)
                if auto_cmd is not None:
                    self.target_motors = auto_cmd
                angles, ranges = self._sim_room_scan()
                self.last_motors = self.target_motors
                self.imu_yaw_deg = round(math.degrees(self._sim_pose[2]), 1)
                self._process_scan(angles, ranges, self.target_motors[0], self.target_motors[1], time.time())
                if self.min_front_m is not None:
                    self.ultra_cm = round(self.min_front_m * 100.0, 1)
                await asyncio.sleep(0.1)
                continue

            self.lora_gw.poll()
            if not self.simulate and (self.inspector._cap is None or not self.inspector._cap.isOpened()):
                asyncio.create_task(self._maybe_discover_camera())
            if not self.pi_url:
                self.pi_connected = False
                if (time.time() - self.lora_gw.last_rx_ts) < 5.0:
                    self.min_front_m = self.lora_gw.front_m
                    self.ultra_cm = self.lora_gw.ultra_cm
                    self.imu_yaw_deg = self.lora_gw.yaw_deg
                    self.safety_stop = self.lora_gw.safety_stop
                await asyncio.sleep(0.5)
                continue

            try:
                target_url = self.pi_url
                parsed = urlparse(target_url)
                if parsed.scheme == "ws" and parsed.hostname and not parsed.hostname.replace(".", "").isdigit():
                    try:
                        infos = socket.getaddrinfo(parsed.hostname, parsed.port or 8765, socket.AF_INET, socket.SOCK_STREAM)
                        if infos:
                            ipv4 = infos[0][4][0]
                            netloc = f"{ipv4}:{parsed.port}" if parsed.port else ipv4
                            target_url = urlunparse(parsed._replace(netloc=netloc))
                    except OSError:
                        pass
                log.info("Connecting to Pi 3 at %s ...", target_url)
                async with websockets.connect(target_url, max_size=2**22) as ws:
                    self._ws = ws
                    self.pi_connected = True
                    log.info("Connected to Pi 3!")
                    await ws.send(json.dumps({"type": "hello", "role": "station"}))
                    if self.control_pin:
                        await ws.send(json.dumps({"type": "auth", "pin": self.control_pin}))
                    await ws.send(json.dumps({"type": "lidar_config", "angle_offset_deg": self.lidar_offset_deg}))
                    self._last_synced_cam = ""
                    async for raw in ws:
                        msg = json.loads(raw)
                        if msg.get("type") != "telemetry":
                            continue
                        cur_cam = str(self.inspector.camera_source or "")
                        if cur_cam.startswith(("http://", "https://")) and cur_cam != self._last_synced_cam:
                            self._last_synced_cam = cur_cam
                            try:
                                await ws.send(json.dumps({"type": "cam_config", "url": cur_cam}))
                            except Exception:
                                pass
                        stop_seq = msg.get("stop_seq")
                        if stop_seq is not None:
                            if self._last_stop_seq is not None and stop_seq != self._last_stop_seq:
                                self.auto_explore = False
                                self.patrol_active = False
                                self.behavior_mode = "manual"
                                self.target_motors = (0, 0)
                                self._sent_idle_stop = True
                            self._last_stop_seq = int(stop_seq)
                        self.arduino_connected = bool(msg.get("arduino_connected", False))
                        self.lora_connected = bool(msg.get("lora_connected", self.lora_connected))
                        self.safety_enabled = bool(msg.get("safety_enabled", self.safety_enabled))
                        self.safety_stop = bool(msg.get("safety_stop", False))
                        self.safety_reason = str(msg.get("safety_reason", ""))
                        self.ultra_cm = msg.get("ultra_cm", None)
                        self.imu_yaw_deg = msg.get("imu_yaw_deg", None)
                        self.gas_raw = msg.get("gas_raw", None)
                        self.gas_pct = msg.get("gas_pct", None)
                        self.gas_alert = bool(msg.get("gas_alert", False))
                        self.enc_l = int(msg.get("enc_l", self.enc_l) or 0)
                        self.enc_r = int(msg.get("enc_r", self.enc_r) or 0)
                        self.gps_lat = msg.get("gps_lat", self.gps_lat)
                        self.gps_lon = msg.get("gps_lon", self.gps_lon)
                        if self.gas_alert and self.gas_raw is not None:
                            gpct = float(self.gas_pct) if self.gas_pct is not None else round(int(self.gas_raw) / 1023.0 * 100.0, 1)
                            self.inspector.log_gas_alert(gpct, int(self.gas_raw))
                        motors = msg.get("motors", [0, 0])
                        self.last_motors = (int(motors[0]), int(motors[1]))
                        scan = msg.get("scan", {})
                        angles = scan.get("angles", [])
                        ranges = scan.get("ranges", [])
                        self._process_scan(angles, ranges, self.last_motors[0], self.last_motors[1], msg.get("ts", time.time()))

                        auto_cmd = self._step_patrol_and_auto(angles, ranges)
                        if auto_cmd is not None:
                            self._sent_idle_stop = False
                            await self.send_drive_to_pi(auto_cmd[0], auto_cmd[1])
                        else:
                            if (
                                self.target_motors != (0, 0)
                                and (time.time() - self._last_manual_drive_ts) > 0.70
                            ):
                                self.target_motors = (0, 0)
                            if self.target_motors != (0, 0):
                                self._sent_idle_stop = False
                                await self.send_drive_to_pi(self.target_motors[0], self.target_motors[1])
                            elif not self._sent_idle_stop:
                                self._sent_idle_stop = True
                                await self.send_drive_to_pi(0, 0)
            except Exception as exc:
                self.pi_connected = False
                self.arduino_connected = False
                self._ws = None
                if (time.time() - self.lora_gw.last_rx_ts) < 5.0:
                    self.min_front_m = self.lora_gw.front_m
                    self.ultra_cm = self.lora_gw.ultra_cm
                    self.imu_yaw_deg = self.lora_gw.yaw_deg
                    self.safety_stop = self.lora_gw.safety_stop
                log.warning("Pi connection error (%s). Retrying in 2s...", exc)
                await asyncio.sleep(2.0)


state: Optional[RoverStationState] = None


@asynccontextmanager
async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
    assert state is not None
    state.inspector.start()
    if not state.simulate:
        state.lora_gw.connect()
    bg_task = asyncio.create_task(state.background_loop())
    try:
        yield
    finally:
        bg_task.cancel()
        state.lora_gw.close()
        state.inspector.stop_recording()
        state.inspector.stop()


app = FastAPI(title="Company Inspection Rover Station", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=[
        "https://rovercontrol.com",
        "https://www.rovercontrol.com",
        "https://ajayjadhao-rtk.github.io",
    ],
    allow_origin_regex=r"^https?://(localhost|127\.0\.0\.1|10\.\d+\.\d+\.\d+|192\.168\.\d+\.\d+|172\.(1[6-9]|2\d|3[01])\.\d+\.\d+)(:\d+)?$",
    allow_credentials=True,
    allow_methods=["GET", "POST"],
    allow_headers=["Content-Type", "X-Rover-Token", "Authorization"],
)

_DASH_SEC_HEADERS = {
    "X-Content-Type-Options": "nosniff",
    "X-Frame-Options": "DENY",
    "Referrer-Policy": "no-referrer",
    "Permissions-Policy": "geolocation=(), microphone=(), camera=()",
    "Content-Security-Policy": (
        "default-src 'self'; "
        "img-src 'self' data: blob:; "
        "style-src 'self' 'unsafe-inline'; "
        "script-src 'self' 'unsafe-inline'; "
        "connect-src 'self' http://127.0.0.1:* http://localhost:* http://10.* http://192.168.*; "
        "frame-ancestors 'none'"
    ),
}


def _extract_req_token(request: Request) -> str:
    tok = request.headers.get("X-Rover-Token", "").strip()
    if tok:
        return tok
    auth_hdr = request.headers.get("Authorization", "").strip()
    if auth_hdr.lower().startswith("bearer "):
        return auth_hdr[7:].strip()
    q_tok = (request.query_params.get("token") or "").strip()
    if q_tok:
        return q_tok
    return (request.cookies.get("rover_station_tok") or "").strip()


@app.middleware("http")
async def security_and_auth_middleware(request: Request, call_next):
    path = request.url.path
    public_paths = {"/", "/api/auth", "/api/auth/status", "/api/status"}
    if request.method != "OPTIONS" and path not in public_paths and state is not None and state.control_pin:
        tok = _extract_req_token(request)
        if not state.verify_web_token(tok):
            resp = JSONResponse({"ok": False, "error": "Unauthorized: enter Control PIN"}, status_code=401)
            for k, v in _DASH_SEC_HEADERS.items():
                resp.headers[k] = v
            return resp
    resp = await call_next(request)
    for k, v in _DASH_SEC_HEADERS.items():
        resp.headers[k] = v
    return resp


@app.get("/")
def index() -> FileResponse:
    return FileResponse(os.path.join(STATIC_DIR, "index.html"))


@app.get("/api/auth/status")
def api_auth_status(request: Request) -> Dict[str, object]:
    assert state is not None
    tok = _extract_req_token(request)
    authed = state.verify_web_token(tok)
    return {"pin_required": bool(state.control_pin), "locked": not authed}


@app.post("/api/auth")
def api_auth(req: AuthReq) -> JSONResponse:
    assert state is not None
    now = time.time()
    if now < state._auth_lock_until:
        wait_s = int(max(1, state._auth_lock_until - now))
        return JSONResponse({"ok": False, "locked": True, "error": f"Too many attempts. Wait {wait_s}s."}, status_code=429)
    pin_try = (req.pin or "").strip()
    if not state.control_pin or hmac.compare_digest(pin_try, state.control_pin):
        state._auth_fails = 0
        state._auth_lock_until = 0.0
        tok = state.issue_web_token()
        resp = JSONResponse({"ok": True, "locked": False, "token": tok})
        resp.set_cookie("rover_station_tok", tok, httponly=True, samesite="lax", max_age=14400)
        return resp
    state._auth_fails += 1
    if state._auth_fails >= 10:
        state._auth_lock_until = now + 300.0
        log.warning("SECURITY: Dashboard 300s global PIN lockout triggered")
    elif state._auth_fails >= 5:
        state._auth_lock_until = now + 30.0
        log.warning("SECURITY: Dashboard 30s global PIN lockout triggered")
    return JSONResponse({"ok": False, "locked": True, "error": "Incorrect 4-digit PIN"}, status_code=403)


@app.get("/api/status")
def api_status(request: Request) -> JSONResponse:
    assert state is not None
    authed = state.verify_web_token(_extract_req_token(request))
    if not authed:
        return JSONResponse({
            "locked": True,
            "pin_required": bool(state.control_pin),
            "simulate": state.simulate,
            "pi_connected": state.pi_connected,
            "arduino_connected": state.arduino_connected,
            "detector": state.inspector.detector_name,
            "safety_enabled": state.safety_enabled,
            "safety_stop": state.safety_stop,
            "gas_raw": None,
            "gas_pct": None,
            "gas_alert": False,
            "enc_l": 0,
            "enc_r": 0,
            "gps_lat": None,
            "gps_lon": None,
            "auto_explore": state.auto_explore,
            "patrol_active": state.patrol_active,
            "motors": [0, 0],
            "pose": {"x": 0.0, "y": 0.0, "theta_deg": 0.0},
            "area_m2": 0.0,
            "scan_count": 0,
            "events": [],
        })
    pose = state.slam.get_pose()
    events = state.inspector.get_events()
    rec_active, rec_file, rec_dur_s, last_rec = state.inspector.get_recording_status()
    return JSONResponse({
        "locked": False,
        "pin_required": bool(state.control_pin),
        "simulate": state.simulate,
        "pi_url": state.pi_url,
        "pi_connected": state.pi_connected,
        "arduino_connected": state.arduino_connected,
        "camera_url": state.inspector.camera_source,
        "detector": state.inspector.detector_name,
        "behavior_mode": state.behavior_mode,
        "maintain_dist_m": state.maintain_dist_m,
        "person_target": state.inspector.get_person_target(max_age_s=1.2),
        "auto_explore": state.auto_explore,
        "patrol_active": state.patrol_active,
        "patrol_remaining_s": max(0, int(state.patrol_end_ts - time.time())) if state.patrol_active else 0,
        "safety_enabled": state.safety_enabled,
        "safety_stop": state.safety_stop,
        "safety_reason": state.safety_reason,
        "lidar_offset_deg": state.lidar_offset_deg,
        "dataset_capture": state.inspector.capture_dataset,
        "dataset_count": state.inspector.dataset_count,
        "recording": rec_active,
        "recording_file": rec_file,
        "recording_duration_s": rec_dur_s,
        "last_recording": last_rec,
        "min_front_m": round(state.min_front_m, 2) if state.min_front_m is not None else None,
        "ultra_cm": round(state.ultra_cm, 1) if state.ultra_cm is not None else None,
        "imu_yaw_deg": round(state.imu_yaw_deg, 1) if state.imu_yaw_deg is not None else None,
        "gas_raw": int(state.gas_raw) if state.gas_raw is not None else None,
        "gas_pct": round(float(state.gas_pct), 1) if state.gas_pct is not None else None,
        "gas_alert": bool(state.gas_alert),
        "enc_l": state.enc_l,
        "enc_r": state.enc_r,
        "gps_lat": state.gps_lat,
        "gps_lon": state.gps_lon,
        "lora_connected": state.lora_connected,
        "lora_gw_connected": state.lora_gw.connected,
        "lora_rssi_dbm": state.lora_gw.rssi_dbm,
        "lora_rx_age_s": round(time.time() - state.lora_gw.last_rx_ts, 1) if state.lora_gw.last_rx_ts > 0 else None,
        "motors": list(state.last_motors),
        "pose": {"x": round(pose.x, 2), "y": round(pose.y, 2), "theta_deg": round(math.degrees(pose.theta), 1)},
        "area_m2": state.slam.get_explored_area_m2(),
        "scan_count": state.slam.scan_count,
        "events": [
            {
                "timestamp": e.timestamp,
                "category": e.category,
                "label": e.label,
                "confidence": e.confidence,
                "pose_x": e.pose_x,
                "pose_y": e.pose_y,
                "front_dist_m": e.front_dist_m,
            }
            for e in reversed(events[-30:])
        ],
        "last_report": state.last_report_filename,
    })


@app.get("/api/map.png")
def api_map_png() -> Response:
    assert state is not None
    png = state.slam.render_png(state.latest_angles, state.latest_ranges)
    return Response(content=png, media_type="image/png", headers={"Cache-Control": "no-store"})


@app.get("/api/camera.mjpg")
async def api_camera_mjpg() -> StreamingResponse:
    assert state is not None

    async def gen() -> AsyncIterator[bytes]:
        while True:
            jpg = state.inspector.get_latest_jpeg()
            if jpg:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
            await asyncio.sleep(0.1)

    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.post("/api/drive")
async def api_drive(req: DriveReq) -> Dict[str, object]:
    assert state is not None
    state.auto_explore = False
    state.patrol_active = False
    state.behavior_mode = "manual"
    state.inspector.person_only_mode = False
    state._last_manual_drive_ts = time.time()
    state._sent_idle_stop = (req.left == 0 and req.right == 0)
    await state.send_drive_to_pi(req.left, req.right)
    return {"ok": True, "motors": list(state.target_motors)}


@app.post("/api/auto")
async def api_auto(req: AutoReq) -> Dict[str, object]:
    assert state is not None
    state.patrol_active = False
    state.auto_explore = req.enabled
    state.behavior_mode = "auto" if req.enabled else "manual"
    state.inspector.person_only_mode = False
    state._auto_state = "FORWARD"
    if not req.enabled:
        await state.send_drive_to_pi(0, 0)
    return {"ok": True, "auto_explore": state.auto_explore, "behavior_mode": state.behavior_mode}


@app.post("/api/mode")
async def api_mode(req: ModeReq) -> Dict[str, object]:
    assert state is not None
    mode = req.mode.strip().lower()
    if mode not in ("manual", "auto", "patrol", "follow", "maintain"):
        raise HTTPException(status_code=400, detail="Invalid behavior mode")
    if req.maintain_dist_m is not None:
        state.maintain_dist_m = max(0.50, min(2.50, float(req.maintain_dist_m)))
    state.patrol_active = (mode == "patrol")
    state.auto_explore = (mode in ("auto", "patrol"))
    state.behavior_mode = mode
    state.inspector.person_only_mode = mode in ("follow", "maintain")
    state._auto_state = "FORWARD"
    if mode not in ("auto", "patrol"):
        state.slam.set_plan_overlay([], None, None)
    if mode == "manual":
        await state.send_drive_to_pi(0, 0)
    return {"ok": True, "behavior_mode": state.behavior_mode, "maintain_dist_m": state.maintain_dist_m}


@app.post("/api/patrol")
async def api_patrol(req: PatrolReq) -> Dict[str, object]:
    assert state is not None
    if req.enabled:
        state.slam.reset()
        state.inspector.clear_events()
        state.mission_start_ts = time.time()
        state.min_clearance_seen_m = None
        state._auto_state = "FORWARD"
        state.behavior_mode = "patrol"
        state.inspector.person_only_mode = False
        state.patrol_company = req.company_name.strip() or "Company Facility Inspection"
        state.patrol_end_ts = time.time() + max(15, min(600, req.duration_sec))
        state._last_patrol_pause_ts = time.time()
        state._patrol_pause_until = 0.0
        state.patrol_active = True
        state.auto_explore = True
    else:
        state.patrol_active = False
        state.auto_explore = False
        state.behavior_mode = "manual"
        await state.send_drive_to_pi(0, 0)
    return {"ok": True, "patrol_active": state.patrol_active}


@app.post("/api/safety")
async def api_safety(req: SafetyReq) -> Dict[str, object]:
    assert state is not None
    state.safety_enabled = req.enabled
    if state._ws is not None:
        try:
            await state._ws.send(json.dumps({"type": "safety", "enabled": req.enabled}))
        except Exception:
            pass
    return {"ok": True, "safety_enabled": state.safety_enabled}


@app.post("/api/lidar_offset")
async def api_lidar_offset(req: LidarOffsetReq) -> Dict[str, object]:
    assert state is not None
    state.lidar_offset_deg = float(req.angle_offset_deg) % 360.0
    if state._ws is not None:
        try:
            await state._ws.send(json.dumps({"type": "lidar_config", "angle_offset_deg": state.lidar_offset_deg}))
        except Exception:
            pass
    return {"ok": True, "lidar_offset_deg": state.lidar_offset_deg}


@app.post("/api/dataset")
def api_dataset(req: DatasetReq) -> Dict[str, object]:
    assert state is not None
    state.inspector.capture_dataset = req.enabled
    return {"ok": True, "dataset_capture": state.inspector.capture_dataset, "dataset_count": state.inspector.dataset_count}


@app.post("/api/record")
def api_record(req: RecordReq) -> Dict[str, object]:
    assert state is not None
    if req.enabled:
        fname = state.inspector.start_recording(RECORDINGS_DIR)
        return {"ok": True, "recording": True, "filename": fname, "url": f"/recordings/{fname}"}
    fname = state.inspector.stop_recording()
    return {
        "ok": True,
        "recording": False,
        "filename": fname,
        "url": f"/recordings/{fname}" if fname else None,
    }


@app.get("/api/recordings")
def api_recordings() -> Dict[str, object]:
    os.makedirs(RECORDINGS_DIR, exist_ok=True)
    files = sorted(
        (f for f in os.listdir(RECORDINGS_DIR) if f.endswith((".mp4", ".avi"))),
        reverse=True,
    )
    return {"files": files}


@app.get("/recordings/{filename}")
def get_recording(filename: str) -> FileResponse:
    safe_name = os.path.basename(filename)
    path = os.path.join(RECORDINGS_DIR, safe_name)
    if not os.path.exists(path):
        raise HTTPException(status_code=404, detail="Recording not found")
    return FileResponse(path, filename=safe_name)


@app.post("/api/pi")
async def api_pi(req: PiConnectReq) -> Dict[str, object]:
    assert state is not None
    raw = req.pi_url.strip()
    if raw.startswith("https://"):
        raw = "wss://" + raw[8:].rstrip("/")
    elif raw.startswith("http://"):
        raw = "ws://" + raw[7:].rstrip("/")
    elif raw and "://" not in raw:
        if ".trycloudflare.com" in raw:
            raw = f"wss://{raw.rstrip('/')}"
        else:
            raw = f"ws://{raw}" if ":" in raw else f"ws://{raw}:8765"
    state.pi_url = raw
    if state._ws is not None:
        try:
            await state._ws.close()
        except Exception:
            pass
    return {"ok": True, "pi_url": state.pi_url}


@app.post("/api/camera")
def api_camera(req: CameraReq) -> Dict[str, object]:
    assert state is not None
    raw = req.camera_url.strip()
    if raw and "://" not in raw:
        raw = f"http://{raw}:8080/video" if ":" not in raw else f"http://{raw}/video"
    if raw and not _is_safe_lan_cam_url(raw):
        raise HTTPException(status_code=400, detail="Camera URL must be a private LAN IP HTTP(S) address")
    state.inspector.set_camera_source(raw)
    return {"ok": True, "camera_url": state.inspector.camera_source}


@app.post("/api/camera/discover")
async def api_camera_discover() -> Dict[str, object]:
    assert state is not None
    found = await asyncio.to_thread(discover_ip_webcam)
    if found:
        state.inspector.set_camera_source(found)
        return {"ok": True, "found": True, "camera_url": found}
    return {"ok": False, "found": False, "camera_url": state.inspector.camera_source}


@app.post("/api/reset")
async def api_reset() -> Dict[str, object]:
    assert state is not None
    state.slam.reset()
    state.inspector.clear_events()
    state.mission_start_ts = time.time()
    state.min_clearance_seen_m = None
    state._auto_state = "FORWARD"
    if state._ws is not None:
        try:
            await state._ws.send(json.dumps({"type": "zero_imu"}))
        except Exception:
            pass
    return {"ok": True}


@app.post("/api/lora_estop")
async def api_lora_estop() -> Dict[str, object]:
    assert state is not None
    state.auto_explore = False
    state.patrol_active = False
    state.behavior_mode = "manual"
    await state.send_drive_to_pi(0, 0)
    lora_sent = state.lora_gw.send_estop()
    return {"ok": True, "lora_sent": lora_sent}


@app.post("/api/report")
def api_report(req: ReportReq) -> Dict[str, object]:
    assert state is not None
    map_png = state.slam.render_png(state.latest_angles, state.latest_ranges)
    out_path = generate_inspection_report(
        output_dir=REPORTS_DIR,
        map_png_bytes=map_png,
        events=state.inspector.get_events(),
        area_m2=state.slam.get_explored_area_m2(),
        distance_m=round(state.slam.total_distance_m, 2),
        scan_count=state.slam.scan_count,
        min_clearance_m=state.min_clearance_seen_m,
        mission_seconds=time.time() - state.mission_start_ts,
        detector_name=state.inspector.detector_name,
        company_name=req.company_name,
    )
    fname = os.path.basename(out_path)
    state.last_report_filename = fname
    return {"ok": True, "filename": fname, "url": f"/reports/{fname}"}


@app.get("/reports/{filename}")
def get_report(filename: str) -> HTMLResponse:
    safe_name = os.path.basename(filename)
    path = os.path.join(REPORTS_DIR, safe_name)
    if not os.path.exists(path):
        raise HTTPException(status_code=404, detail="Report not found")
    with open(path, "r", encoding="utf-8") as f:
        return HTMLResponse(f.read())


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Company Inspection Rover Laptop Base Station")
    parser.add_argument("--pi-ip", type=str, default="roverpi.local", help="Raspberry Pi 3 IP, hostname, or wss:// URL")
    parser.add_argument("--pi-port", type=int, default=8765, help="Raspberry Pi WebSocket port")
    parser.add_argument("--pin", type=str, default="2258", help="4-digit Control PIN for Pi agent")
    parser.add_argument("--lora-port", type=str, default=None, help="Heltec Base LoRa USB serial port (e.g. COM5)")
    parser.add_argument("--phone-url", type=str, default="", help="Phone IP Webcam URL (e.g. http://10.207.239.12:8080/video)")
    parser.add_argument("--host", type=str, default="0.0.0.0", help="Dashboard bind host (0.0.0.0 allows mobile + laptop access)")
    parser.add_argument("--port", type=int, default=8000, help="Dashboard HTTP port")
    parser.add_argument("--simulate", action="store_true", help="Run full simulated rover/LiDAR/camera without hardware")
    return parser.parse_args()


if __name__ == "__main__":
    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    args = parse_args()
    if args.simulate:
        pi_ws = ""
    elif args.pi_ip.startswith(("ws://", "wss://")):
        pi_ws = args.pi_ip
    elif args.pi_ip.startswith(("http://", "https://")):
        pi_ws = ("wss://" + args.pi_ip[8:]) if args.pi_ip.startswith("https://") else ("ws://" + args.pi_ip[7:])
    else:
        pi_ws = f"ws://{args.pi_ip}:{args.pi_port}" if args.pi_ip else ""
    state = RoverStationState(
        pi_url=pi_ws,
        camera_url=args.phone_url,
        simulate=args.simulate,
        lora_port=args.lora_port,
        control_pin=args.pin,
    )
    log.info("Open dashboard on laptop: http://127.0.0.1:%d", args.port)
    uvicorn.run(app, host=args.host, port=args.port, loop="asyncio", log_level="warning")
