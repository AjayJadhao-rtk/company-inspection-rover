"""
2D Occupancy Grid SLAM Mapper for YDLIDAR G2 with Architectural Floorplan Rendering.
Combines motor-command motion prediction with multi-scale correlative scan matching
and produces a clean, CAD-style 2D facility floorplan with metric scale bar.
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np


@dataclass
class Pose2D:
    x: float = 0.0      # meters
    y: float = 0.0      # meters
    theta: float = 0.0  # radians


class OccupancyGridSLAM:
    """Real-time 2D log-odds occupancy grid mapper with clean floorplan rendering."""

    def __init__(
        self,
        size_m: float = 24.0,
        resolution: float = 0.04,
        max_range: float = 10.0,
    ) -> None:
        self.size_m = size_m
        self.resolution = resolution
        self.size_cells = int(size_m / resolution)
        self.origin_cell = self.size_cells // 2
        self.max_range = max_range

        self._lock = threading.RLock()
        self.log_odds = np.zeros((self.size_cells, self.size_cells), dtype=np.float32)
        self.pose = Pose2D(0.0, 0.0, 0.0)
        self.trajectory: List[Tuple[float, float]] = [(0.0, 0.0)]
        self.total_distance_m: float = 0.0
        self.markers: List[Tuple[float, float, str, str]] = []  # (x, y, category, label)
        self.planned_path: List[Tuple[float, float]] = []
        self.frontier_goal: Optional[Tuple[float, float]] = None
        self.lookahead_point: Optional[Tuple[float, float]] = None
        self.scan_count = 0
        self._last_scan_ts: Optional[float] = None
        self._last_imu_yaw_rad: Optional[float] = None
        self._last_enc_l: Optional[int] = None
        self._last_enc_r: Optional[int] = None
        self.ticks_per_meter: float = 1850.0  # Calibrated quadrature ticks per meter for 12V encoder motors

        # Anchor rendering viewport to fixed 12m x 12m window centered at (0,0) so map stays steady on screen
        init_side = min(self.size_cells, int(round(12.0 / self.resolution)))
        self._view_x0 = max(0, self.origin_cell - init_side // 2)
        self._view_y0 = max(0, self.origin_cell - init_side // 2)
        self._view_side = init_side

    def reset(self) -> None:
        with self._lock:
            self.log_odds.fill(0.0)
            self.pose = Pose2D(0.0, 0.0, 0.0)
            self.trajectory = [(0.0, 0.0)]
            self.total_distance_m = 0.0
            self.markers = []
            self.planned_path = []
            self.frontier_goal = None
            self.lookahead_point = None
            self.scan_count = 0
            self._last_scan_ts = None
            self._last_imu_yaw_rad = None
            self._last_enc_l = None
            self._last_enc_r = None
            init_side = min(self.size_cells, int(round(12.0 / self.resolution)))
            self._view_x0 = max(0, self.origin_cell - init_side // 2)
            self._view_y0 = max(0, self.origin_cell - init_side // 2)
            self._view_side = init_side

    def set_plan_overlay(
        self,
        path: List[Tuple[float, float]],
        goal: Optional[Tuple[float, float]],
        lookahead: Optional[Tuple[float, float]],
    ) -> None:
        with self._lock:
            self.planned_path = list(path)
            self.frontier_goal = goal
            self.lookahead_point = lookahead

    def get_grid_snapshot(self) -> Tuple[np.ndarray, float, int, Pose2D]:
        with self._lock:
            return self.log_odds.copy(), self.resolution, self.origin_cell, Pose2D(self.pose.x, self.pose.y, self.pose.theta)

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        gx = int(round(x / self.resolution)) + self.origin_cell
        gy = self.origin_cell - int(round(y / self.resolution))
        return gx, gy

    def _predict_motion(
        self,
        left_pwm: int,
        right_pwm: int,
        dt: float,
        imu_yaw_deg: Optional[float] = None,
        enc_l: Optional[int] = None,
        enc_r: Optional[int] = None,
    ) -> Pose2D:
        dt = max(0.0, min(dt, 0.5))
        dtheta_imu: Optional[float] = None
        if imu_yaw_deg is not None:
            yaw_rad = math.radians(imu_yaw_deg)
            if self._last_imu_yaw_rad is not None:
                dtheta_imu = math.atan2(
                    math.sin(yaw_rad - self._last_imu_yaw_rad),
                    math.cos(yaw_rad - self._last_imu_yaw_rad),
                )
            self._last_imu_yaw_rad = yaw_rad

        # Prefer real 12V quadrature encoder odometry when encoder ticks are active
        if enc_l is not None and enc_r is not None and (enc_l != 0 or enc_r != 0):
            if self._last_enc_l is None or self._last_enc_r is None:
                self._last_enc_l = enc_l
                self._last_enc_r = enc_r
                return Pose2D(self.pose.x, self.pose.y, self.pose.theta + (dtheta_imu or 0.0))
            dl_ticks = enc_l - self._last_enc_l
            dr_ticks = enc_r - self._last_enc_r
            self._last_enc_l = enc_l
            self._last_enc_r = enc_r
            # Guard against Arduino reboot/Z reset causing huge jump
            if abs(dl_ticks) > 3000 or abs(dr_ticks) > 3000:
                return Pose2D(self.pose.x, self.pose.y, self.pose.theta + (dtheta_imu or 0.0))
            dist_l = dl_ticks / self.ticks_per_meter
            dist_r = dr_ticks / self.ticks_per_meter
            ds = 0.5 * (dist_l + dist_r)
            dtheta = dtheta_imu if dtheta_imu is not None else ((dist_r - dist_l) / 0.24)
            theta_mid = self.pose.theta + 0.5 * dtheta
            return Pose2D(
                x=self.pose.x + ds * math.cos(theta_mid),
                y=self.pose.y + ds * math.sin(theta_mid),
                theta=self.pose.theta + dtheta,
            )

        if abs(left_pwm) < 15 and abs(right_pwm) < 15:
            dtheta_only = dtheta_imu if dtheta_imu is not None else 0.0
            return Pose2D(self.pose.x, self.pose.y, self.pose.theta + dtheta_only)

        v_left = (left_pwm / 255.0) * 0.42
        v_right = (right_pwm / 255.0) * 0.42
        v = 0.5 * (v_left + v_right)
        dtheta = dtheta_imu if dtheta_imu is not None else ((v_right - v_left) / 0.24) * dt

        theta_mid = self.pose.theta + 0.5 * dtheta
        return Pose2D(
            x=self.pose.x + v * math.cos(theta_mid) * dt,
            y=self.pose.y + v * math.sin(theta_mid) * dt,
            theta=self.pose.theta + dtheta,
        )

    def _build_score_field(self) -> np.ndarray:
        """Create a smooth wall-likelihood field so sub-cell rounding never breaks matching."""
        occ = np.clip(self.log_odds, 0.0, 4.0)
        occ_blur = cv2.GaussianBlur(occ, (5, 5), 0.9)
        free_pen = np.where(self.log_odds < -0.6, -1.2, 0.0).astype(np.float32)
        return np.where(occ_blur > 0.15, occ_blur, free_pen)

    def _score_pose(
        self,
        pose: Pose2D,
        angles: np.ndarray,
        ranges: np.ndarray,
        score_field: Optional[np.ndarray] = None,
    ) -> float:
        wx = pose.x + ranges * np.cos(pose.theta + angles)
        wy = pose.y + ranges * np.sin(pose.theta + angles)
        gx = np.rint(wx / self.resolution).astype(np.int32) + self.origin_cell
        gy = self.origin_cell - np.rint(wy / self.resolution).astype(np.int32)

        valid = (gx >= 0) & (gx < self.size_cells) & (gy >= 0) & (gy < self.size_cells)
        if not np.any(valid):
            return -1e9
        field = score_field if score_field is not None else self.log_odds
        return float(np.sum(field[gy[valid], gx[valid]]))

    def _score_candidates(
        self,
        xs: np.ndarray,
        ys: np.ndarray,
        thetas: np.ndarray,
        angles: np.ndarray,
        ranges: np.ndarray,
        field: np.ndarray,
    ) -> np.ndarray:
        """Vectorized evaluation of N candidate poses against blurred occupancy field."""
        ang_mat = thetas[:, None] + angles[None, :]
        wx = xs[:, None] + ranges[None, :] * np.cos(ang_mat)
        wy = ys[:, None] + ranges[None, :] * np.sin(ang_mat)
        gx = np.rint(wx / self.resolution).astype(np.int32) + self.origin_cell
        gy = self.origin_cell - np.rint(wy / self.resolution).astype(np.int32)

        valid = (gx >= 0) & (gx < self.size_cells) & (gy >= 0) & (gy < self.size_cells)
        gx_c = np.clip(gx, 0, self.size_cells - 1)
        gy_c = np.clip(gy, 0, self.size_cells - 1)
        vals = np.where(valid, field[gy_c, gx_c], -0.5)
        return np.sum(vals, axis=1)

    def _match_scan(
        self,
        prior: Pose2D,
        angles: np.ndarray,
        ranges: np.ndarray,
        is_moving: bool,
    ) -> Pose2D:
        # Stabilize initial map before allowing motion updates
        if self.scan_count < 4 or len(angles) == 0:
            return self.pose

        step = max(1, len(angles) // 110)
        a_sub = angles[::step]
        r_sub = ranges[::step]
        field = self._build_score_field()

        stationary_score = self._score_pose(self.pose, a_sub, r_sub, field)
        best_pose = self.pose
        best_score = stationary_score

        # Search around current pose and motion/IMU prior (tracks both driving & carrying)
        centers = [self.pose]
        if (
            is_moving
            or abs(prior.theta - self.pose.theta) > 0.01
            or math.hypot(prior.x - self.pose.x, prior.y - self.pose.y) > 0.01
        ):
            centers.append(prior)

        dxs = np.array((-0.18, -0.09, 0.0, 0.09, 0.18), dtype=np.float32)
        dys = np.array((-0.18, -0.09, 0.0, 0.09, 0.18), dtype=np.float32)
        dthetas = np.array((-0.42, -0.28, -0.15, -0.06, 0.0, 0.06, 0.15, 0.28, 0.42), dtype=np.float32)

        cand_x, cand_y, cand_t = [], [], []
        for c in centers:
            gt, gx, gy = np.meshgrid(c.theta + dthetas, c.x + dxs, c.y + dys, indexing="ij")
            cand_t.append(gt.ravel())
            cand_x.append(gx.ravel())
            cand_y.append(gy.ravel())

        xs_arr = np.concatenate(cand_x)
        ys_arr = np.concatenate(cand_y)
        ts_arr = np.concatenate(cand_t)
        scores = self._score_candidates(xs_arr, ys_arr, ts_arr, a_sub, r_sub, field)
        idx = int(np.argmax(scores))
        if float(scores[idx]) > best_score:
            best_score = float(scores[idx])
            best_pose = Pose2D(float(xs_arr[idx]), float(ys_arr[idx]), float(ts_arr[idx]))

        # Fine 2cm / 0.015rad refinement around best match
        fdxs = np.array((-0.04, -0.02, 0.0, 0.02, 0.04), dtype=np.float32)
        fdys = np.array((-0.04, -0.02, 0.0, 0.02, 0.04), dtype=np.float32)
        fdts = np.array((-0.04, -0.02, 0.0, 0.02, 0.04), dtype=np.float32)
        gt, gx, gy = np.meshgrid(best_pose.theta + fdts, best_pose.x + fdxs, best_pose.y + fdys, indexing="ij")
        fscores = self._score_candidates(gx.ravel(), gy.ravel(), gt.ravel(), a_sub, r_sub, field)
        fidx = int(np.argmax(fscores))
        if float(fscores[fidx]) > best_score:
            best_score = float(fscores[fidx])
            best_pose = Pose2D(float(gx.ravel()[fidx]), float(gy.ravel()[fidx]), float(gt.ravel()[fidx]))

        # Require meaningful LiDAR improvement over staying still (stops box-spin drift)
        min_gain = max(1.5, 0.02 * len(a_sub))
        if best_score <= stationary_score + min_gain:
            return self.pose

        return best_pose

    def update(
        self,
        angles: List[float],
        ranges: List[float],
        left_pwm: int = 0,
        right_pwm: int = 0,
        timestamp: Optional[float] = None,
        imu_yaw_deg: Optional[float] = None,
        enc_l: Optional[int] = None,
        enc_r: Optional[int] = None,
    ) -> Pose2D:
        if not angles or not ranges:
            return self.get_pose()

        a_arr = np.asarray(angles, dtype=np.float32)
        r_arr = np.asarray(ranges, dtype=np.float32)
        valid = (r_arr > 0.18) & (r_arr < self.max_range)
        a_arr = a_arr[valid]
        r_arr = r_arr[valid]
        if len(a_arr) == 0:
            return self.get_pose()

        is_moving = abs(left_pwm) >= 15 or abs(right_pwm) >= 15

        with self._lock:
            dt = (
                0.1
                if self._last_scan_ts is None or timestamp is None
                else max(0.01, timestamp - self._last_scan_ts)
            )
            self._last_scan_ts = timestamp

            prior = self._predict_motion(
                left_pwm,
                right_pwm,
                dt,
                imu_yaw_deg=imu_yaw_deg,
                enc_l=enc_l,
                enc_r=enc_r,
            )
            pose = self._match_scan(prior, a_arr, r_arr, is_moving=is_moving)
            actually_moved = (
                math.hypot(pose.x - self.pose.x, pose.y - self.pose.y) > 0.005
                or abs(pose.theta - self.pose.theta) > 0.005
            )
            self.pose = pose
            self.scan_count += 1

            last_x, last_y = self.trajectory[-1]
            step_dist = math.hypot(pose.x - last_x, pose.y - last_y)
            if step_dist > 0.05:
                self.total_distance_m += step_dist
                self.trajectory.append((pose.x, pose.y))

            rx, ry = self.world_to_grid(pose.x, pose.y)
            if not (0 <= rx < self.size_cells and 0 <= ry < self.size_cells):
                return Pose2D(pose.x, pose.y, pose.theta)

            wx = pose.x + r_arr * np.cos(pose.theta + a_arr)
            wy = pose.y + r_arr * np.sin(pose.theta + a_arr)
            hx = np.rint(wx / self.resolution).astype(np.int32) + self.origin_cell
            hy = self.origin_cell - np.rint(wy / self.resolution).astype(np.int32)

            free_mask = np.zeros_like(self.log_odds, dtype=np.uint8)
            for end_x, end_y in zip(hx.tolist(), hy.tolist()):
                if 0 <= end_x < self.size_cells and 0 <= end_y < self.size_cells:
                    cv2.line(free_mask, (rx, ry), (end_x, end_y), 1, thickness=1)

            in_bounds = (hx >= 0) & (hx < self.size_cells) & (hy >= 0) & (hy < self.size_cells)
            hx_v = hx[in_bounds]
            hy_v = hy[in_bounds]
            free_mask[hy_v, hx_v] = 0

            # Protect confirmed walls (>= 1.8) from accidental erasure while still clearing open space
            free_step = 0.28 if (actually_moved or self.scan_count <= 5) else 0.08
            hit_step = 0.85 if (actually_moved or self.scan_count <= 5) else 0.20

            free_cells = free_mask == 1
            soft_cells = free_cells & (self.log_odds < 1.8)
            confirmed_walls = free_cells & (self.log_odds >= 1.8)
            self.log_odds[soft_cells] -= free_step
            self.log_odds[confirmed_walls] -= 0.015
            self.log_odds[hy_v, hx_v] += hit_step
            np.clip(self.log_odds, -5.0, 12.0, out=self.log_odds)

            return Pose2D(pose.x, pose.y, pose.theta)

    def add_marker(self, category: str, label: str) -> Tuple[float, float]:
        with self._lock:
            x, y = self.pose.x, self.pose.y
            self.markers.append((x, y, category, label))
            return x, y

    def get_pose(self) -> Pose2D:
        with self._lock:
            return Pose2D(self.pose.x, self.pose.y, self.pose.theta)

    def get_explored_area_m2(self) -> float:
        with self._lock:
            explored_cells = int(np.sum(np.abs(self.log_odds) > 0.35))
            return round(explored_cells * (self.resolution ** 2), 2)

    def get_unexplored_bias_angle(self) -> Optional[float]:
        """Suggest a relative heading angle toward nearby unexplored frontier cells."""
        with self._lock:
            explored = np.abs(self.log_odds) > 0.35
            if np.sum(explored) < 50:
                return None
            # Sample 12 candidate angles around rover and check unexplored cells 1.2m-2.5m ahead
            best_ang = None
            best_unknown = -1
            for deg in range(-150, 180, 30):
                rel = math.radians(deg)
                ang = self.pose.theta + rel
                unknown_hits = 0
                for d in (1.0, 1.5, 2.0, 2.5):
                    gx, gy = self.world_to_grid(
                        self.pose.x + d * math.cos(ang),
                        self.pose.y + d * math.sin(ang),
                    )
                    if 0 <= gx < self.size_cells and 0 <= gy < self.size_cells:
                        if self.log_odds[gy, gx] > 0.8:
                            break  # wall blocks frontier
                        if abs(self.log_odds[gy, gx]) <= 0.35:
                            unknown_hits += 1
                if unknown_hits > best_unknown:
                    best_unknown = unknown_hits
                    best_ang = rel
            return best_ang if best_unknown > 0 else None

    def render_png(
        self,
        live_angles: Optional[List[float]] = None,
        live_ranges: Optional[List[float]] = None,
    ) -> bytes:
        with self._lock:
            prob = 1.0 / (1.0 + np.exp(-self.log_odds))
            explored = np.abs(self.log_odds) > 0.35
            free = explored & (prob < 0.44)
            occupied = (prob >= 0.62)

            # Remove isolated 1-pixel noise speckles from walls
            occ_u8 = occupied.astype(np.uint8)
            kernel = np.ones((2, 2), dtype=np.uint8)
            occ_clean = cv2.dilate(occ_u8, kernel, iterations=1)

            # Keep a world-anchored viewport that only expands when walls/rover approach edges
            rx, ry = self.world_to_grid(self.pose.x, self.pose.y)
            ys, xs = np.where(explored | (occ_clean > 0))
            if len(xs) > 10:
                margin = int(0.8 / self.resolution)
                req_x0 = max(0, min(self._view_x0, min(int(xs.min()), rx) - margin))
                req_x1 = min(self.size_cells, max(self._view_x0 + self._view_side, max(int(xs.max()), rx) + margin))
                req_y0 = max(0, min(self._view_y0, min(int(ys.min()), ry) - margin))
                req_y1 = min(self.size_cells, max(self._view_y0 + self._view_side, max(int(ys.max()), ry) + margin))
                side = max(self._view_side, req_x1 - req_x0, req_y1 - req_y0)
                side = min(self.size_cells, side)
                self._view_x0 = max(0, min(self.size_cells - side, req_x0))
                self._view_y0 = max(0, min(self.size_cells - side, req_y0))
                self._view_side = side

            x0 = self._view_x0
            y0 = self._view_y0
            x1 = min(self.size_cells, x0 + self._view_side)
            y1 = min(self.size_cells, y0 + self._view_side)

            crop_w = max(1, x1 - x0)
            crop_h = max(1, y1 - y0)

            # Build crisp architectural floorplan canvas on cropped region
            # Unexplored = cool slate (#131b2b), Floor = crisp off-white (#eef2f7), Walls = deep navy (#0f172a)
            base = np.full((crop_h, crop_w, 3), (43, 27, 19), dtype=np.uint8)
            free_c = free[y0:y1, x0:x1]
            occ_c = occ_clean[y0:y1, x0:x1] > 0

            # Smooth floor holes slightly for clean architectural look
            free_smooth = cv2.morphologyEx(
                free_c.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), dtype=np.uint8)
            ) > 0
            base[free_smooth] = (244, 240, 234)  # crisp light floor (BGR)
            base[occ_c] = (42, 23, 15)           # solid dark walls

            out_size = 760
            canvas = cv2.resize(base, (out_size, out_size), interpolation=cv2.INTER_NEAREST)
            scale = out_size / float(crop_w)

            def to_px(wx: float, wy: float) -> Tuple[int, int]:
                gx, gy = self.world_to_grid(wx, wy)
                return int(round((gx - x0) * scale)), int(round((gy - y0) * scale))

            # Draw crisp 1-meter architectural grid
            step_m = 1.0
            min_wx = (x0 - self.origin_cell) * self.resolution
            max_wx = (x1 - self.origin_cell) * self.resolution
            min_wy = (self.origin_cell - y1) * self.resolution
            max_wy = (self.origin_cell - y0) * self.resolution

            gx_start = math.floor(min_wx / step_m) * step_m
            wx_cur = gx_start
            while wx_cur <= max_wx:
                px_x, _ = to_px(wx_cur, 0.0)
                if 0 <= px_x < out_size:
                    cv2.line(canvas, (px_x, 0), (px_x, out_size), (65, 52, 42), 1, cv2.LINE_AA)
                wx_cur += step_m

            gy_start = math.floor(min_wy / step_m) * step_m
            wy_cur = gy_start
            while wy_cur <= max_wy:
                _, px_y = to_px(0.0, wy_cur)
                if 0 <= px_y < out_size:
                    cv2.line(canvas, (0, px_y), (out_size, px_y), (65, 52, 42), 1, cv2.LINE_AA)
                wy_cur += step_m

            # Re-draw crisp anti-aliased wall edges over grid
            occ_resized = cv2.resize(
                occ_c.astype(np.uint8) * 255, (out_size, out_size), interpolation=cv2.INTER_LINEAR
            )
            canvas[occ_resized > 110] = (38, 22, 12)
            # Highlight wall borders in subtle steel-blue for blueprint sharpness
            edges = cv2.Canny(occ_resized, 80, 180)
            canvas[edges > 0] = (180, 130, 70)

            # Draw translucent live LiDAR scan polygon & hit points
            rx_px, ry_px = to_px(self.pose.x, self.pose.y)
            if live_angles and live_ranges:
                poly_pts = []
                hit_pts = []
                for a, r in zip(live_angles, live_ranges):
                    if 0.15 < r < self.max_range:
                        wx = self.pose.x + r * math.cos(self.pose.theta + a)
                        wy = self.pose.y + r * math.sin(self.pose.theta + a)
                        pt = to_px(wx, wy)
                        poly_pts.append((a, pt))
                        hit_pts.append(pt)
                if len(poly_pts) >= 3:
                    poly_pts.sort(key=lambda item: item[0])
                    pts_arr = np.array([p[1] for p in poly_pts], dtype=np.int32)
                    overlay = canvas.copy()
                    cv2.fillPoly(overlay, [pts_arr], (255, 225, 160))
                    cv2.addWeighted(overlay, 0.14, canvas, 0.86, 0, canvas)
                for pt in hit_pts:
                    if 0 <= pt[0] < out_size and 0 <= pt[1] < out_size:
                        cv2.circle(canvas, pt, 2, (0, 210, 255), -1, cv2.LINE_AA)

            # Draw smooth rover trajectory path
            if len(self.trajectory) >= 2:
                traj_px = [to_px(px, py) for px, py in self.trajectory]
                for i in range(1, len(traj_px)):
                    cv2.line(canvas, traj_px[i - 1], traj_px[i], (235, 130, 20), 2, cv2.LINE_AA)
                # Start pin
                cv2.circle(canvas, traj_px[0], 5, (180, 180, 180), -1, cv2.LINE_AA)
                cv2.putText(canvas, "START", (traj_px[0][0] + 7, traj_px[0][1] + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (180, 180, 180), 1, cv2.LINE_AA)

            # Draw Frontier A* Planned Path & Pure Pursuit Lookahead
            if len(self.planned_path) >= 2:
                path_px = [to_px(px, py) for px, py in self.planned_path]
                for i in range(1, len(path_px)):
                    cv2.line(canvas, path_px[i - 1], path_px[i], (220, 60, 220), 2, cv2.LINE_AA)
            if self.frontier_goal is not None:
                fgx, fgy = to_px(self.frontier_goal[0], self.frontier_goal[1])
                if 0 <= fgx < out_size and 0 <= fgy < out_size:
                    cv2.circle(canvas, (fgx, fgy), 8, (0, 215, 255), 2, cv2.LINE_AA)
                    cv2.putText(canvas, "FRONTIER", (fgx + 10, fgy + 4),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 215, 255), 1, cv2.LINE_AA)
            if self.lookahead_point is not None:
                lpx, lpy = to_px(self.lookahead_point[0], self.lookahead_point[1])
                if 0 <= lpx < out_size and 0 <= lpy < out_size:
                    cv2.circle(canvas, (lpx, lpy), 6, (255, 255, 0), 2, cv2.LINE_AA)

            # Draw numbered inspection markers
            for idx, (mx, my, cat, _) in enumerate(self.markers, start=1):
                mpx, mpy = to_px(mx, my)
                if 0 <= mpx < out_size and 0 <= mpy < out_size:
                    color = (0, 155, 255) if cat == "Person" else (40, 195, 80) if cat == "Machine" else (55, 55, 240)
                    cv2.circle(canvas, (mpx, mpy), 9, color, -1, cv2.LINE_AA)
                    cv2.circle(canvas, (mpx, mpy), 9, (255, 255, 255), 1, cv2.LINE_AA)
                    cv2.putText(canvas, str(idx), (mpx - 4, mpy + 4),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)

            # Draw rover footprint + heading arrow
            cv2.circle(canvas, (rx_px, ry_px), 10, (16, 185, 129), -1, cv2.LINE_AA)
            cv2.circle(canvas, (rx_px, ry_px), 11, (255, 255, 255), 2, cv2.LINE_AA)
            hx_px = int(round(rx_px + 20 * math.cos(self.pose.theta)))
            hy_px = int(round(ry_px - 20 * math.sin(self.pose.theta)))
            cv2.arrowedLine(canvas, (rx_px, ry_px), (hx_px, hy_px), (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.38)

            # HUD: Scale bar (1 meter) + Area info
            bar_px = max(20, int(round((1.0 / self.resolution) * scale)))
            bx0, by0 = 20, out_size - 24
            cv2.rectangle(canvas, (12, out_size - 52), (max(210, 38 + bar_px), out_size - 10), (18, 24, 38), -1)
            cv2.line(canvas, (bx0, by0), (bx0 + bar_px, by0), (240, 240, 240), 3)
            cv2.line(canvas, (bx0, by0 - 5), (bx0, by0 + 5), (240, 240, 240), 2)
            cv2.line(canvas, (bx0 + bar_px, by0 - 5), (bx0 + bar_px, by0 + 5), (240, 240, 240), 2)
            cv2.putText(canvas, "1.0 m", (bx0 + bar_px + 8, by0 + 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 235, 245), 1, cv2.LINE_AA)
            cv2.putText(canvas, f"Mapped: {self.get_explored_area_m2():.1f} m2 | Grid: 1.0 m",
                        (bx0, by0 - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (160, 185, 220), 1, cv2.LINE_AA)

            # Top-right Legend badge
            cv2.rectangle(canvas, (out_size - 210, 10), (out_size - 10, 82), (18, 24, 38), -1)
            cv2.putText(canvas, "FACILITY 2D FLOORPLAN", (out_size - 200, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 230, 245), 1, cv2.LINE_AA)
            cv2.circle(canvas, (out_size - 194, 44), 4, (0, 210, 255), -1)
            cv2.putText(canvas, "Live LiDAR", (out_size - 184, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (200, 210, 225), 1)
            cv2.circle(canvas, (out_size - 110, 44), 4, (235, 130, 20), -1)
            cv2.putText(canvas, "Rover Path", (out_size - 100, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (200, 210, 225), 1)
            cv2.circle(canvas, (out_size - 194, 65), 4, (40, 195, 80), -1)
            cv2.putText(canvas, "Machine", (out_size - 184, 69), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (200, 210, 225), 1)
            cv2.circle(canvas, (out_size - 110, 65), 4, (55, 55, 240), -1)
            cv2.putText(canvas, "Hazard", (out_size - 100, 69), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (200, 210, 225), 1)

            ok, buf = cv2.imencode(".png", canvas)
            return buf.tobytes() if ok else b""
