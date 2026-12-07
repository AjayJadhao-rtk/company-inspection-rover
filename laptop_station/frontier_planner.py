"""
Frontier-Based Exploration + Costmap A* Path Planner + Pure Pursuit Controller.
Works directly on OccupancyGridSLAM's log-odds grid.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import List, Optional, Set, Tuple

import cv2
import numpy as np


@dataclass
class PlanResult:
    frontier_world: Optional[Tuple[float, float]]
    path_world: List[Tuple[float, float]]
    lookahead_world: Optional[Tuple[float, float]]
    all_explored: bool = False


class FrontierPurePursuitPlanner:
    """Finds best frontier, plans wall-avoiding A* path via distance costmap, and follows via Pure Pursuit."""

    def __init__(
        self,
        downsample: int = 2,
        lethal_radius_m: float = 0.24,
        cost_radius_m: float = 0.78,
        lookahead_m: float = 0.50,
    ) -> None:
        self.downsample = downsample
        self.lethal_radius_m = lethal_radius_m
        self.cost_radius_m = cost_radius_m
        self.lookahead_m = lookahead_m

    def _build_grids(
        self,
        log_odds: np.ndarray,
        resolution_m: float,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
        """Downsample occupancy grid and compute Euclidean distance-to-wall costmap."""
        ds = self.downsample
        h, w = log_odds.shape
        gh, gw = h // ds, w // ds
        trimmed = log_odds[: gh * ds, : gw * ds]
        # Max log-odds in each block preserves thin walls conservatively
        block = trimmed.reshape(gh, ds, gw, ds).max(axis=(1, 3))
        block_min = trimmed.reshape(gh, ds, gw, ds).min(axis=(1, 3))

        prob = 1.0 / (1.0 + np.exp(-block))
        occupied = prob >= 0.60
        explored = (np.abs(block) > 0.35) | (np.abs(block_min) > 0.35)
        free = explored & (~occupied) & (prob < 0.48)
        unknown = ~explored

        plan_res = resolution_m * ds
        # Distance transform expects 0 at obstacles, non-zero elsewhere
        non_occ = (~occupied).astype(np.uint8) * 255
        dist_cells = cv2.distanceTransform(non_occ, cv2.DIST_L2, 3)
        dist_m = dist_cells * plan_res

        # Wall-proximity penalty cost
        cost = np.zeros_like(dist_m, dtype=np.float32)
        near_wall = dist_m < self.cost_radius_m
        cost[near_wall] = ((self.cost_radius_m - dist_m[near_wall]) / self.cost_radius_m) ** 2 * 18.0

        return free, occupied, unknown, dist_m, cost, plan_res

    def find_frontier_candidates(
        self,
        free: np.ndarray,
        unknown: np.ndarray,
        dist_m: np.ndarray,
        rx_g: int,
        ry_g: int,
        plan_res: float,
    ) -> List[Tuple[float, int, int]]:
        """Return candidate frontier goals sorted descending by (size^0.7 / distance)."""
        # 4-neighbor dilation of unknown cells to detect boundary with free cells
        kernel = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.uint8)
        unk_dil = cv2.dilate(unknown.astype(np.uint8), kernel, iterations=1) > 0
        frontier_mask = (free & unk_dil & (dist_m > 0.16)).astype(np.uint8)

        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(frontier_mask, connectivity=8)
        candidates: List[Tuple[float, int, int]] = []

        for cid in range(1, num_labels):
            size = int(stats[cid, cv2.CC_STAT_AREA])
            if size < 2:
                continue
            cx, cy = int(round(centroids[cid][0])), int(round(centroids[cid][1]))
            ys, xs = np.where(labels == cid)
            # Prefer cells in cluster that also satisfy lethal_radius_m clearance
            safe_idx = [i for i in range(len(xs)) if dist_m[ys[i], xs[i]] > self.lethal_radius_m]
            pool = safe_idx if safe_idx else list(range(len(xs)))
            best_idx = min(pool, key=lambda i: (xs[i] - cx) ** 2 + (ys[i] - cy) ** 2)
            gx, gy = int(xs[best_idx]), int(ys[best_idx])

            dist_m_to_robot = max(0.4, math.hypot(gx - rx_g, gy - ry_g) * plan_res)
            score = (size ** 0.7) / dist_m_to_robot
            candidates.append((score, gx, gy))

        candidates.sort(key=lambda item: item[0], reverse=True)
        return candidates

    def plan_astar(
        self,
        free: np.ndarray,
        occupied: np.ndarray,
        dist_m: np.ndarray,
        cost_map: np.ndarray,
        start: Tuple[int, int],
        goal: Tuple[int, int],
    ) -> List[Tuple[int, int]]:
        """8-connected A* prioritizing wall-cleared cells on the costmap."""
        gh, gw = free.shape
        sx, sy = start
        gx, gy = goal
        if not (0 <= sx < gw and 0 <= sy < gh and 0 <= gx < gw and 0 <= gy < gh):
            return []

        # Allow escaping if robot starts close to a wall
        passable = (free | (dist_m > 0.08)) & (~occupied) & (dist_m > self.lethal_radius_m)
        passable[sy, sx] = True
        passable[gy, gx] = True

        # Also unblock immediate 1-cell neighborhood around start if robot is hugging a wall
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                nx, ny = sx + dx, sy + dy
                if 0 <= nx < gw and 0 <= ny < gh and not occupied[ny, nx]:
                    passable[ny, nx] = True

        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
        ]

        open_heap: List[Tuple[float, int, int]] = [(0.0, sx, sy)]
        g_score = {(sx, sy): 0.0}
        came_from: dict[Tuple[int, int], Tuple[int, int]] = {}
        closed: Set[Tuple[int, int]] = set()

        max_expansions = 12000
        expansions = 0

        while open_heap and expansions < max_expansions:
            _, cx, cy = heapq.heappop(open_heap)
            if (cx, cy) in closed:
                continue
            if cx == gx and cy == gy:
                path = [(gx, gy)]
                cur = (gx, gy)
                while cur in came_from:
                    cur = came_from[cur]
                    path.append(cur)
                path.reverse()
                return path

            closed.add((cx, cy))
            expansions += 1
            cur_g = g_score[(cx, cy)]

            for dx, dy, step_len in neighbors:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < gw and 0 <= ny < gh):
                    continue
                if not passable[ny, nx] or (nx, ny) in closed:
                    continue

                tentative_g = cur_g + step_len * (1.0 + float(cost_map[ny, nx]))
                if tentative_g < g_score.get((nx, ny), 1e18):
                    g_score[(nx, ny)] = tentative_g
                    came_from[(nx, ny)] = (cx, cy)
                    h_val = math.hypot(gx - nx, gy - ny)
                    heapq.heappush(open_heap, (tentative_g + h_val, nx, ny))

        return []

    def plan_to_best_frontier(
        self,
        log_odds: np.ndarray,
        resolution_m: float,
        origin_cell: int,
        pose_x: float,
        pose_y: float,
    ) -> PlanResult:
        free, occupied, unknown, dist_m, cost_map, plan_res = self._build_grids(log_odds, resolution_m)

        def w2p(wx: float, wy: float) -> Tuple[int, int]:
            gx = int(round((wx / resolution_m + origin_cell) / self.downsample))
            gy = int(round((origin_cell - wy / resolution_m) / self.downsample))
            return gx, gy

        def p2w(px: int, py: int) -> Tuple[float, float]:
            wx = ((px + 0.5) * self.downsample - origin_cell) * resolution_m
            wy = (origin_cell - (py + 0.5) * self.downsample) * resolution_m
            return round(wx, 3), round(wy, 3)

        sx, sy = w2p(pose_x, pose_y)
        candidates = self.find_frontier_candidates(free, unknown, dist_m, sx, sy, plan_res)
        if not candidates:
            return PlanResult(frontier_world=None, path_world=[], lookahead_world=None, all_explored=True)

        for _, gx, gy in candidates[:6]:
            grid_path = self.plan_astar(free, occupied, dist_m, cost_map, (sx, sy), (gx, gy))
            if len(grid_path) >= 2:
                world_path = [p2w(px, py) for px, py in grid_path]
                return PlanResult(
                    frontier_world=world_path[-1],
                    path_world=world_path,
                    lookahead_world=None,
                    all_explored=False,
                )

        return PlanResult(frontier_world=None, path_world=[], lookahead_world=None, all_explored=False)

    def pure_pursuit_drive(
        self,
        pose_x: float,
        pose_y: float,
        pose_theta: float,
        path_world: List[Tuple[float, float]],
        base_pwm: int = 165,
    ) -> Tuple[Tuple[int, int], Optional[Tuple[float, float]]]:
        """Compute differential-drive (left_pwm, right_pwm) & lookahead point along path."""
        if not path_world:
            return (0, 0), None

        # Pick first path point at or beyond lookahead distance from rover
        lookahead = path_world[-1]
        best_idx = len(path_world) - 1
        closest_idx = 0
        closest_d = 1e9
        for i, (px, py) in enumerate(path_world):
            d = math.hypot(px - pose_x, py - pose_y)
            if d < closest_d:
                closest_d = d
                closest_idx = i

        for i in range(closest_idx, len(path_world)):
            px, py = path_world[i]
            if math.hypot(px - pose_x, py - pose_y) >= self.lookahead_m:
                lookahead = (px, py)
                best_idx = i
                break

        dx = lookahead[0] - pose_x
        dy = lookahead[1] - pose_y
        dist = max(0.05, math.hypot(dx, dy))

        # Transform lookahead into rover's local frame (+x forward, +y left)
        ct = math.cos(pose_theta)
        st = math.sin(pose_theta)
        x_loc = ct * dx + st * dy
        y_loc = -st * dx + ct * dy
        ang_err = math.atan2(y_loc, x_loc)

        # If target is behind or sharply to the side, rotate strongly in place first (4WD skid-steer needs high torque)
        if abs(ang_err) > math.radians(50.0):
            turn_pwm = 245
            if ang_err > 0:
                return (-turn_pwm, turn_pwm), lookahead  # turn left
            return (turn_pwm, -turn_pwm), lookahead      # turn right

        # Pure pursuit curvature: kappa = 2 * y_loc / L^2
        L_eff = max(0.28, dist)
        kappa = (2.0 * y_loc) / (L_eff * L_eff)
        # Positive kappa -> target is to the LEFT -> left wheel slower, right wheel faster
        delta = int(max(-125, min(125, kappa * 0.28 * 250.0)))
        left = max(-250, min(250, base_pwm - delta))
        right = max(-250, min(250, base_pwm + delta))
        return (left, right), lookahead
