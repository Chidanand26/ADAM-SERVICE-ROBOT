#!/usr/bin/env python3
"""Lightweight pure-NumPy 2D correlative scan matcher for AMCL auto-localization.

Scores a live LaserScan against an OccupancyGrid (or disk PGM/YAML map) using
a chamfer distance likelihood field — zero extra dependencies beyond NumPy
and Pillow, fast enough to run on a Raspberry Pi 5 in under ~1 second globally
and ~0.1 seconds locally.
"""

from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PIL import Image
import yaml

# URDF base_footprint -> laser_frame X offset (metres)
DEFAULT_LASER_OFFSET_X = 0.180


def _chamfer_distance_m(occ: np.ndarray, resolution: float, max_dist_m: float = 1.0) -> np.ndarray:
    """Fast bounded 8-connected chamfer distance (metres) to nearest occupied cell."""
    h, w = occ.shape
    max_cells = max(1, int(math.ceil(max_dist_m / resolution)))
    big = float(max_cells + 2)
    dist = np.where(occ, 0.0, big).astype(np.float32)
    diag = np.float32(1.41421356)
    pad = np.full((h + 2, w + 2), big, dtype=np.float32)

    for _ in range(max_cells):
        pad[1:-1, 1:-1] = dist
        prev = dist.copy()
        np.minimum(dist, pad[0:-2, 1:-1] + 1.0, out=dist)
        np.minimum(dist, pad[2:, 1:-1] + 1.0, out=dist)
        np.minimum(dist, pad[1:-1, 0:-2] + 1.0, out=dist)
        np.minimum(dist, pad[1:-1, 2:] + 1.0, out=dist)
        np.minimum(dist, pad[0:-2, 0:-2] + diag, out=dist)
        np.minimum(dist, pad[0:-2, 2:] + diag, out=dist)
        np.minimum(dist, pad[2:, 0:-2] + diag, out=dist)
        np.minimum(dist, pad[2:, 2:] + diag, out=dist)
        if np.array_equal(dist, prev):
            break

    return np.minimum(dist * np.float32(resolution), np.float32(max_dist_m))


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def extract_scan_xy(
    scan: Dict[str, Any],
    max_beams: int = 120,
    min_range: float = 0.15,
    max_range: float = 10.0,
    laser_offset_x: float = DEFAULT_LASER_OFFSET_X,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return valid scan hit coordinates (bx, by) in base_footprint frame."""
    ranges = np.asarray(scan['ranges'], dtype=np.float32)
    if ranges.size == 0:
        return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32)
    angle_min = float(scan['angle_min'])
    angle_inc = float(scan['angle_increment'])
    r_lo = max(min_range, float(scan.get('range_min', 0.0)))
    r_hi = min(max_range, float(scan.get('range_max', 12.0)))

    angs = angle_min + np.arange(ranges.size, dtype=np.float32) * angle_inc
    valid = np.isfinite(ranges) & (ranges >= r_lo) & (ranges <= r_hi)
    r_v = ranges[valid]
    a_v = angs[valid]
    if r_v.size == 0:
        return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32)
    if r_v.size > max_beams:
        idx = np.linspace(0, r_v.size - 1, max_beams, dtype=np.int32)
        r_v = r_v[idx]
        a_v = a_v[idx]

    bx = np.float32(laser_offset_x) + r_v * np.cos(a_v)
    by = r_v * np.sin(a_v)
    return bx, by


class MapMatcher:
    """Precomputed distance & likelihood fields for one OccupancyGrid snapshot."""

    def __init__(self, grid: np.ndarray, resolution: float, origin_x: float, origin_y: float):
        # grid shape (H, W), row 0 = origin_y (standard ROS OccupancyGrid layout)
        self.h, self.w = grid.shape
        self.res = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.free = (grid >= 0) & (grid < 50)
        self.occ = grid >= 50
        self.dist = _chamfer_distance_m(self.occ, self.res, max_dist_m=1.0)
        self.free_safe = self.free & (self.dist >= 0.14)
        if not np.any(self.free_safe):
            self.free_safe = self.free
        # Smooth likelihood for coarse search, sharper for fine lock-in
        self.coarse_score = np.exp(-0.5 * (self.dist / 0.25) ** 2).astype(np.float32)
        self.fine_score = np.exp(-0.5 * (self.dist / 0.08) ** 2).astype(np.float32)
        self.hit_mask = (self.dist <= 0.15).astype(np.float32)

    @classmethod
    def from_yaml(cls, yaml_path: Path) -> 'MapMatcher':
        meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
        img_rel = meta['image']
        img_path = Path(img_rel) if Path(img_rel).is_absolute() else (yaml_path.parent / img_rel)
        arr = np.asarray(Image.open(img_path).convert('L'), dtype=np.uint8)
        # Flip vertically so row 0 is bottom/origin_y, matching ROS OccupancyGrid
        arr = np.flipud(arr)
        grid = np.full(arr.shape, -1, dtype=np.int8)
        grid[arr > 230] = 0
        grid[arr < 180] = 100
        origin = meta.get('origin', [0.0, 0.0, 0.0])
        return cls(grid, float(meta.get('resolution', 0.05)), float(origin[0]), float(origin[1]))

    def _score_yaw_cells(
        self,
        bx: np.ndarray,
        by: np.ndarray,
        yaw: float,
        rows: np.ndarray,
        cols: np.ndarray,
        field: np.ndarray,
        chunk: int = 512,
    ) -> np.ndarray:
        """Vectorized mean likelihood score for candidate (rows, cols) at one yaw."""
        c = math.cos(yaw)
        s = math.sin(yaw)
        dr = np.rint((bx * s + by * c) / self.res).astype(np.int32)
        dc = np.rint((bx * c - by * s) / self.res).astype(np.int32)
        out = np.empty(rows.size, dtype=np.float32)
        h, w = self.h, self.w

        for start in range(0, rows.size, chunk):
            end = min(rows.size, start + chunk)
            rr = rows[start:end, None] + dr[None, :]
            cc = cols[start:end, None] + dc[None, :]
            inside = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
            rr_c = np.clip(rr, 0, h - 1)
            cc_c = np.clip(cc, 0, w - 1)
            vals = field[rr_c, cc_c] * inside
            out[start:end] = vals.mean(axis=1)
        return out

    def _hit_rate(self, bx: np.ndarray, by: np.ndarray, x: float, y: float, yaw: float) -> float:
        c = math.cos(yaw)
        s = math.sin(yaw)
        wx = x + bx * c - by * s
        wy = y + bx * s + by * c
        cc = np.floor((wx - self.origin_x) / self.res).astype(np.int32)
        rr = np.floor((wy - self.origin_y) / self.res).astype(np.int32)
        inside = (rr >= 0) & (rr < self.h) & (cc >= 0) & (cc < self.w)
        if not np.any(inside):
            return 0.0
        hits = self.hit_mask[rr[inside], cc[inside]]
        return float(hits.sum() / bx.size)

    def _cell_to_xy(self, r: int, c: int) -> Tuple[float, float]:
        return (
            self.origin_x + (c + 0.5) * self.res,
            self.origin_y + (r + 0.5) * self.res,
        )

    def match_local(
        self,
        scan: Dict[str, Any],
        x0: float,
        y0: float,
        yaw0: float,
        radius_m: float = 1.2,
        yaw_window_deg: float = 50.0,
        laser_offset_x: float = DEFAULT_LASER_OFFSET_X,
    ) -> Dict[str, Any]:
        t0 = time.monotonic()
        bx_c, by_c = extract_scan_xy(scan, max_beams=90, laser_offset_x=laser_offset_x)
        bx_f, by_f = extract_scan_xy(scan, max_beams=180, laser_offset_x=laser_offset_x)
        if bx_c.size < 12:
            raise ValueError('Not enough valid LiDAR beams for scan matching.')

        r0 = int(math.floor((y0 - self.origin_y) / self.res))
        c0 = int(math.floor((x0 - self.origin_x) / self.res))
        rad_cells = max(1, int(math.ceil(radius_m / self.res)))

        r_lo, r_hi = max(0, r0 - rad_cells), min(self.h, r0 + rad_cells + 1)
        c_lo, c_hi = max(0, c0 - rad_cells), min(self.w, c0 + rad_cells + 1)
        if r_lo >= r_hi or c_lo >= c_hi:
            raise ValueError('Starting pose is outside the map bounds.')

        # Coarse grid (step 2 cells = 0.10 m when radius >= 0.4 m)
        step = 2 if rad_cells >= 8 else 1
        sub = self.free_safe[r_lo:r_hi:step, c_lo:c_hi:step]
        sr, sc = np.nonzero(sub)
        rows = r_lo + sr * step
        cols = c_lo + sc * step
        if rows.size == 0:
            sub = self.free[r_lo:r_hi, c_lo:c_hi]
            sr, sc = np.nonzero(sub)
            rows = r_lo + sr
            cols = c_lo + sc
        if rows.size == 0:
            raise ValueError('No free floor cells found near that position.')
        keep = ((rows - r0) ** 2 + (cols - c0) ** 2) <= rad_cells ** 2
        if np.any(keep):
            rows, cols = rows[keep], cols[keep]

        yw = math.radians(yaw_window_deg)
        coarse_yaws = np.arange(yaw0 - yw, yaw0 + yw + 1e-6, math.radians(5.0))
        peaks: List[Tuple[float, int, int, float]] = []
        for yaw in coarse_yaws:
            scores = self._score_yaw_cells(bx_c, by_c, float(yaw), rows, cols, self.coarse_score)
            k = min(3, scores.size)
            top = np.argpartition(scores, -k)[-k:]
            for idx in top:
                peaks.append((float(scores[idx]), int(rows[idx]), int(cols[idx]), float(yaw)))
        peaks.sort(key=lambda item: item[0], reverse=True)

        # Keep up to 5 distinct coarse peaks for fine refinement
        chosen: List[Tuple[int, int, float]] = []
        for _, pr, pc, pyaw in peaks:
            if all(
                math.hypot((pr - qr) * self.res, (pc - qc) * self.res) > 0.20
                or abs(_wrap_angle(pyaw - qyaw)) > math.radians(15.0)
                for qr, qc, qyaw in chosen
            ):
                chosen.append((pr, pc, pyaw))
            if len(chosen) >= 5:
                break

        best, runner_up = self._refine_peaks(bx_f, by_f, chosen)
        x, y, yaw, score = best
        hit_rate = self._hit_rate(bx_f, by_f, x, y, yaw)
        ambiguous = bool(runner_up is not None and runner_up[3] >= 0.92 * score)
        return {
            'x': round(x, 3),
            'y': round(y, 3),
            'theta': round(_wrap_angle(yaw), 4),
            'score': round(score, 3),
            'hit_rate': round(hit_rate, 3),
            'ambiguous': ambiguous,
            'elapsed_ms': int((time.monotonic() - t0) * 1000),
            'mode': 'local',
        }

    def match_global(
        self,
        scan: Dict[str, Any],
        laser_offset_x: float = DEFAULT_LASER_OFFSET_X,
    ) -> Dict[str, Any]:
        t0 = time.monotonic()
        bx_c, by_c = extract_scan_xy(scan, max_beams=60, laser_offset_x=laser_offset_x)
        bx_f, by_f = extract_scan_xy(scan, max_beams=180, laser_offset_x=laser_offset_x)
        if bx_c.size < 16:
            raise ValueError('Not enough valid LiDAR beams for global scan matching.')

        # Subsample free floor cells at ~0.25 m (5 cells at 0.05 m/cell)
        step = max(2, int(round(0.25 / self.res)))
        sub = self.free_safe[::step, ::step]
        sr, sc = np.nonzero(sub)
        rows = sr * step
        cols = sc * step
        if rows.size == 0:
            raise ValueError('Map has no free floor cells.')

        coarse_yaws = np.arange(-math.pi, math.pi - 1e-6, math.radians(10.0))
        peaks: List[Tuple[float, int, int, float]] = []
        for yaw in coarse_yaws:
            scores = self._score_yaw_cells(bx_c, by_c, float(yaw), rows, cols, self.coarse_score)
            k = min(6, scores.size)
            top = np.argpartition(scores, -k)[-k:]
            for idx in top:
                peaks.append((float(scores[idx]), int(rows[idx]), int(cols[idx]), float(yaw)))
        peaks.sort(key=lambda item: item[0], reverse=True)

        chosen: List[Tuple[int, int, float]] = []
        for _, pr, pc, pyaw in peaks:
            if all(
                math.hypot((pr - qr) * self.res, (pc - qc) * self.res) > 0.60
                or abs(_wrap_angle(pyaw - qyaw)) > math.radians(30.0)
                for qr, qc, qyaw in chosen
            ):
                chosen.append((pr, pc, pyaw))
            if len(chosen) >= 12:
                break

        refined: List[Tuple[float, float, float, float]] = []
        for pr, pc, pyaw in chosen:
            best_p, _ = self._refine_peaks(bx_f, by_f, [(pr, pc, pyaw)], xy_win_cells=5, yaw_win_deg=12.0)
            refined.append(best_p)
        refined.sort(key=lambda item: item[3], reverse=True)

        best = refined[0]
        distant = [
            p for p in refined[1:]
            if math.hypot(p[0] - best[0], p[1] - best[1]) > 0.80
            or abs(_wrap_angle(p[2] - best[2])) > math.radians(35.0)
        ]
        runner_up = distant[0] if distant else None
        x, y, yaw, score = best
        hit_rate = self._hit_rate(bx_f, by_f, x, y, yaw)
        ambiguous = bool(runner_up is not None and runner_up[3] >= 0.92 * score)
        candidates = [
            {
                'x': round(px, 3),
                'y': round(py, 3),
                'theta': round(_wrap_angle(pyaw), 4),
                'score': round(ps, 3),
                'hit_rate': round(self._hit_rate(bx_f, by_f, px, py, pyaw), 3),
            }
            for px, py, pyaw, ps in refined[:3]
        ]
        return {
            'x': round(x, 3),
            'y': round(y, 3),
            'theta': round(_wrap_angle(yaw), 4),
            'score': round(score, 3),
            'hit_rate': round(hit_rate, 3),
            'ambiguous': ambiguous,
            'candidates': candidates,
            'elapsed_ms': int((time.monotonic() - t0) * 1000),
            'mode': 'global',
        }

    def _refine_peaks(
        self,
        bx: np.ndarray,
        by: np.ndarray,
        peaks: List[Tuple[int, int, float]],
        xy_win_cells: int = 3,
        yaw_win_deg: float = 8.0,
    ) -> Tuple[Tuple[float, float, float, float], Optional[Tuple[float, float, float, float]]]:
        results: List[Tuple[float, float, float, float]] = []
        yw = math.radians(yaw_win_deg)
        for pr, pc, pyaw in peaks:
            r_lo, r_hi = max(0, pr - xy_win_cells), min(self.h, pr + xy_win_cells + 1)
            c_lo, c_hi = max(0, pc - xy_win_cells), min(self.w, pc + xy_win_cells + 1)
            sub = self.free[r_lo:r_hi, c_lo:c_hi]
            sr, sc = np.nonzero(sub)
            if sr.size == 0:
                continue
            rows = r_lo + sr
            cols = c_lo + sc
            best_s = -1.0
            best_r = pr
            best_c = pc
            best_y = pyaw
            for yaw in np.arange(pyaw - yw, pyaw + yw + 1e-6, math.radians(1.5)):
                scores = self._score_yaw_cells(bx, by, float(yaw), rows, cols, self.fine_score)
                idx = int(np.argmax(scores))
                val = float(scores[idx])
                if val > best_s:
                    best_s = val
                    best_r = int(rows[idx])
                    best_c = int(cols[idx])
                    best_y = float(yaw)
            bx_m, by_m = self._cell_to_xy(best_r, best_c)
            results.append((bx_m, by_m, best_y, best_s))

        if not results:
            raise ValueError('No valid free pose found during refinement.')
        results.sort(key=lambda item: item[3], reverse=True)
        best = results[0]
        distant = next(
            (
                p for p in results[1:]
                if math.hypot(p[0] - best[0], p[1] - best[1]) > 0.60
                or abs(_wrap_angle(p[2] - best[2])) > math.radians(30.0)
            ),
            None,
        )
        return best, distant
