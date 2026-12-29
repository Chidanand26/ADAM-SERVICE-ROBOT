#!/usr/bin/env python3
"""
Offloadable Web Fleet Dashboard Server for ADAM Service Robot.

Designed to run on the operator Laptop (connected over ROS 2 Wi-Fi DDS) to
keep heavy visualization and UI completely off the Raspberry Pi, OR on the Pi
itself for standalone kiosk operation.

Zero third-party web framework dependencies (uses Python stdlib HTTP + SSE + PIL).
"""

from __future__ import annotations

import glob
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
import mimetypes
import os
from pathlib import Path
import queue
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, urlparse

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
import yaml

from amr_fleet.hybrid_graph import (
    compile_mission_to_vda5050_order,
    load_graph,
    save_graph,
    to_nav2_route_geojson,
)
from amr_fleet.scan_matcher import MapMatcher
from amr_fleet.vda5050 import (
    DEFAULT_MANUFACTURER,
    DEFAULT_SERIAL,
    build_instant_action,
    build_order_from_waypoints,
    validate_order,
)


def _find_web_dir() -> Path:
    local = Path(__file__).resolve().parent / 'web'
    if local.is_dir():
        return local
    try:
        return Path(get_package_share_directory('amr_fleet')) / 'web'
    except Exception:
        return local


def _discover_maps() -> Dict[str, Path]:
    """Find saved *.yaml maps across amr_nav and amr_assembly_description."""
    found: Dict[str, Path] = {}
    search_dirs: List[Path] = []
    for pkg in ('amr_nav', 'amr_assembly_description'):
        try:
            search_dirs.append(Path(get_package_share_directory(pkg)) / 'maps')
        except Exception:
            pass
    # Also check workspace source paths relative to file
    repo_src = Path(__file__).resolve().parents[2]
    for pkg in ('amr_nav', 'amr_assembly_description'):
        p = repo_src / pkg / 'maps'
        if p.is_dir():
            search_dirs.append(p)

    for d in search_dirs:
        if not d.is_dir():
            continue
        for yp in sorted(d.glob('*.yaml')):
            found.setdefault(yp.stem, yp)
    return found


def _load_pgm_as_png(yaml_path: Path) -> Tuple[bytes, Dict[str, Any]]:
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    img_rel = meta['image']
    img_path = Path(img_rel) if os.path.isabs(img_rel) else (yaml_path.parent / img_rel)
    im = Image.open(img_path).convert('L')
    arr = np.asarray(im, dtype=np.uint8)
    h, w = arr.shape

    # Render clean high-contrast robotics map RGBA
    rgba = np.zeros((h, w, 4), dtype=np.uint8)
    rgba[..., 3] = 255
    # Unknown (~205) -> slate #1e293b, Occupied (<100) -> #e2e8f0 or crisp walls, Free (>240) -> #0f172a
    # Actually light walls on dark slate looks ultra crisp in dark UI:
    unknown = (arr >= 180) & (arr <= 230)
    free = arr > 230
    occupied = arr < 180

    rgba[unknown] = [30, 41, 59, 255]      # dark slate unknown
    rgba[free] = [15, 23, 42, 255]         # deep navy free floor
    rgba[occupied] = [148, 163, 184, 255]  # bright wall outline

    out_im = Image.fromarray(rgba, mode='RGBA')
    buf = io.BytesIO()
    out_im.save(buf, format='PNG')
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    info = {
        'map_id': yaml_path.stem,
        'width': int(w),
        'height': int(h),
        'resolution': float(meta.get('resolution', 0.05)),
        'origin_x': float(origin[0]),
        'origin_y': float(origin[1]),
        'source': 'disk',
    }
    return buf.getvalue(), info


class DashboardRosNode(Node):
    def __init__(self):
        super().__init__('amr_dashboard_server')
        self.default_map_id = str(self.declare_parameter('map_id', 'cabin1').value)
        self.manufacturer = str(self.declare_parameter('manufacturer', DEFAULT_MANUFACTURER).value)
        self.serial = str(self.declare_parameter('serial_number', DEFAULT_SERIAL).value)
        self.http_host = str(self.declare_parameter('http_host', '0.0.0.0').value)
        self.http_port = int(self.declare_parameter('http_port', 8080).value)

        self._lock = threading.Lock()
        self.vda_state: Dict[str, Any] = {}
        self.vda_vis: Dict[str, Any] = {}
        self.vda_conn: Dict[str, Any] = {'connectionState': 'OFFLINE'}
        self.vda_fact: Dict[str, Any] = {}
        self.health: Dict[str, Any] = {}
        self.last_order: Dict[str, Any] = {}

        self.live_map_png: Optional[bytes] = None
        self.live_map_info: Optional[Dict[str, Any]] = None
        self.disk_maps = _discover_maps()
        self._disk_png_cache: Dict[str, Tuple[bytes, Dict[str, Any]]] = {}

        self.scan_pts: List[List[float]] = []
        self.path_pts: List[List[float]] = []
        self._last_scan_push = 0.0
        self.last_scan: Optional[Dict[str, Any]] = None
        self.matcher: Optional[MapMatcher] = None
        self.matcher_map_id: Optional[str] = None
        self._matcher_lock = threading.Lock()

        self._sse_clients: List[queue.Queue] = []

        # Publishers
        self.order_pub = self.create_publisher(String, '/vda5050/order', 10)
        self.instant_pub = self.create_publisher(String, '/vda5050/instant_actions', 10)
        self.teleop_pub = self.create_publisher(Twist, 'cmd_vel_teleop', 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        # AMCL localization services
        self.global_loc_client = self.create_client(Empty, '/reinitialize_global_localization')
        self.nomotion_client = self.create_client(Empty, '/request_nomotion_update')

        # Subscriptions
        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, '/vda5050/state', self._on_state, 10)
        self.create_subscription(String, '/vda5050/visualization', self._on_vis, 10)
        self.create_subscription(String, '/vda5050/connection', self._on_conn, transient_qos)
        self.create_subscription(String, '/vda5050/factsheet', self._on_fact, transient_qos)
        self.create_subscription(String, '/amr_fleet/health', self._on_health, 10)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, transient_qos)
        self.create_subscription(NavPath, '/plan', self._on_plan, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)

        # Broadcast SSE snapshots at 8 Hz
        self.create_timer(0.125, self._broadcast_sse)

    def _on_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.vda_state = data
                if not data.get('nodeStates'):
                    self.path_pts = []
                if data.get('agvPosition', {}).get('mapId'):
                    self.default_map_id = str(data['agvPosition']['mapId'])
                    if self.live_map_info is not None:
                        self.live_map_info['map_id'] = self.default_map_id
        except Exception:
            pass

    def _on_vis(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.vda_vis = data
        except Exception:
            pass

    def _on_conn(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.vda_conn = data
        except Exception:
            pass

    def _on_fact(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.vda_fact = data
        except Exception:
            pass

    def _on_health(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.health = data
        except Exception:
            pass

    def _on_map(self, msg: OccupancyGrid):
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0:
            return
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        # Flip vertically so row 0 is top of image (matching PGM & canvas)
        grid = np.flipud(grid)

        rgba = np.zeros((h, w, 4), dtype=np.uint8)
        rgba[..., 3] = 255
        rgba[grid < 0] = [30, 41, 59, 255]        # unknown
        rgba[(grid >= 0) & (grid < 50)] = [15, 23, 42, 255]  # free
        rgba[grid >= 50] = [148, 163, 184, 255]   # occupied

        im = Image.fromarray(rgba, mode='RGBA')
        buf = io.BytesIO()
        im.save(buf, format='PNG')

        with self._lock:
            self.live_map_png = buf.getvalue()
            self.live_map_info = {
                'map_id': self.default_map_id,
                'width': w,
                'height': h,
                'resolution': float(msg.info.resolution),
                'origin_x': float(msg.info.origin.position.x),
                'origin_y': float(msg.info.origin.position.y),
                'source': 'ros_topic',
            }
            raw_grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w)).copy()
            res = float(msg.info.resolution)
            ox = float(msg.info.origin.position.x)
            oy = float(msg.info.origin.position.y)
            mid = self.default_map_id

        # Precompute distance/likelihood field for auto-localization off the lock
        matcher = MapMatcher(raw_grid, res, ox, oy)
        with self._matcher_lock:
            self.matcher = matcher
            self.matcher_map_id = mid

    def _on_plan(self, msg: NavPath):
        if not msg.poses:
            with self._lock:
                self.path_pts = []
            return
        step = max(1, len(msg.poses) // 80)
        pts = [
            [round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
            for p in msg.poses[::step]
        ]
        if len(msg.poses) > 1:
            last = msg.poses[-1].pose.position
            pts.append([round(last.x, 3), round(last.y, 3)])
        with self._lock:
            # Drop stale planner paths that arrive when no order is active.
            if self.vda_state and not self.vda_state.get('nodeStates'):
                self.path_pts = []
                return
            self.path_pts = pts

    def _on_scan(self, msg: LaserScan):
        now = time.monotonic()
        raw_scan = {
            'ranges': list(msg.ranges),
            'angle_min': float(msg.angle_min),
            'angle_increment': float(msg.angle_increment),
            'range_min': float(msg.range_min),
            'range_max': float(msg.range_max),
            'stamp_mono': now,
        }
        with self._lock:
            self.last_scan = raw_scan
        if now - self._last_scan_push < 0.12:
            return
        self._last_scan_push = now

        with self._lock:
            pos = self.vda_vis.get('agvPosition') or self.vda_state.get('agvPosition') or {}
            rx = float(pos.get('x', 0.0))
            ry = float(pos.get('y', 0.0))
            ryaw = float(pos.get('theta', 0.0))

        # Offset from base_footprint to laser_frame (+0.180m forward per URDF)
        lx = rx + 0.180 * math.cos(ryaw)
        ly = ry + 0.180 * math.sin(ryaw)

        ranges = msg.ranges
        stride = max(1, len(ranges) // 120)
        pts: List[List[float]] = []
        for i in range(0, len(ranges), stride):
            r = ranges[i]
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            ang = ryaw + msg.angle_min + i * msg.angle_increment
            px = lx + r * math.cos(ang)
            py = ly + r * math.sin(ang)
            pts.append([round(px, 2), round(py, 2)])

        with self._lock:
            self.scan_pts = pts

    def _broadcast_sse(self):
        with self._lock:
            if not self._sse_clients:
                return
            payload = {
                'vis': self.vda_vis,
                'state': self.vda_state,
                'conn': self.vda_conn,
                'health': self.health,
                'scan': self.scan_pts,
                'path': self.path_pts,
            }
            clients = list(self._sse_clients)

        raw = f'data: {json.dumps(payload)}\n\n'.encode('utf-8')
        dead: List[queue.Queue] = []
        for q in clients:
            try:
                if q.qsize() > 3:
                    try:
                        q.get_nowait()
                    except queue.Empty:
                        pass
                q.put_nowait(raw)
            except Exception:
                dead.append(q)
        if dead:
            with self._lock:
                for q in dead:
                    if q in self._sse_clients:
                        self._sse_clients.remove(q)

    def get_map_png_and_info(self, map_id: Optional[str] = None) -> Tuple[Optional[bytes], Optional[Dict[str, Any]]]:
        with self._lock:
            if (not map_id or map_id == self.default_map_id) and self.live_map_png is not None:
                return self.live_map_png, self.live_map_info

        mid = map_id or self.default_map_id
        if mid in self._disk_png_cache:
            return self._disk_png_cache[mid]
        yp = self.disk_maps.get(mid)
        if yp and yp.is_file():
            png_bytes, info = _load_pgm_as_png(yp)
            self._disk_png_cache[mid] = (png_bytes, info)
            return png_bytes, info
        return None, None

    def current_pose(self) -> Tuple[float, float, float]:
        with self._lock:
            pos = self.vda_vis.get('agvPosition') or self.vda_state.get('agvPosition') or {}
            return float(pos.get('x', 0.0)), float(pos.get('y', 0.0)), float(pos.get('theta', 0.0))

    def publish_vda_order(self, order: Dict[str, Any]) -> Tuple[bool, str]:
        ok, reason = validate_order(order)
        if not ok:
            return False, reason
        with self._lock:
            self.last_order = order
        msg = String()
        msg.data = json.dumps(order)
        self.order_pub.publish(msg)
        return True, 'ok'

    def publish_instant_action(self, action_type: str, params: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        payload = build_instant_action(
            action_type=action_type,
            parameters=params or {},
            manufacturer=self.manufacturer,
            serial_number=self.serial,
        )
        msg = String()
        msg.data = json.dumps(payload)
        self.instant_pub.publish(msg)
        return payload

    def publish_teleop(self, vx: float, omega: float):
        t = Twist()
        t.linear.x = max(-0.45, min(0.45, float(vx)))
        t.angular.z = max(-1.0, min(1.0, float(omega)))
        self.teleop_pub.publish(t)

    def publish_initial_pose(self, x: float, y: float, theta: float, cov_xy: float = 0.04, cov_yaw: float = 0.04):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(float(theta) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(theta) / 2.0)
        msg.pose.covariance[0] = float(cov_xy)
        msg.pose.covariance[7] = float(cov_xy)
        msg.pose.covariance[35] = float(cov_yaw)
        self.initialpose_pub.publish(msg)

    def _trigger_nomotion_updates(self, count: int = 3):
        if not self.nomotion_client.service_is_ready():
            return False

        def worker():
            for i in range(count):
                time.sleep(0.15 if i == 0 else 0.12)
                if not rclpy.ok():
                    return
                try:
                    self.nomotion_client.call_async(Empty.Request())
                except Exception:
                    return

        threading.Thread(target=worker, daemon=True).start()
        return True

    def _get_matcher_and_scan(self, map_id: Optional[str] = None) -> Tuple[MapMatcher, Dict[str, Any]]:
        with self._lock:
            scan = self.last_scan
        if scan is None or (time.monotonic() - scan['stamp_mono']) > 3.0:
            raise ValueError('No fresh LiDAR scan available yet.')
        with self._matcher_lock:
            matcher = self.matcher
            matcher_mid = self.matcher_map_id
        mid = map_id or self.default_map_id
        if matcher is None or (map_id and matcher_mid != mid):
            yp = self.disk_maps.get(mid)
            if not yp or not yp.is_file():
                raise ValueError('Map grid is not loaded yet.')
            matcher = MapMatcher.from_yaml(yp)
            with self._matcher_lock:
                self.matcher = matcher
                self.matcher_map_id = mid
        return matcher, scan

    def localize_snap(
        self,
        x: float,
        y: float,
        theta: float,
        radius_m: float = 1.2,
        yaw_window_deg: float = 50.0,
        apply_pose: bool = True,
        min_hit_rate: float = 0.40,
    ) -> Dict[str, Any]:
        matcher, scan = self._get_matcher_and_scan()
        res = matcher.match_local(
            scan, x0=x, y0=y, yaw0=theta,
            radius_m=max(0.25, min(3.0, float(radius_m))),
            yaw_window_deg=max(10.0, min(180.0, float(yaw_window_deg))),
        )
        applied = False
        if apply_pose and res['hit_rate'] >= float(min_hit_rate):
            self.publish_initial_pose(res['x'], res['y'], res['theta'])
            self._trigger_nomotion_updates(3)
            applied = True
        res['applied'] = applied
        return res

    def localize_global(
        self,
        apply_pose: bool = True,
        min_hit_rate: float = 0.45,
    ) -> Dict[str, Any]:
        matcher, scan = self._get_matcher_and_scan()
        res = matcher.match_global(scan)
        applied = False
        if apply_pose and res['hit_rate'] >= float(min_hit_rate):
            self.publish_initial_pose(res['x'], res['y'], res['theta'], cov_xy=0.06, cov_yaw=0.06)
            self._trigger_nomotion_updates(3)
            applied = True
        res['applied'] = applied
        return res

    def spread_amcl_particles(self) -> Tuple[bool, str]:
        if not self.global_loc_client.wait_for_service(timeout_sec=1.0):
            return False, 'AMCL global localization service is not ready.'
        self.global_loc_client.call_async(Empty.Request())
        return True, 'AMCL particles spread across the map. Drive or turn slowly to converge.'


def make_handler(node: DashboardRosNode, web_dir: Path):
    class DashboardHandler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, format, *args):
            # Keep terminal clean unless debugging
            pass

        def _send_json(self, data: Any, status: int = 200):
            body = json.dumps(data).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> Dict[str, Any]:
            length = int(self.headers.get('Content-Length', '0'))
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            return json.loads(raw.decode('utf-8'))

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if path == '/api/stream':
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()
                q: queue.Queue = queue.Queue(maxsize=8)
                with node._lock:
                    node._sse_clients.append(q)
                try:
                    while rclpy.ok():
                        try:
                            chunk = q.get(timeout=1.5)
                            self.wfile.write(chunk)
                            self.wfile.flush()
                        except queue.Empty:
                            self.wfile.write(b': keepalive\n\n')
                            self.wfile.flush()
                except Exception:
                    pass
                finally:
                    with node._lock:
                        if q in node._sse_clients:
                            node._sse_clients.remove(q)
                return

            if path == '/api/status':
                map_id = qs.get('map_id', [node.default_map_id])[0]
                _, map_info = node.get_map_png_and_info(map_id)
                with node._lock:
                    resp = {
                        'map_id': map_id,
                        'map_info': map_info,
                        'available_maps': sorted(node.disk_maps.keys()),
                        'graph': load_graph(map_id),
                        'vda5050': {
                            'state': node.vda_state,
                            'visualization': node.vda_vis,
                            'connection': node.vda_conn,
                            'factsheet': node.vda_fact,
                            'last_order': node.last_order,
                        },
                        'health': node.health,
                    }
                self._send_json(resp)
                return

            if path == '/api/map.png':
                map_id = qs.get('map_id', [node.default_map_id])[0]
                png_bytes, _ = node.get_map_png_and_info(map_id)
                if png_bytes is None:
                    self._send_json({'error': f'Map {map_id} not available'}, 404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/png')
                self.send_header('Content-Length', str(len(png_bytes)))
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                self.wfile.write(png_bytes)
                return

            if path == '/api/maps':
                self._send_json({'maps': sorted(node.disk_maps.keys()), 'active_map': node.default_map_id})
                return

            if path == '/api/graph':
                map_id = qs.get('map_id', [node.default_map_id])[0]
                self._send_json(load_graph(map_id))
                return

            if path == '/api/graph/geojson':
                map_id = qs.get('map_id', [node.default_map_id])[0]
                self._send_json(to_nav2_route_geojson(load_graph(map_id)))
                return

            # Serve static frontend files
            rel = 'index.html' if path == '/' else path.lstrip('/')
            target = (web_dir / rel).resolve()
            if not str(target).startswith(str(web_dir.resolve())) or not target.is_file():
                self.send_error(HTTPStatus.NOT_FOUND, 'Not Found')
                return
            mime, _ = mimetypes.guess_type(str(target))
            data = target.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', mime or 'application/octet-stream')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            path = urlparse(self.path).path
            try:
                body = self._read_json_body()
            except Exception as exc:
                self._send_json({'ok': False, 'error': f'Invalid JSON: {exc}'}, 400)
                return

            if path == '/api/graph':
                try:
                    saved = save_graph(body)
                    self._send_json({'ok': True, 'saved_to': str(saved), 'graph': load_graph(body.get('map_id', node.default_map_id))})
                except Exception as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, 400)
                return

            if path == '/api/navigate/room':
                target = str(body.get('target') or '')
                map_id = str(body.get('map_id') or node.default_map_id)
                action = body.get('action')
                wait_s = float(body.get('wait_s', 0.0))
                if not target:
                    self._send_json({'ok': False, 'error': 'Missing target room/node'}, 400)
                    return
                graph = load_graph(map_id)
                rx, ry, _ = node.current_pose()
                try:
                    stop = {'target': target, 'action': action, 'wait_s': wait_s}
                    order, summary = compile_mission_to_vda5050_order(
                        graph, rx, ry, [stop], node.manufacturer, node.serial
                    )
                except Exception as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, 400)
                    return
                ok, reason = node.publish_vda_order(order)
                self._send_json({'ok': ok, 'error': None if ok else reason, 'order': order, 'summary': summary}, 200 if ok else 400)
                return

            if path == '/api/navigate/mission':
                stops = body.get('stops') or []
                map_id = str(body.get('map_id') or node.default_map_id)
                graph = load_graph(map_id)
                rx, ry, _ = node.current_pose()
                try:
                    order, summary = compile_mission_to_vda5050_order(
                        graph, rx, ry, stops, node.manufacturer, node.serial
                    )
                except Exception as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, 400)
                    return
                ok, reason = node.publish_vda_order(order)
                self._send_json({'ok': ok, 'error': None if ok else reason, 'order': order, 'summary': summary}, 200 if ok else 400)
                return

            if path == '/api/navigate/pose':
                try:
                    x = float(body['x'])
                    y = float(body['y'])
                    yaw = float(body.get('yaw', 0.0))
                    map_id = str(body.get('map_id') or node.default_map_id)
                    order = build_order_from_waypoints(
                        [{'id': 'map_goal', 'name': f'Goal ({x:.2f}, {y:.2f})', 'x': x, 'y': y, 'yaw': yaw}],
                        map_id=map_id,
                        manufacturer=node.manufacturer,
                        serial_number=node.serial,
                    )
                    ok, reason = node.publish_vda_order(order)
                    self._send_json({'ok': ok, 'error': None if ok else reason, 'order': order}, 200 if ok else 400)
                except Exception as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, 400)
                return

            if path == '/api/vda5050/order':
                ok, reason = node.publish_vda_order(body)
                self._send_json({'ok': ok, 'error': None if ok else reason}, 200 if ok else 400)
                return

            if path == '/api/vda5050/instant_action':
                atype = str(body.get('actionType') or '')
                if not atype:
                    self._send_json({'ok': False, 'error': 'Missing actionType'}, 400)
                    return
                params = body.get('parameters') or {}
                payload = node.publish_instant_action(atype, params)
                self._send_json({'ok': True, 'payload': payload})
                return

            if path == '/api/teleop':
                vx = float(body.get('vx', 0.0))
                omega = float(body.get('omega', 0.0))
                node.publish_teleop(vx, omega)
                self._send_json({'ok': True})
                return

            if path == '/api/localize/snap':
                try:
                    rx, ry, rth = node.current_pose()
                    x = float(body.get('x', rx))
                    y = float(body.get('y', ry))
                    th = float(body.get('theta', rth))
                    res = node.localize_snap(
                        x=x,
                        y=y,
                        theta=th,
                        radius_m=float(body.get('radius', 1.2)),
                        yaw_window_deg=float(body.get('yaw_window_deg', 50.0)),
                        apply_pose=bool(body.get('apply', True)),
                        min_hit_rate=float(body.get('min_hit_rate', 0.40)),
                    )
                    self._send_json({'ok': True, **res})
                except Exception as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, 400)
                return

            if path == '/api/localize/global':
                try:
                    res = node.localize_global(
                        apply_pose=bool(body.get('apply', True)),
                        min_hit_rate=float(body.get('min_hit_rate', 0.45)),
                    )
                    self._send_json({'ok': True, **res})
                except Exception as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, 400)
                return

            if path == '/api/localize/spread':
                ok, msg = node.spread_amcl_particles()
                self._send_json({'ok': ok, 'message': msg, 'error': None if ok else msg}, 200 if ok else 503)
                return

            self.send_error(HTTPStatus.NOT_FOUND, 'Unknown API endpoint')

    return DashboardHandler


def main():
    rclpy.init()
    node = DashboardRosNode()
    web_dir = _find_web_dir()

    server = ThreadingHTTPServer((node.http_host, node.http_port), make_handler(node, web_dir))
    server.daemon_threads = True

    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()
    node.get_logger().info(
        f'ADAM Web Dashboard running at http://{node.http_host}:{node.http_port} (web_dir={web_dir})'
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
