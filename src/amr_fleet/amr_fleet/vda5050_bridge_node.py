#!/usr/bin/env python3
"""
VDA5050 v2.0.0 Execution Bridge & Health Monitor for ADAM Service Robot.

Runs lightweight on Raspberry Pi (or in sim on laptop):
  - Accepts VDA5050 Orders (/vda5050/order or MQTT uagv/v2/<mfr>/<sn>/order)
  - Accepts VDA5050 InstantActions (/vda5050/instant_actions or MQTT)
  - Drives Nav2 NavigateToPose node-by-node along released Order graph
  - Applies edge maxSpeed via /speed_limit
  - Handles node actions: wait, confirmDelivery, dock
  - Publishes VDA5050 State (1 Hz + events), Visualization (5 Hz), Connection, Factsheet
  - Monitors LiDAR/Odom/AMCL/CPU/Temp health and reports VDA5050 errors[]
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Any, Dict, List, Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from amr_fleet.vda5050 import (
    DEFAULT_MANUFACTURER,
    DEFAULT_SERIAL,
    build_connection,
    build_factsheet,
    make_header,
    validate_instant_actions,
    validate_order,
    vda_topic,
)

try:
    import paho.mqtt.client as mqtt  # type: ignore
except ImportError:
    mqtt = None


def _yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _quat_to_yaw(z: float, w: float) -> float:
    return 2.0 * math.atan2(z, w)


def _read_pi_telemetry() -> Dict[str, Any]:
    """Read lightweight Linux CPU load & SoC temperature without external deps."""
    temp_c = None
    for p in ('/sys/class/thermal/thermal_zone0/temp',):
        if os.path.isfile(p):
            try:
                with open(p, 'r', encoding='utf-8') as f:
                    temp_c = round(int(f.read().strip()) / 1000.0, 1)
                break
            except Exception:
                pass

    load_1m = None
    try:
        load_1m = round(os.getloadavg()[0], 2)
    except Exception:
        pass

    mem_used_pct = None
    try:
        info = {}
        with open('/proc/meminfo', 'r', encoding='utf-8') as f:
            for line in f:
                parts = line.split()
                if len(parts) >= 2:
                    info[parts[0].rstrip(':')] = int(parts[1])
        total = info.get('MemTotal', 0)
        avail = info.get('MemAvailable', 0)
        if total > 0:
            mem_used_pct = round((1.0 - avail / total) * 100.0, 1)
    except Exception:
        pass

    return {'temp_c': temp_c, 'load_1m': load_1m, 'mem_used_pct': mem_used_pct}


class Vda5050BridgeNode(Node):
    def __init__(self):
        super().__init__('vda5050_bridge')
        self.manufacturer = str(self.declare_parameter('manufacturer', DEFAULT_MANUFACTURER).value)
        self.serial = str(self.declare_parameter('serial_number', DEFAULT_SERIAL).value)
        self.map_id = str(self.declare_parameter('map_id', 'cabin1').value)
        self.mqtt_enabled = bool(self.declare_parameter('mqtt_enabled', False).value)
        self.mqtt_host = str(self.declare_parameter('mqtt_host', 'localhost').value)
        self.mqtt_port = int(self.declare_parameter('mqtt_port', 1883).value)
        self.nav_action_name = str(self.declare_parameter('nav_action_name', 'navigate_to_pose').value)

        # Robot state tracking
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.vx = 0.0
        self.omega = 0.0
        self.position_initialized = False
        self.localization_score = 0.0

        self.last_scan_wall: Optional[float] = None
        self.last_odom_wall: Optional[float] = None
        self.scan_count = 0
        self.scan_hz = 0.0
        self._scan_window_start = time.monotonic()

        self.estop = False
        self.manual_active = False
        self.paused = False

        # Active VDA5050 Order execution state
        self._lock = threading.Lock()
        self.active_order: Optional[Dict[str, Any]] = None
        self.order_id = ''
        self.order_update_id = 0
        self.last_node_id = ''
        self.last_node_seq = 0
        self.node_states: List[Dict[str, Any]] = []
        self.edge_states: List[Dict[str, Any]] = []
        self.action_states: List[Dict[str, Any]] = []
        self.current_node_idx: int = -1
        self.waiting_for_action: Optional[Dict[str, Any]] = None
        self.wait_until_wall: Optional[float] = None
        self.nav_goal_handle = None
        self.nav_in_flight = False
        self.last_nav_error: Optional[str] = None

        # TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Nav2 Action Client
        self.nav_client = ActionClient(self, NavigateToPose, self.nav_action_name)

        # ROS2 Publishers
        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.state_pub = self.create_publisher(String, '/vda5050/state', 10)
        self.vis_pub = self.create_publisher(String, '/vda5050/visualization', 10)
        self.conn_pub = self.create_publisher(String, '/vda5050/connection', transient_qos)
        self.fact_pub = self.create_publisher(String, '/vda5050/factsheet', transient_qos)
        self.health_pub = self.create_publisher(String, '/amr_fleet/health', 10)

        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.estop_pub = self.create_publisher(Bool, 'safety/estop', 10)
        self.pause_pub = self.create_publisher(Bool, 'safety/pause', 10)

        # ROS2 Subscriptions
        self.create_subscription(String, '/vda5050/order', self._on_order_msg, 10)
        self.create_subscription(String, '/vda5050/instant_actions', self._on_instant_msg, 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl_pose, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, 'safety/estop_active', self._on_estop_active, 10)
        self.create_subscription(Bool, 'safety/manual_active', self._on_manual_active, 10)

        # Optional MQTT Client
        self.mqtt_client = None
        if self.mqtt_enabled:
            self._init_mqtt()

        # Timers
        self.create_timer(0.1, self._control_loop)       # 10 Hz order/action state machine
        self.create_timer(0.2, self._publish_vis)        # 5 Hz visualization
        self.create_timer(1.0, self._publish_state)      # 1 Hz VDA5050 state + health
        self.create_timer(5.0, self._publish_connection) # 0.2 Hz heartbeat

        self._publish_connection()
        self._publish_factsheet()
        self.get_logger().info(
            f'VDA5050 Bridge active ({self.manufacturer}/{self.serial}, map={self.map_id}, mqtt={self.mqtt_enabled})'
        )

    # ------------------------------------------------------------------
    # MQTT Transport (optional)
    # ------------------------------------------------------------------
    def _init_mqtt(self):
        if mqtt is None:
            self.get_logger().warning('mqtt_enabled=true but paho-mqtt is not installed; running ROS2-only transport.')
            return
        try:
            client = mqtt.Client(client_id=f'vda5050-{self.serial}')
            lwt_topic = vda_topic('connection', self.manufacturer, self.serial)
            lwt_payload = json.dumps(build_connection('CONNECTIONBROKEN', self.manufacturer, self.serial))
            client.will_set(lwt_topic, lwt_payload, qos=1, retain=True)
            client.on_connect = self._on_mqtt_connect
            client.on_message = self._on_mqtt_message
            client.connect_async(self.mqtt_host, self.mqtt_port, keepalive=15)
            client.loop_start()
            self.mqtt_client = client
            self.get_logger().info(f'MQTT VDA5050 connecting to {self.mqtt_host}:{self.mqtt_port}')
        except Exception as exc:
            self.get_logger().error(f'Failed to start MQTT client: {exc}')

    def _on_mqtt_connect(self, client, _userdata, _flags, rc):
        if rc == 0:
            client.subscribe(vda_topic('order', self.manufacturer, self.serial), qos=1)
            client.subscribe(vda_topic('instantActions', self.manufacturer, self.serial), qos=1)
            self._publish_connection()
            self._publish_factsheet()

    def _on_mqtt_message(self, _client, _userdata, msg):
        try:
            payload = msg.payload.decode('utf-8')
            if msg.topic.endswith('/order'):
                self._handle_order_json(payload)
            elif msg.topic.endswith('/instantActions'):
                self._handle_instant_json(payload)
        except Exception as exc:
            self.get_logger().error(f'MQTT message error: {exc}')

    def _mqtt_pub(self, subtopic: str, payload_dict: Dict[str, Any], retain: bool = False):
        if self.mqtt_client is not None:
            try:
                topic = vda_topic(subtopic, self.manufacturer, self.serial)
                self.mqtt_client.publish(topic, json.dumps(payload_dict), qos=0, retain=retain)
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Sensor & Pose Subscriptions
    # ------------------------------------------------------------------
    def _on_odom(self, msg: Odometry):
        self.last_odom_wall = time.monotonic()
        self.vx = float(msg.twist.twist.linear.x)
        self.omega = float(msg.twist.twist.angular.z)
        if not self.position_initialized:
            self.pose_x = float(msg.pose.pose.position.x)
            self.pose_y = float(msg.pose.pose.position.y)
            self.pose_yaw = _quat_to_yaw(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped):
        self.position_initialized = True
        self.pose_x = float(msg.pose.pose.position.x)
        self.pose_y = float(msg.pose.pose.position.y)
        self.pose_yaw = _quat_to_yaw(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
        cov_xy = float(msg.pose.covariance[0] + msg.pose.covariance[7])
        # Map covariance into 0..1 confidence score
        self.localization_score = round(max(0.0, min(1.0, 1.0 / (1.0 + cov_xy * 4.0))), 3)

    def _on_scan(self, _msg: LaserScan):
        now = time.monotonic()
        self.last_scan_wall = now
        self.scan_count += 1
        dt = now - self._scan_window_start
        if dt >= 2.0:
            self.scan_hz = round(self.scan_count / dt, 1)
            self.scan_count = 0
            self._scan_window_start = now

    def _on_estop_active(self, msg: Bool):
        self.estop = bool(msg.data)
        if self.estop:
            self._cancel_nav_goal()

    def _on_manual_active(self, msg: Bool):
        self.manual_active = bool(msg.data)

    def _refresh_tf_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            self.pose_x = float(t.transform.translation.x)
            self.pose_y = float(t.transform.translation.y)
            self.pose_yaw = _quat_to_yaw(t.transform.rotation.z, t.transform.rotation.w)
            self.position_initialized = True
            if self.localization_score == 0.0:
                self.localization_score = 0.95
        except Exception:
            pass

    # ------------------------------------------------------------------
    # VDA5050 Order & InstantActions Handlers
    # ------------------------------------------------------------------
    def _on_order_msg(self, msg: String):
        self._handle_order_json(msg.data)

    def _on_instant_msg(self, msg: String):
        self._handle_instant_json(msg.data)

    def _handle_order_json(self, raw: str):
        try:
            order = json.loads(raw)
        except Exception as exc:
            self.get_logger().error(f'Invalid JSON in VDA5050 order: {exc}')
            return

        ok, reason = validate_order(order)
        if not ok:
            self.get_logger().error(f'Rejected VDA5050 order: {reason}')
            self.last_nav_error = f'orderValidationError: {reason}'
            self._publish_state()
            return

        with self._lock:
            # Cancel any previous active Nav2 goal before starting new order
            self._cancel_nav_goal_locked()
            self.active_order = order
            self.order_id = order['orderId']
            self.order_update_id = int(order['orderUpdateId'])
            if order.get('zoneSetId'):
                self.map_id = str(order['zoneSetId'])
            self.last_nav_error = None
            self.waiting_for_action = None
            self.wait_until_wall = None

            nodes = sorted(order['nodes'], key=lambda n: n['sequenceId'])
            edges = sorted(order['edges'], key=lambda e: e['sequenceId'])

            self.node_states = [
                {
                    'nodeId': n['nodeId'],
                    'sequenceId': n['sequenceId'],
                    'nodeDescription': n.get('nodeDescription', n['nodeId']),
                    'released': bool(n['released']),
                    'nodePosition': n.get('nodePosition'),
                }
                for n in nodes
            ]
            self.edge_states = [
                {
                    'edgeId': e['edgeId'],
                    'sequenceId': e['sequenceId'],
                    'released': bool(e['released']),
                }
                for e in edges
            ]
            self.action_states = []
            for n in nodes:
                for act in n.get('actions', []):
                    self.action_states.append({
                        'actionId': act['actionId'],
                        'actionType': act['actionType'],
                        'actionStatus': 'WAITING',
                        'resultDescription': '',
                    })
            self.current_node_idx = 0

        self.get_logger().info(
            f'Accepted VDA5050 Order {self.order_id} (update={self.order_update_id}, {len(nodes)} nodes)'
        )
        self._publish_state()

    def _handle_instant_json(self, raw: str):
        try:
            payload = json.loads(raw)
        except Exception as exc:
            self.get_logger().error(f'Invalid JSON in VDA5050 instantActions: {exc}')
            return

        ok, reason = validate_instant_actions(payload)
        if not ok:
            self.get_logger().error(f'Rejected VDA5050 instantActions: {reason}')
            return

        for act in payload['actions']:
            atype = act['actionType']
            params = {p['key']: p['value'] for p in act.get('actionParameters', []) if 'key' in p}
            self.get_logger().info(f'InstantAction: {atype} {params}')

            if atype == 'cancelOrder':
                with self._lock:
                    self._cancel_nav_goal_locked()
                    self.active_order = None
                    self.node_states = []
                    self.edge_states = []
                    self.waiting_for_action = None
                    self.wait_until_wall = None
                    self.current_node_idx = -1
                    self.last_nav_error = None
                self._publish_state()

            elif atype == 'startPause':
                self.paused = True
                pmsg = Bool()
                pmsg.data = True
                self.pause_pub.publish(pmsg)
                self._cancel_nav_goal()
                self._publish_state()

            elif atype == 'stopPause':
                self.paused = False
                pmsg = Bool()
                pmsg.data = False
                self.pause_pub.publish(pmsg)
                self._publish_state()

            elif atype == 'eStop':
                emsg = Bool()
                emsg.data = True
                self.estop_pub.publish(emsg)

            elif atype == 'clearEStop':
                emsg = Bool()
                emsg.data = False
                self.estop_pub.publish(emsg)

            elif atype == 'confirmDelivery':
                with self._lock:
                    if self.waiting_for_action and self.waiting_for_action.get('actionType') == 'confirmDelivery':
                        self._mark_action_status_locked(self.waiting_for_action['actionId'], 'FINISHED', 'Confirmed by user')
                        self.waiting_for_action = None
                        self.wait_until_wall = None
                        self.current_node_idx += 1
                self._publish_state()

            elif atype == 'initPosition':
                self._publish_initial_pose(
                    float(params.get('x', 0.0)),
                    float(params.get('y', 0.0)),
                    float(params.get('theta', 0.0)),
                    str(params.get('mapId', self.map_id)),
                )

            elif atype == 'stateRequest':
                self._publish_state()

            elif atype == 'factsheetRequest':
                self._publish_factsheet()

    def _publish_initial_pose(self, x: float, y: float, theta: float, map_id: str):
        self.map_id = map_id
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        qx, qy, qz, qw = _yaw_to_quat(theta)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0685
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)
        self.pose_x, self.pose_y, self.pose_yaw = x, y, theta
        self.position_initialized = True
        self.get_logger().info(f'Published /initialpose ({x:.2f}, {y:.2f}, yaw={theta:.2f})')

    def _publish_speed_limit(self, speed_ms: Optional[float]):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = float(speed_ms) if speed_ms and speed_ms > 0.0 else 0.0
        self.speed_limit_pub.publish(msg)

    # ------------------------------------------------------------------
    # Nav2 Order Execution State Machine (10 Hz)
    # ------------------------------------------------------------------
    def _control_loop(self):
        self._refresh_tf_pose()

        with self._lock:
            if self.estop or self.paused or self.active_order is None:
                return

            nodes = sorted(self.active_order['nodes'], key=lambda n: n['sequenceId'])
            edges = sorted(self.active_order['edges'], key=lambda e: e['sequenceId'])

            # 1. Handle active blocking node action (wait / confirmDelivery)
            if self.waiting_for_action is not None:
                if self.wait_until_wall is not None and time.monotonic() >= self.wait_until_wall:
                    self._mark_action_status_locked(
                        self.waiting_for_action['actionId'], 'FINISHED', 'Completed wait/timeout'
                    )
                    self.waiting_for_action = None
                    self.wait_until_wall = None
                    self.current_node_idx += 1
                return

            # 2. Check if order is completed
            if self.current_node_idx < 0 or self.current_node_idx >= len(nodes):
                self._finish_order_locked()
                return

            target_node = nodes[self.current_node_idx]
            if not target_node.get('released', False):
                return  # Wait for horizon release update

            pos = target_node['nodePosition']
            dist = math.hypot(self.pose_x - pos['x'], self.pose_y - pos['y'])
            tol = float(pos.get('allowedDeviationXy', 0.25))
            has_actions = bool(target_node.get('actions'))
            is_last_node = (self.current_node_idx == len(nodes) - 1)

            # Smooth pass-through for intermediate corridor waypoints without blocking actions
            if not is_last_node and not has_actions and dist <= max(tol, 0.35):
                self._mark_node_reached_locked(target_node, edges)
                self._cancel_nav_goal_locked()
                self.current_node_idx += 1
                return

            # 3. Dispatch Nav2 goal if not currently running
            if not self.nav_in_flight:
                # Apply incoming edge maxSpeed if specified
                edge_speed = None
                if self.current_node_idx > 0 and (self.current_node_idx - 1) < len(edges):
                    edge_speed = edges[self.current_node_idx - 1].get('maxSpeed')
                self._publish_speed_limit(edge_speed)
                self._send_nav_goal_locked(target_node)

    def _send_nav_goal_locked(self, node: Dict[str, Any]):
        if not self.nav_client.wait_for_server(timeout_sec=0.05):
            return
        pos = node['nodePosition']
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(pos['x'])
        goal.pose.pose.position.y = float(pos['y'])
        qx, qy, qz, qw = _yaw_to_quat(float(pos.get('theta', 0.0)))
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.nav_in_flight = True
        target_seq = node['sequenceId']
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(lambda f, seq=target_seq: self._on_goal_response(f, seq))

    def _on_goal_response(self, future, target_seq: int):
        try:
            goal_handle = future.result()
        except Exception as exc:
            with self._lock:
                self.nav_in_flight = False
                self.last_nav_error = f'navGoalSendFailed: {exc}'
            return

        if not goal_handle.accepted:
            with self._lock:
                self.nav_in_flight = False
                self.last_nav_error = 'navGoalRejected'
            return

        with self._lock:
            self.nav_goal_handle = goal_handle
        res_fut = goal_handle.get_result_async()
        res_fut.add_done_callback(lambda f, seq=target_seq: self._on_goal_result(f, seq))

    def _on_goal_result(self, future, target_seq: int):
        try:
            result = future.result()
            status = result.status
        except Exception:
            status = GoalStatus.STATUS_ABORTED

        with self._lock:
            self.nav_in_flight = False
            self.nav_goal_handle = None
            if self.active_order is None:
                return
            nodes = sorted(self.active_order['nodes'], key=lambda n: n['sequenceId'])
            edges = sorted(self.active_order['edges'], key=lambda e: e['sequenceId'])
            if self.current_node_idx < 0 or self.current_node_idx >= len(nodes):
                return
            cur_node = nodes[self.current_node_idx]
            if cur_node['sequenceId'] != target_seq:
                return  # Stale result from pass-through or replaced order

            if status == GoalStatus.STATUS_SUCCEEDED:
                self._mark_node_reached_locked(cur_node, edges)
                actions = cur_node.get('actions', [])
                if actions:
                    act = actions[0]
                    atype = act['actionType']
                    params = {p['key']: p['value'] for p in act.get('actionParameters', []) if 'key' in p}
                    if atype == 'confirmDelivery':
                        self._mark_action_status_locked(act['actionId'], 'RUNNING', 'Waiting for delivery confirmation')
                        self.waiting_for_action = act
                        t_sec = float(params.get('timeoutSec', 0.0))
                        self.wait_until_wall = (time.monotonic() + t_sec) if t_sec > 0 else None
                        return
                    elif atype == 'wait':
                        dur = float(params.get('durationSec', 3.0))
                        self._mark_action_status_locked(act['actionId'], 'RUNNING', f'Waiting {dur:.1f}s')
                        self.waiting_for_action = act
                        self.wait_until_wall = time.monotonic() + max(0.5, dur)
                        return
                    else:
                        self._mark_action_status_locked(act['actionId'], 'FINISHED', f'{atype} completed')

                self.current_node_idx += 1
                if self.current_node_idx >= len(nodes):
                    self._finish_order_locked()
            elif status == GoalStatus.STATUS_CANCELED:
                pass  # Paused or superseded
            else:
                self.last_nav_error = f'nav2Aborted(status={status}) at {cur_node["nodeId"]}'
                self.get_logger().warning(self.last_nav_error)

    def _mark_node_reached_locked(self, node: Dict[str, Any], edges: List[Dict[str, Any]]):
        self.last_node_id = node['nodeId']
        self.last_node_seq = int(node['sequenceId'])
        self.node_states = [ns for ns in self.node_states if ns['sequenceId'] > self.last_node_seq]
        self.edge_states = [es for es in self.edge_states if es['sequenceId'] > self.last_node_seq]

    def _mark_action_status_locked(self, action_id: str, status: str, desc: str = ''):
        for a in self.action_states:
            if a['actionId'] == action_id:
                a['actionStatus'] = status
                a['resultDescription'] = desc

    def _finish_order_locked(self):
        self._publish_speed_limit(None)
        self.active_order = None
        self.current_node_idx = -1
        self.waiting_for_action = None
        self.wait_until_wall = None
        self.get_logger().info(f'Completed VDA5050 Order {self.order_id}')

    def _cancel_nav_goal(self):
        with self._lock:
            self._cancel_nav_goal_locked()

    def _cancel_nav_goal_locked(self):
        if self.nav_goal_handle is not None:
            try:
                self.nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.nav_goal_handle = None
        self.nav_in_flight = False

    # ------------------------------------------------------------------
    # VDA5050 Publishers
    # ------------------------------------------------------------------
    def _build_errors(self) -> List[Dict[str, Any]]:
        errs: List[Dict[str, Any]] = []
        now = time.monotonic()
        if self.last_scan_wall is None or (now - self.last_scan_wall) > 2.5:
            errs.append({
                'errorType': 'sensorTimeout',
                'errorLevel': 'WARNING',
                'errorDescription': 'No /scan messages received recently',
            })
        if self.last_odom_wall is None or (now - self.last_odom_wall) > 2.5:
            errs.append({
                'errorType': 'baseTimeout',
                'errorLevel': 'WARNING',
                'errorDescription': 'No /odom messages received recently',
            })
        if self.last_nav_error:
            errs.append({
                'errorType': 'navigationError',
                'errorLevel': 'WARNING',
                'errorDescription': self.last_nav_error,
            })
        return errs

    def _publish_state(self):
        now = time.monotonic()
        with self._lock:
            driving = abs(self.vx) > 0.01 or abs(self.omega) > 0.02 or self.nav_in_flight
            if self.manual_active:
                op_mode = 'MANUAL'
            elif self.active_order is not None or self.nav_in_flight:
                op_mode = 'AUTOMATIC'
            else:
                op_mode = 'SEMIAUTOMATIC'

            state = make_header(self.manufacturer, self.serial)
            state.update({
                'orderId': self.order_id,
                'orderUpdateId': self.order_update_id,
                'lastNodeId': self.last_node_id,
                'lastNodeSequenceId': self.last_node_seq,
                'driving': bool(driving),
                'paused': bool(self.paused),
                'newBaseRequest': False,
                'operatingMode': op_mode,
                'nodeStates': list(self.node_states),
                'edgeStates': list(self.edge_states),
                'actionStates': list(self.action_states),
                'batteryState': {
                    'batteryCharge': 100.0,
                    'charging': False,
                    'reach': None,
                },
                'errors': self._build_errors(),
                'safetyState': {
                    'eStop': 'MANUAL' if self.estop else 'NONE',
                    'fieldViolation': False,
                },
                'agvPosition': {
                    'x': round(self.pose_x, 4),
                    'y': round(self.pose_y, 4),
                    'theta': round(self.pose_yaw, 4),
                    'mapId': self.map_id,
                    'positionInitialized': bool(self.position_initialized),
                    'localizationScore': float(self.localization_score),
                },
                'velocity': {
                    'vx': round(self.vx, 3),
                    'vy': 0.0,
                    'omega': round(self.omega, 3),
                },
            })

        raw = json.dumps(state)
        msg = String()
        msg.data = raw
        self.state_pub.publish(msg)
        self._mqtt_pub('state', state)

        # Health summary for dashboard HUD
        sys_info = _read_pi_telemetry()
        health = {
            'scan_hz': self.scan_hz,
            'scan_ok': self.last_scan_wall is not None and (now - self.last_scan_wall) <= 2.5,
            'odom_ok': self.last_odom_wall is not None and (now - self.last_odom_wall) <= 2.5,
            'localization_score': self.localization_score,
            'manual_active': self.manual_active,
            'estop': self.estop,
            'paused': self.paused,
            'waiting_confirmation': bool(
                self.waiting_for_action and self.waiting_for_action.get('actionType') == 'confirmDelivery'
            ),
            **sys_info,
        }
        hmsg = String()
        hmsg.data = json.dumps(health)
        self.health_pub.publish(hmsg)

    def _publish_vis(self):
        vis = make_header(self.manufacturer, self.serial)
        vis.update({
            'agvPosition': {
                'x': round(self.pose_x, 4),
                'y': round(self.pose_y, 4),
                'theta': round(self.pose_yaw, 4),
                'mapId': self.map_id,
                'positionInitialized': bool(self.position_initialized),
            },
            'velocity': {
                'vx': round(self.vx, 3),
                'vy': 0.0,
                'omega': round(self.omega, 3),
            },
        })
        msg = String()
        msg.data = json.dumps(vis)
        self.vis_pub.publish(msg)
        self._mqtt_pub('visualization', vis)

    def _publish_connection(self):
        conn = build_connection('ONLINE', self.manufacturer, self.serial)
        msg = String()
        msg.data = json.dumps(conn)
        self.conn_pub.publish(msg)
        self._mqtt_pub('connection', conn, retain=True)

    def _publish_factsheet(self):
        fact = build_factsheet(self.manufacturer, self.serial)
        msg = String()
        msg.data = json.dumps(fact)
        self.fact_pub.publish(msg)
        self._mqtt_pub('factsheet', fact, retain=True)

    def destroy_node(self):
        conn = build_connection('OFFLINE', self.manufacturer, self.serial)
        self._mqtt_pub('connection', conn, retain=True)
        if self.mqtt_client is not None:
            try:
                self.mqtt_client.loop_stop()
                self.mqtt_client.disconnect()
            except Exception:
                pass
        super().destroy_node()


def main():
    rclpy.init()
    node = Vda5050BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
