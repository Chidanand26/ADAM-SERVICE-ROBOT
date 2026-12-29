#!/usr/bin/env python3
"""The team's trip program (amr_fleet vda5050_bridge) with three problems fixed. ~/amr_ws is not changed:
this file inherits everything from the team's class and replaces only how goals are tracked.

  1. A new goal can replace the current one mid-trip. In the original, the old goal's result was taken
     for the new goal's, so the new goal was sent again and again and kept aborting itself.
  2. A trip that fails MAX_TRIES times ends with a clear message instead of retrying for ever.
  3. The planned path is wiped from the screen when a trip ends, fails, is cancelled or is replaced.
"""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path

from amr_fleet.vda5050_bridge_node import Vda5050BridgeNode

MAX_TRIES = 3
RETRY_AFTER = 2.0        # s between tries at the same stop


class StudioBridge(Vda5050BridgeNode):
    def __init__(self):
        self.token = 0           # number of the newest goal; replies to older goals are ignored
        self.dead = 0            # goals up to this number must be cancelled, even if accepted late
        self.current = None      # token of the goal that counts, None when there is none
        self.replacing = False   # True: the next goal takes over, so do not stop the robot in between
        self.old = None          # goal still running until the next one takes over
        self.old_since = 0.0
        self.tries = 0
        self.hold = 0.0
        self.wipe_at = None
        super().__init__()
        self.plan_pub = self.create_publisher(Path, '/plan', 10)

    # -- path on the screen
    def _wipe(self, retry_in=1.0):
        p = Path()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = 'map'
        self.plan_pub.publish(p)
        self.wipe_at = (time.monotonic() + retry_in) if retry_in else None

    # -- goals
    def _cancel_nav_goal_locked(self):
        if self.nav_goal_handle is not None:
            if self.replacing:
                self._drop_old()
                self.old, self.old_since = self.nav_goal_handle, time.monotonic()
            else:
                self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None
        if not self.replacing:
            self._drop_old()
            self.dead = self.token
        self.current = None
        self.nav_in_flight = False

    def _drop_old(self):
        if self.old is not None:
            self.old.cancel_goal_async()
            self.old = None

    def _send_nav_goal_locked(self, node):
        if time.monotonic() < self.hold or not self.nav_client.wait_for_server(timeout_sec=0.05):
            return
        pos = node['nodePosition']
        goal = NavigateToPose.Goal()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(pos['x'])
        goal.pose.pose.position.y = float(pos['y'])
        yaw = float(pos.get('theta', 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.token += 1
        self.current = token = self.token
        self.nav_in_flight = True
        self.nav_client.send_goal_async(goal).add_done_callback(lambda f: self._on_goal_response(f, token))

    def _on_goal_response(self, future, token):
        try:
            handle = future.result()
        except Exception as exc:                   # noqa: BLE001
            handle, why = None, str(exc)
        else:
            why = 'navigation did not accept the goal'
        with self._lock:
            if handle is not None and handle.accepted:
                if token != self.current:
                    if token <= self.dead or self.current is None:
                        handle.cancel_goal_async()
                    return
                self.nav_goal_handle = handle
                self.old = None                    # Nav2 has dropped it in favour of this one
            else:
                if token == self.current:
                    self._drop_old()               # the new goal was refused: do not carry on to the old one
                    self._failed_locked(why)
                return
        handle.get_result_async().add_done_callback(lambda f: self._on_goal_result(f, token))

    def _on_goal_result(self, future, token):
        try:
            status = future.result().status
        except Exception:                          # noqa: BLE001
            status = GoalStatus.STATUS_ABORTED
        with self._lock:
            if token != self.current:
                return                             # an older goal reporting back
            if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED):
                self.nav_goal_handle = None
                self._failed_locked('Nav2 status %s' % status)
                return
            self.current = None
            node = self._target_locked()
            seq = node['sequenceId'] if node else None
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.tries = 0
                self.last_nav_error = None
        super()._on_goal_result(future, seq)       # arrival, delivery and wait steps: unchanged

    def _target_locked(self):
        if self.active_order is None:
            return None
        nodes = sorted(self.active_order['nodes'], key=lambda n: n['sequenceId'])
        return nodes[self.current_node_idx] if 0 <= self.current_node_idx < len(nodes) else None

    def _failed_locked(self, why):
        self.current = None
        self.nav_in_flight = False
        node = self._target_locked()
        if node is None:
            return
        ahead = [n for n in self.active_order['nodes'] if n['sequenceId'] >= node['sequenceId']]
        goal = next((n for n in ahead if n.get('actions')), ahead[-1])     # the real stop, not a corridor point
        name = goal.get('nodeDescription') or goal['nodeId']
        self.tries += 1
        self.get_logger().warning('Could not reach %s on the way to %s (try %d of %d): %s' % (node['nodeId'], name, self.tries, MAX_TRIES, why))
        if self.tries < MAX_TRIES:
            self.last_nav_error = 'Trouble reaching %s, trying again' % name
            self.hold = time.monotonic() + RETRY_AFTER
            self._wipe(retry_in=0.5)
            return
        self.last_nav_error = 'Could not reach %s' % name
        self.active_order = None
        self.node_states, self.edge_states = [], []
        self.waiting_for_action = self.wait_until_wall = None
        self.current_node_idx = -1
        self.tries = 0
        self._publish_speed_limit(None)
        self._wipe()

    # -- orders
    def _handle_order_json(self, raw):
        before = self.active_order
        self.replacing = True
        try:
            super()._handle_order_json(raw)
        finally:
            self.replacing = False
        if self.active_order is not before:
            self.tries, self.hold = 0, 0.0
            self.last_nav_error = None
            self._wipe(retry_in=None)              # clear previous path; new path is about to be drawn

    def _handle_instant_json(self, raw):
        super()._handle_instant_json(raw)
        try:
            kinds = [a.get('actionType') for a in json.loads(raw).get('actions', [])]
        except (ValueError, AttributeError):
            return
        if 'cancelOrder' in kinds:
            self.tries, self.hold = 0, 0.0
            self._wipe()

    def _finish_order_locked(self):
        super()._finish_order_locked()
        self._wipe()

    def _control_loop(self):
        self.replacing = True                      # passing a corridor point: roll on to the next one
        try:
            super()._control_loop()
        finally:
            self.replacing = False
        now = time.monotonic()
        with self._lock:
            if self.old is not None and self.current is None and now - self.old_since > 1.0:
                self._drop_old()                   # nothing took over: stop
            if self.wipe_at and now > self.wipe_at:
                if self.active_order is None:
                    self._wipe()
                self.wipe_at = None


def main():
    rclpy.init()
    node = StudioBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
