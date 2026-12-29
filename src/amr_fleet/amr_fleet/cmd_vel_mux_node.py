#!/usr/bin/env python3
"""
Safety Command Velocity Mux for ADAM Service Robot.

Ensures manual teleoperation (PS5 DualSense or Dashboard D-Pad) and Software
E-Stop ALWAYS take immediate priority over autonomous Nav2 commands without
requiring external twist_mux packages.

Subscriptions:
  - cmd_vel_teleop (Twist): high priority manual control
  - cmd_vel_nav    (Twist): autonomous Nav2 output
  - safety/estop   (Bool):  latched software emergency stop
  - safety/pause   (Bool):  pauses autonomous cmd_vel_nav

Publications:
  - cmd_vel              (Twist): arbitrated output to amr_base
  - safety/manual_active (Bool):  true when manual teleop holds priority
  - safety/estop_active  (Bool):  true when software E-Stop is engaged
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def _is_nonzero(msg: Twist, eps: float = 1e-4) -> bool:
    return (
        abs(msg.linear.x) > eps
        or abs(msg.linear.y) > eps
        or abs(msg.angular.z) > eps
    )


class CmdVelMuxNode(Node):
    def __init__(self):
        super().__init__('cmd_vel_mux')
        self.teleop_timeout = float(self.declare_parameter('teleop_timeout_s', 0.45).value)
        self.nav_timeout = float(self.declare_parameter('nav_timeout_s', 0.60).value)
        self.publish_hz = float(self.declare_parameter('publish_hz', 20.0).value)

        self.estop = False
        self.paused = False

        self.last_teleop_msg = Twist()
        self.last_teleop_time = None
        self.last_teleop_nonzero_time = None

        self.last_nav_msg = Twist()
        self.last_nav_time = None

        self._prev_manual_active = None
        self._prev_estop_active = None

        self.create_subscription(Twist, 'cmd_vel_teleop', self._on_teleop, 10)
        self.create_subscription(Twist, 'cmd_vel_mux_nav', self._on_nav, 10)
        self.create_subscription(Bool, 'safety/estop', self._on_estop, 10)
        self.create_subscription(Bool, 'safety/pause', self._on_pause, 10)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.manual_pub = self.create_publisher(Bool, 'safety/manual_active', 10)
        self.estop_pub = self.create_publisher(Bool, 'safety/estop_active', 10)

        period = 1.0 / max(5.0, self.publish_hz)
        self.create_timer(period, self._tick)
        self.get_logger().info(
            f'cmd_vel_mux ready: teleop_timeout={self.teleop_timeout}s nav_timeout={self.nav_timeout}s'
        )

    def _on_estop(self, msg: Bool):
        if bool(msg.data) != self.estop:
            self.estop = bool(msg.data)
            self.get_logger().warning(f'Software E-STOP {"ENGAGED" if self.estop else "CLEARED"}')
        if self.estop:
            self.cmd_pub.publish(Twist())

    def _on_pause(self, msg: Bool):
        self.paused = bool(msg.data)
        if self.paused and not self._manual_active():
            self.cmd_pub.publish(Twist())

    def _on_teleop(self, msg: Twist):
        now = self.get_clock().now()
        self.last_teleop_msg = msg
        self.last_teleop_time = now
        if _is_nonzero(msg):
            self.last_teleop_nonzero_time = now

    def _on_nav(self, msg: Twist):
        self.last_nav_msg = msg
        self.last_nav_time = self.get_clock().now()

    def _age(self, stamp) -> float:
        if stamp is None:
            return 1e9
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def _manual_active(self) -> bool:
        if self.last_teleop_nonzero_time is None:
            return False
        return self._age(self.last_teleop_nonzero_time) <= self.teleop_timeout

    def _tick(self):
        manual_active = self._manual_active()
        out = Twist()

        if self.estop:
            out = Twist()
        elif manual_active:
            out = self.last_teleop_msg if self._age(self.last_teleop_time) <= self.teleop_timeout else Twist()
        elif not self.paused and self._age(self.last_nav_time) <= self.nav_timeout:
            out = self.last_nav_msg

        self.cmd_pub.publish(out)

        if manual_active != self._prev_manual_active:
            self._prev_manual_active = manual_active
            b = Bool()
            b.data = manual_active
            self.manual_pub.publish(b)

        if self.estop != self._prev_estop_active:
            self._prev_estop_active = self.estop
            b = Bool()
            b.data = self.estop
            self.estop_pub.publish(b)


def main():
    rclpy.init()
    node = CmdVelMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    if rclpy.ok():
        try:
            node.cmd_pub.publish(Twist())
        except Exception:
            pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
