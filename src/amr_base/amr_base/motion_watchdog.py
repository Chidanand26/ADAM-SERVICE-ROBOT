"""Motion watchdog: E-STOP when wheels are commanded but do not turn.

Compares step pulses sent by the ESP32 with encoder counts (from /wheel_diag,
published by base_node as [stepsL, stepsR, encL, encR]). If, over a time window,
the steps say the wheel should have turned but the encoder barely moved
(dead battery, driver alarm, loose PUL wire...), it latches the software E-STOP
via /safety/estop and reports why on /safety/motion_fault.

Additive only: it reads one topic and uses the existing E-STOP path of cmd_vel_mux.
"""
import collections

ENC_PER_STEP = 2.5  # 4000 encoder counts / 1600 steps per motor revolution


class StallDetector:
    def __init__(self, window_s=0.6, min_steps=400, min_ratio=0.3, reset_jump=20000):
        self.window_s = window_s
        self.min_steps = min_steps      # ~0.05 wheel rev, about 2 cm of travel
        self.min_ratio = min_ratio      # encoder must show at least 30% of expected motion
        self.reset_jump = reset_jump    # bigger jumps = ESP32 reset, not motion
        self.samples = collections.deque()

    def reset(self):
        self.samples.clear()

    def update(self, t, steps, enc):
        """Add a sample; return a fault string or None."""
        if self.samples:
            _, s_prev, e_prev = self.samples[-1]
            if abs(steps - s_prev) > self.reset_jump or abs(enc - e_prev) > self.reset_jump * ENC_PER_STEP:
                self.samples.clear()  # counters reset (ESP32 reboot) -> start over
        self.samples.append((t, steps, enc))
        while len(self.samples) > 2 and t - self.samples[1][0] >= self.window_s:
            self.samples.popleft()
        t0, s0, e0 = self.samples[0]
        if t - t0 < self.window_s:
            return None
        d_steps = abs(steps - s0)
        d_enc = abs(enc - e0)
        if d_steps < self.min_steps:
            return None
        expected = d_steps * ENC_PER_STEP
        if d_enc < self.min_ratio * expected:
            return 'wheel not turning: %d steps sent, encoder moved %d of ~%d counts' % (d_steps, d_enc, int(expected))
        return None


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, Int64MultiArray, String

    class MotionWatchdog(Node):
        def __init__(self):
            super().__init__('motion_watchdog')
            self.enabled = self.declare_parameter('enabled', True).value
            side = self.declare_parameter('encoder_side', 'left').value
            self.idx = (0, 2) if side == 'left' else (1, 3)
            self.det = StallDetector(
                window_s=self.declare_parameter('window_s', 0.6).value,
                min_steps=self.declare_parameter('min_steps', 400).value,
                min_ratio=self.declare_parameter('min_ratio', 0.3).value,
            )
            self.estop_active = False
            self.estop_pub = self.create_publisher(Bool, 'safety/estop', 10)
            self.fault_pub = self.create_publisher(String, 'safety/motion_fault', 10)
            self.create_subscription(Int64MultiArray, 'wheel_diag', self.on_diag, 10)
            self.create_subscription(Bool, 'safety/estop_active', self.on_estop_active, 10)
            self.get_logger().info('motion_watchdog: %s encoder, enabled=%s' % (side, self.enabled))

        def on_estop_active(self, msg):
            if self.estop_active and not msg.data:
                self.det.reset()  # E-STOP cleared by operator -> fresh window
            self.estop_active = bool(msg.data)

        def on_diag(self, msg):
            if not self.enabled or self.estop_active or len(msg.data) < 4:
                return
            t = self.get_clock().now().nanoseconds * 1e-9
            fault = self.det.update(t, msg.data[self.idx[0]], msg.data[self.idx[1]])
            if fault:
                self.get_logger().error('MOTION FAULT -> E-STOP: ' + fault)
                self.estop_pub.publish(Bool(data=True))
                self.fault_pub.publish(String(data=fault))
                self.det.reset()

    rclpy.init()
    node = MotionWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
