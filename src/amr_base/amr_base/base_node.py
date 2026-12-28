import math
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Int64MultiArray

NL = bytes((10,))


def rpy_to_rot(roll_deg: float, pitch_deg: float, yaw_deg: float):
    r, p, y = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rot_vec(R, v):
    x, y, z = v
    return (
        R[0][0] * x + R[0][1] * y + R[0][2] * z,
        R[1][0] * x + R[1][1] * y + R[1][2] * z,
        R[2][0] * x + R[2][1] * y + R[2][2] * z,
    )


class BaseNode(Node):
    def __init__(self):
        super().__init__('amr_base')
        self.port = self.declare_parameter('port', '/dev/esp32').value
        self.r = self.declare_parameter('wheel_radius', 0.070).value
        self.w = self.declare_parameter('wheel_separation', 0.470).value
        self.steps_per_rev = self.declare_parameter('steps_per_wheel_rev', 8000.0).value
        self.max_wheel = self.declare_parameter('max_wheel_rad_s', 7.0).value
        # Chassis orientation relative to ESP32 motor/encoder wiring.
        # Inverting both wheels + swapping channels flips forward/backward
        # while keeping left/right (CCW/CW) turn direction unchanged.
        self.swap_wheels = self.declare_parameter('swap_wheels', True).value
        self.invert_left = self.declare_parameter('invert_left', True).value
        self.invert_right = self.declare_parameter('invert_right', True).value
        # IMU frame alignment (rotation from physical MPU6050 axes to imu_link REP-103)
        self.imu_frame_id = self.declare_parameter('imu_frame_id', 'imu_link').value
        imu_roll = self.declare_parameter('imu_roll_deg', 0.0).value
        imu_pitch = self.declare_parameter('imu_pitch_deg', 0.0).value
        imu_yaw = self.declare_parameter('imu_yaw_deg', 0.0).value
        self.imu_rot = rpy_to_rot(imu_roll, imu_pitch, imu_yaw)

        self.ser = serial.Serial()
        self.ser.port = self.port
        self.ser.baudrate = 115200
        self.ser.timeout = 0
        self.ser.dtr = False   # keep ESP32 out of reset
        self.ser.rts = False
        self.ser.open()
        self.buf = b''
        self.ser.write(b'Z' + NL + b'T 1' + NL)

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd = self.get_clock().now()
        self.prev_l = None
        self.prev_r = None
        self.prev_t = None
        self.last_odom = None
        self.x = self.y = self.th = 0.0

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.diag_pub = self.create_publisher(Int64MultiArray, 'wheel_diag', 10)
        self.create_service(Trigger, '~/calibrate_imu', self.on_calibrate_imu)
        self.tf = TransformBroadcaster(self)
        self.create_timer(0.05, self.send_cmd)    # 20 Hz commands
        self.create_timer(0.01, self.read_serial) # 100 Hz serial polling
        self.get_logger().info(
            f'amr_base on {self.port}: r={self.r} W={self.w} steps/rev={self.steps_per_rev} '
            f'swap={self.swap_wheels} inv=({self.invert_left},{self.invert_right})'
        )

    def on_cmd(self, msg):
        self.cmd_v = msg.linear.x
        self.cmd_w = msg.angular.z
        self.last_cmd = self.get_clock().now()

    def send_cmd(self):
        t_now = self.get_clock().now()
        if self.last_odom is None or (t_now - self.last_odom).nanoseconds > 1e9:
            self.ser.write(b'T 1' + NL)   # (re)enable telemetry until odom flows
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        v, w = (self.cmd_v, self.cmd_w) if age < 0.5 else (0.0, 0.0)
        wl = (v - w * self.w / 2.0) / self.r
        wr = (v + w * self.w / 2.0) / self.r
        if self.invert_left:
            wl = -wl
        if self.invert_right:
            wr = -wr
        m1, m2 = (wr, wl) if self.swap_wheels else (wl, wr)
        m1 = max(-self.max_wheel, min(self.max_wheel, m1))
        m2 = max(-self.max_wheel, min(self.max_wheel, m2))
        self.ser.write(f'V {m1:.3f} {m2:.3f}'.encode() + NL)

    def read_serial(self):
        self.buf += self.ser.read(1024)
        while NL in self.buf:
            line, self.buf = self.buf.split(NL, 1)
            parts = line.decode(errors='ignore').split()
            if len(parts) == 5 and parts[0] == 'O':
                self.on_odom(int(parts[1]), int(parts[2]))
                self.diag_pub.publish(Int64MultiArray(data=[int(p) for p in parts[1:5]]))
            elif len(parts) == 7 and parts[0] == 'M':
                try:
                    self.on_imu(
                        float(parts[1]), float(parts[2]), float(parts[3]),
                        float(parts[4]), float(parts[5]), float(parts[6]),
                    )
                except ValueError:
                    pass
            elif parts:
                self.get_logger().info('esp32: ' + ' '.join(parts))

    def on_calibrate_imu(self, _req, res):
        self.ser.write(b'C' + NL)
        res.success = True
        res.message = 'Calibration started on ESP32; keep robot still ~1s and check amr_base log.'
        return res

    def on_imu(self, ax, ay, az, gx, gy, gz):
        ax, ay, az = rot_vec(self.imu_rot, (ax, ay, az))
        gx, gy, gz = rot_vec(self.imu_rot, (gx, gy, gz))
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame_id
        msg.orientation_covariance[0] = -1.0  # raw accel+gyro, no fused orientation
        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance[0] = 1e-4
        msg.angular_velocity_covariance[4] = 1e-4
        msg.angular_velocity_covariance[8] = 1e-4
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance[0] = 1e-2
        msg.linear_acceleration_covariance[4] = 1e-2
        msg.linear_acceleration_covariance[8] = 1e-2
        self.imu_pub.publish(msg)

    def on_odom(self, s1, s2):
        now = self.get_clock().now()
        self.last_odom = now
        sl, sr = (s2, s1) if self.swap_wheels else (s1, s2)
        if self.invert_left:
            sl = -sl
        if self.invert_right:
            sr = -sr
        rad_l = sl / self.steps_per_rev * 2.0 * math.pi
        rad_r = sr / self.steps_per_rev * 2.0 * math.pi
        if self.prev_l is None:
            self.prev_l, self.prev_r, self.prev_t = rad_l, rad_r, now
            return
        dl = (rad_l - self.prev_l) * self.r
        dr = (rad_r - self.prev_r) * self.r
        dt = (now - self.prev_t).nanoseconds * 1e-9
        self.prev_l, self.prev_r, self.prev_t = rad_l, rad_r, now
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.w
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th += dth
        qz, qw = math.sin(self.th / 2.0), math.cos(self.th / 2.0)
        stamp = now.to_msg()

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf.sendTransform(t)

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x = self.x
        o.pose.pose.position.y = self.y
        o.pose.pose.orientation.z = qz
        o.pose.pose.orientation.w = qw
        if dt > 0:
            o.twist.twist.linear.x = ds / dt
            o.twist.twist.angular.z = dth / dt
        self.odom_pub.publish(o)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [rad_l, rad_r]
        self.js_pub.publish(js)

    def destroy_node(self):
        self.ser.write(b'S' + NL + b'T 0' + NL)
        super().destroy_node()


def main():
    rclpy.init()
    node = BaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
