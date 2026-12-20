#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import struct
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState

RX_PACKET_SIZE = 14
TX_PACKET_SIZE = 83

def calculate_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF

def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    cy = math.cos(yaw * 0.5); sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5); sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5); sr = math.sin(roll * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


BNO055_STAT_OK = 1
BNO055_STATUS_NAMES = {
    0: 'NOT_INIT',
    1: 'OK',
    2: 'ERR_NACK',
    3: 'ERR_BAD_ID',
    4: 'ERR_BUS_BUSY',
    5: 'ERR_SCL_LOW',
    6: 'ERR_SDA_LOW',
}

MAX_LINEAR_VEL = 1.5
MAX_ANGULAR_VEL = 6.0
MAX_GYRO_DEG = 400.0
WARN_THROTTLE_SEC = 2.0


def is_odom_valid(
    x: float, y: float, theta: float, linear_v: float, angular_w: float
) -> bool:
    """Validate wheel odometry fields independently from IMU measurements."""
    if not all(math.isfinite(v) for v in (x, y, theta, linear_v, angular_w)):
        return False
    if abs(linear_v) > MAX_LINEAR_VEL or abs(angular_w) > MAX_ANGULAR_VEL:
        return False
    return True


def is_imu_valid(
    imu_status: int,
    imu_yaw: float,
    imu_pitch: float,
    imu_roll: float,
    imu_gx: float,
    imu_gy: float,
    imu_gz: float,
) -> bool:
    """Validate BNO055 status and measurements independently from wheel odometry."""
    if imu_status != BNO055_STAT_OK:
        return False
    if not all(
        math.isfinite(v)
        for v in (imu_yaw, imu_pitch, imu_roll, imu_gx, imu_gy, imu_gz)
    ):
        return False
    if abs(imu_gz) > MAX_GYRO_DEG:
        return False
    return True


def filter_stationary_gyro_deg(
    imu_gz_deg: float,
    linear_v: float,
    angular_w: float,
    cmd_v: float,
    cmd_w: float,
    encoders_unchanged: bool,
    deadband_deg: float,
) -> float:
    """Zero small stationary gyro bias so EKF yaw does not drift while the robot is at rest."""
    if (
        deadband_deg > 0.0
        and encoders_unchanged
        and abs(linear_v) < 0.005
        and abs(angular_w) < 0.005
        and abs(cmd_v) < 0.005
        and abs(cmd_w) < 0.005
        and abs(imu_gz_deg) < deadband_deg
    ):
        return 0.0
    return imu_gz_deg


class STM32SerialBridge(Node):
    def __init__(self, serial_port=None):
        super().__init__('stm32_serial_bridge')
        self.declare_parameter('port', '/dev/ttyS2')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('uart_rx_timeout', 0.50)
        self.declare_parameter('ticks_per_rev', 1760.0)
        self.declare_parameter('invert_imu_yaw', True)
        self.declare_parameter('invert_imu_gz', False)
        self.declare_parameter('invert_steering', False)
        self.declare_parameter('reset_odom_on_startup', True)
        self.declare_parameter('stationary_gyro_deadband_deg', 3.0)

        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.cmd_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self.uart_rx_timeout = float(self.get_parameter('uart_rx_timeout').value)
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value
        self.invert_imu_yaw = self.get_parameter('invert_imu_yaw').value
        self.invert_imu_gz = self.get_parameter('invert_imu_gz').value
        self.invert_steering = self.get_parameter('invert_steering').value
        self.stationary_gyro_deadband_deg = float(self.get_parameter('stationary_gyro_deadband_deg').value)

        if serial_port is not None:
            self.ser = serial_port
        else:
            try:
                self.ser = serial.Serial(self.port, self.baudrate, timeout=0.002)
                self.ser.reset_input_buffer()
                self.get_logger().info(f'Da ket noi thanh cong voi STM32 tai {self.port} @ {self.baudrate}')
            except Exception as e:
                self.get_logger().fatal(f'Loi cong UART {self.port}: {e}')
                raise SystemExit(1)

        self.rx_buffer = bytearray()
        self.seq_id = 0
        self.target_v = 0.0
        self.target_w = 0.0
        self.last_sent_v = 0.0
        self.last_sent_w = 0.0
        self.start_time = self.get_clock().now()
        self.last_cmd_time = self.start_time
        self.last_rx_time = None
        self.uart_online = False
        self.last_uart_warn_time = None
        self.last_odom_warn_time = None
        self.last_imu_warn_time = None
        self.last_x = 0.0
        self.last_y = 0.0
        self.last_theta = 0.0
        self.last_encoders = None
        self.last_imu_status = None
        self.stm32_state = 0
        self.startup_reset_count = 5 if self.get_parameter('reset_odom_on_startup').value else 0

        self.odom_pub = self.create_publisher(Odometry, 'odom/unfiltered', 20)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 20)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 20)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        
        self.tx_timer = self.create_timer(0.020, self.tx_timer_callback)
        self.rx_timer = self.create_timer(0.005, self.rx_timer_callback)

    def _should_warn(self, last_warn_time, now) -> bool:
        if last_warn_time is None:
            return True
        return (now - last_warn_time).nanoseconds * 1e-9 >= WARN_THROTTLE_SEC

    def cmd_vel_callback(self, msg: Twist):
        self.target_v = float(msg.linear.x)
        self.target_w = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def publish_odom(
        self,
        x: float,
        y: float,
        theta: float,
        linear_v: float,
        angular_w: float,
        stamp=None,
    ):
        now_msg = stamp if stamp is not None else self.get_clock().now().to_msg()
        odom_msg = Odometry()
        odom_msg.header.stamp = now_msg
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_footprint'
        odom_msg.pose.pose.position.x = float(x)
        odom_msg.pose.pose.position.y = float(y)
        odom_msg.pose.pose.orientation = euler_to_quaternion(0.0, 0.0, float(theta))
        odom_msg.twist.twist.linear.x = float(linear_v)
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.angular.z = float(angular_w)
        odom_msg.pose.covariance[0] = 0.005
        odom_msg.pose.covariance[7] = 0.005
        odom_msg.pose.covariance[14] = 1e-3
        odom_msg.pose.covariance[21] = 1e-3
        odom_msg.pose.covariance[28] = 1e-3
        odom_msg.pose.covariance[35] = 0.05
        odom_msg.twist.covariance[0] = 0.002
        odom_msg.twist.covariance[7] = 0.002
        odom_msg.twist.covariance[14] = 1e-3
        odom_msg.twist.covariance[21] = 1e-3
        odom_msg.twist.covariance[28] = 1e-3
        # Option 3A: high wheel vyaw variance (0.5 vs IMU 0.0005) so EKF trusts IMU
        # when healthy and automatically falls back to wheel vyaw when IMU is absent/NaN.
        odom_msg.twist.covariance[35] = 0.5
        self.odom_pub.publish(odom_msg)

    def publish_imu(
        self,
        imu_roll: float,
        imu_pitch: float,
        imu_yaw: float,
        imu_gx: float,
        imu_gy: float,
        imu_gz: float,
        stamp=None,
    ):
        now_msg = stamp if stamp is not None else self.get_clock().now().to_msg()
        imu_msg = Imu()
        imu_msg.header.stamp = now_msg
        imu_msg.header.frame_id = 'imu_link'
        yaw_rad = math.radians(-imu_yaw if self.invert_imu_yaw else imu_yaw)
        yaw_rad = math.atan2(math.sin(yaw_rad), math.cos(yaw_rad))
        imu_msg.orientation = euler_to_quaternion(math.radians(imu_roll), math.radians(imu_pitch), yaw_rad)
        imu_msg.orientation_covariance[0] = 0.001
        imu_msg.orientation_covariance[4] = 0.001
        imu_msg.orientation_covariance[8] = 0.0005
        imu_msg.angular_velocity.x = math.radians(imu_gx)
        imu_msg.angular_velocity.y = math.radians(imu_gy)
        imu_msg.angular_velocity.z = math.radians(-imu_gz if self.invert_imu_gz else imu_gz)
        imu_msg.angular_velocity_covariance[0] = 0.001
        imu_msg.angular_velocity_covariance[4] = 0.001
        imu_msg.angular_velocity_covariance[8] = 0.0005
        self.imu_pub.publish(imu_msg)

    def tx_timer_callback(self):
        now = self.get_clock().now()
        dt_cmd = (now - self.last_cmd_time).nanoseconds * 1e-9
        dt_rx = (
            (now - self.last_rx_time).nanoseconds * 1e-9
            if self.last_rx_time is not None
            else float('inf')
        )
        rx_alive = (self.last_rx_time is not None) and (dt_rx <= self.uart_rx_timeout)

        if not rx_alive:
            v_send = 0.0
            w_cmd = 0.0
            w_send = 0.0
            cmd_blocked = (dt_cmd <= self.cmd_timeout) and (
                abs(self.target_v) > 1e-4 or abs(self.target_w) > 1e-4
            )
            blocked_note = (
                f' (chan lenh /cmd_vel v={self.target_v:.2f}, w={self.target_w:.2f})'
                if cmd_blocked
                else ''
            )
            if self.uart_online:
                self.uart_online = False
                self.last_uart_warn_time = now
                self.get_logger().error(
                    f'Mat ket noi UART RX tu STM32 (dt_rx={dt_rx:.2f}s > {self.uart_rx_timeout:.2f}s)'
                    f' - khoa chuyen dong (v=0, w=0) va dung xuat /odom/unfiltered{blocked_note}'
                )
            else:
                dt_uptime = (now - self.start_time).nanoseconds * 1e-9
                if (dt_uptime > self.uart_rx_timeout or cmd_blocked) and self._should_warn(
                    self.last_uart_warn_time, now
                ):
                    self.last_uart_warn_time = now
                    rx_desc = f'{dt_rx:.2f}s' if self.last_rx_time is not None else 'chua co frame'
                    self.get_logger().error(
                        f'UART RX STM32 offline ({rx_desc} > {self.uart_rx_timeout:.2f}s)'
                        f' - giu khoa chuyen dong (v=0, w=0){blocked_note}'
                    )
        else:
            v_send = 0.0 if dt_cmd > self.cmd_timeout else self.target_v
            w_cmd = 0.0 if dt_cmd > self.cmd_timeout else self.target_w
            w_send = -w_cmd if self.invert_steering else w_cmd

        self.last_sent_v = v_send
        self.last_sent_w = w_cmd

        control_flag = 0x00
        if self.startup_reset_count > 0:
            control_flag |= (0x01 | 0x04)
            if rx_alive:
                self.startup_reset_count -= 1
        if rx_alive and self.stm32_state in (3, 4):
            control_flag |= 0x01

        payload = struct.pack('<BBBffB', 0xAA, 0x55, self.seq_id, v_send, w_send, control_flag)
        packet = payload + struct.pack('<H', calculate_crc16(payload))
        try:
            self.ser.write(packet)
            self.seq_id = (self.seq_id + 1) & 0xFF
        except Exception:
            pass

    def rx_timer_callback(self):
        try:
            waiting = self.ser.in_waiting
            if waiting > 0:
                self.rx_buffer.extend(self.ser.read(waiting))
        except Exception:
            return

        while len(self.rx_buffer) >= TX_PACKET_SIZE:
            if self.rx_buffer[0] != 0x55 or self.rx_buffer[1] != 0xAA:
                del self.rx_buffer[0]
                continue
            packet = bytes(self.rx_buffer[:TX_PACKET_SIZE])
            if struct.unpack_from('<H', packet, 81)[0] != calculate_crc16(packet[:81]):
                del self.rx_buffer[:2]
                continue
            del self.rx_buffer[:TX_PACKET_SIZE]
            self.parse_and_publish(packet)

    def parse_and_publish(self, packet: bytes):
        fields = struct.unpack_from('<BBBI5f4iB9fB', packet, 0)
        x, y, theta, linear_v, angular_w = fields[4:9]
        enc_fl, enc_fr, enc_rl, enc_rr = fields[9:13]
        self.stm32_state = fields[13]
        imu_yaw, imu_pitch, imu_roll, imu_gx, imu_gy, imu_gz, imu_ax, imu_ay, imu_az = fields[14:23]
        imu_status = fields[23]

        # Frame da qua CRC-16: cap nhat trang thai song UART RX ngay ca khi IMU hoac Odom co truong NaN
        now = self.get_clock().now()
        now_msg = now.to_msg()
        self.last_rx_time = now
        if not self.uart_online:
            self.uart_online = True
            self.last_uart_warn_time = None
            self.get_logger().info('Da ket noi / khoi phuc UART RX tu STM32 - mo khoa dieu khien')

        # 1. Xuat /joint_states tu 4 encoder (doc lap voi IMU)
        encoders = (enc_fl, enc_fr, enc_rl, enc_rr)
        encoders_unchanged = (self.last_encoders is not None and encoders == self.last_encoders)
        self.last_encoders = encoders

        rad_per_tick = (2.0 * math.pi) / self.ticks_per_rev
        joint_msg = JointState()
        joint_msg.header.stamp = now_msg
        joint_msg.name = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']
        joint_msg.position = [float(e) * rad_per_tick for e in encoders]
        self.joint_pub.publish(joint_msg)

        # 2. Kiem tra va xuat odometry banh xe (doc lap voi IMU)
        odom_ok = is_odom_valid(x, y, theta, linear_v, angular_w)
        if odom_ok:
            self.last_x = float(x)
            self.last_y = float(y)
            self.last_theta = float(theta)
            self.publish_odom(x, y, theta, linear_v, angular_w, stamp=now_msg)
        elif self._should_warn(self.last_odom_warn_time, now):
            self.last_odom_warn_time = now
            self.get_logger().warn(
                f'Goi odometry banh bat thuong (v={linear_v}, w={angular_w}) - bo qua /odom/unfiltered'
            )

        # 3. Kiem tra trang thai va gia tri IMU rieng (khong lam mat odom/encoder khi IMU loi/NaN)
        if imu_status != self.last_imu_status:
            status_name = BNO055_STATUS_NAMES.get(imu_status, f'UNKNOWN_{imu_status}')
            if imu_status == BNO055_STAT_OK:
                self.get_logger().info(f'BNO055 trang thai: {imu_status} ({status_name})')
            else:
                self.get_logger().warn(f'BNO055 chua san sang / loi I2C: {imu_status} ({status_name}) - tam dung phat /imu/data')
            self.last_imu_status = imu_status

        imu_ok = is_imu_valid(imu_status, imu_yaw, imu_pitch, imu_roll, imu_gx, imu_gy, imu_gz)
        if imu_ok:
            if odom_ok:
                imu_gz_filtered = filter_stationary_gyro_deg(
                    imu_gz_deg=imu_gz,
                    linear_v=linear_v,
                    angular_w=angular_w,
                    cmd_v=self.last_sent_v,
                    cmd_w=self.last_sent_w,
                    encoders_unchanged=encoders_unchanged,
                    deadband_deg=self.stationary_gyro_deadband_deg,
                )
            else:
                imu_gz_filtered = imu_gz
            self.publish_imu(
                imu_roll, imu_pitch, imu_yaw, imu_gx, imu_gy, imu_gz_filtered, stamp=now_msg
            )
        elif imu_status == BNO055_STAT_OK and self._should_warn(self.last_imu_warn_time, now):
            self.last_imu_warn_time = now
            self.get_logger().warn(
                f'Du lieu IMU khong hop le (yaw={imu_yaw}, gz={imu_gz}) - bo qua /imu/data, giu nguyen odom banh (EKF fallback vyaw)'
            )

    def send_emergency_stop(self):
        if self.ser and self.ser.is_open:
            p = struct.pack('<BBBffB', 0xAA, 0x55, self.seq_id, 0.0, 0.0, 0x00)
            self.ser.write(p + struct.pack('<H', calculate_crc16(p)))

def main(args=None):
    rclpy.init(args=args)
    node = STM32SerialBridge()
    try: 
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): 
        pass
    finally:
        node.send_emergency_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
