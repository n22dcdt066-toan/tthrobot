from pathlib import Path
import math
import struct
import sys

import pytest
import yaml
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import Twist

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / 'tthrobot_bringup' / 'scripts'
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import stm32_serial_bridge as bridge_mod  # noqa: E402
import teleop_wasd as teleop_mod  # noqa: E402


class FakeSerial:
    def __init__(self) -> None:
        self.written: list[bytes] = []
        self.is_open = True
        self.in_waiting = 0

    def write(self, data: bytes) -> int:
        self.written.append(bytes(data))
        return len(data)

    def read(self, n: int) -> bytes:
        return b''

    def reset_input_buffer(self) -> None:
        pass


class RecordingPublisher:
    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


def build_rx_packet(
    *,
    seq: int = 1,
    timestamp: int = 1000,
    x: float = 0.0,
    y: float = 0.0,
    theta: float = 0.0,
    linear_v: float = 0.0,
    angular_w: float = 0.0,
    encoders: tuple[int, int, int, int] = (0, 0, 0, 0),
    stm32_state: int = 0,
    imu_yaw: float = 0.0,
    imu_pitch: float = 0.0,
    imu_roll: float = 0.0,
    imu_gx: float = 0.0,
    imu_gy: float = 0.0,
    imu_gz: float = 0.0,
    imu_ax: float = 0.0,
    imu_ay: float = 0.0,
    imu_az: float = 9.81,
    imu_status: int = bridge_mod.BNO055_STAT_OK,
) -> bytes:
    payload = struct.pack(
        '<BBBI5f4iB9fB',
        0x55,
        0xAA,
        seq,
        timestamp,
        x,
        y,
        theta,
        linear_v,
        angular_w,
        *encoders,
        stm32_state,
        imu_yaw,
        imu_pitch,
        imu_roll,
        imu_gx,
        imu_gy,
        imu_gz,
        imu_ax,
        imu_ay,
        imu_az,
        imu_status,
    )
    crc = bridge_mod.calculate_crc16(payload)
    return payload + struct.pack('<H', crc)


def unpack_tx_packet(packet: bytes) -> tuple[int, float, float, int]:
    assert len(packet) == bridge_mod.RX_PACKET_SIZE
    assert packet[0] == 0xAA and packet[1] == 0x55
    crc_expected = bridge_mod.calculate_crc16(packet[:12])
    crc_actual = struct.unpack_from('<H', packet, 12)[0]
    assert crc_actual == crc_expected
    _, _, seq_id, v_send, w_send, control_flag = struct.unpack_from('<BBBffB', packet, 0)
    return seq_id, v_send, w_send, control_flag


@pytest.fixture(scope='module', autouse=True)
def rclpy_session():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def bridge_fixture():
    fake_ser = FakeSerial()
    node = bridge_mod.STM32SerialBridge(serial_port=fake_ser)
    odom_rec = RecordingPublisher()
    imu_rec = RecordingPublisher()
    joint_rec = RecordingPublisher()
    node.odom_pub = odom_rec
    node.imu_pub = imu_rec
    node.joint_pub = joint_rec

    errors: list[str] = []
    warns: list[str] = []
    infos: list[str] = []
    orig_logger = node.get_logger()

    class LoggerSpy:
        def error(self, msg: str) -> None:
            errors.append(msg)
            orig_logger.error(msg)

        def warn(self, msg: str) -> None:
            warns.append(msg)
            orig_logger.warn(msg)

        def info(self, msg: str) -> None:
            infos.append(msg)
            orig_logger.info(msg)

        def __getattr__(self, name: str):
            return getattr(orig_logger, name)

    spy = LoggerSpy()
    node.get_logger = lambda: spy

    try:
        yield node, fake_ser, odom_rec, imu_rec, joint_rec, errors, warns, infos
    finally:
        node.destroy_node()


# --- Bug 1 Tests: teleop_wasd ---


def test_teleop_initial_repeat_delay_does_not_stutter_and_fast_release():
    ctrl = teleop_mod.TeleopController(
        linear_speed=0.15,
        angular_speed=0.90,
        release_timeout=0.20,
        initial_repeat_timeout=0.65,
    )

    cmd, logs = ctrl.handle_input('d', now=10.00)
    assert cmd == pytest.approx((0.0, -0.90))
    assert any("KEY='d'" in m and '-0.90' in m for m in logs)

    # Past 0.45s (Linux initial key-repeat delay) but within 0.65s: must NOT stutter/stop
    cmd, logs = ctrl.handle_input('', now=10.55)
    assert cmd == pytest.approx((0.0, -0.90))
    assert logs == []

    # Second repeat arrives -> switches to fast release_timeout (0.20s) without duplicate start log
    cmd, logs = ctrl.handle_input('d', now=10.56)
    assert cmd == pytest.approx((0.0, -0.90))
    assert logs == []

    # Within fast release_timeout (0.14s < 0.20s): still turning
    cmd, logs = ctrl.handle_input('', now=10.70)
    assert cmd == pytest.approx((0.0, -0.90))
    assert logs == []

    # Past fast release_timeout (0.21s >= 0.20s): stops immediately and logs before/after
    cmd, logs = ctrl.handle_input('', now=10.77)
    assert cmd == (0.0, 0.0)
    assert any('KEY RELEASED' in m and '-0.90' in m and 'STOP' in m for m in logs)

    # Idle polls afterwards must NOT spam zero Twist
    cmd, logs = ctrl.handle_input('', now=10.90)
    assert cmd is None
    assert logs == []


def test_teleop_single_tap_stops_after_initial_timeout():
    ctrl = teleop_mod.TeleopController(
        linear_speed=0.15,
        angular_speed=0.90,
        release_timeout=0.20,
        initial_repeat_timeout=0.65,
    )
    cmd, _ = ctrl.handle_input('w', now=1.00)
    assert cmd == pytest.approx((0.15, 0.0))

    cmd, logs = ctrl.handle_input('', now=1.50)
    assert cmd == pytest.approx((0.15, 0.0))
    assert logs == []

    cmd, logs = ctrl.handle_input('', now=1.66)
    assert cmd == (0.0, 0.0)
    assert any('KEY RELEASED' in m and '0.15' in m and 'STOP' in m for m in logs)


def test_teleop_manual_stop_keys():
    for stop_key in (' ', 'x'):
        ctrl = teleop_mod.TeleopController()
        ctrl.handle_input('w', now=1.0)
        cmd, logs = ctrl.handle_input(stop_key, now=1.1)
        assert cmd == (0.0, 0.0)
        assert any('MANUAL STOP' in m and '0.15' in m and 'STOP' in m for m in logs)

        cmd_after, _ = ctrl.handle_input('', now=1.2)
        assert cmd_after is None


def test_teleop_default_topic_matches_collision_monitor():
    nav_cfg = yaml.safe_load(
        (REPO_ROOT / 'tthrobot_navigation' / 'config' / 'navigation.yaml').read_text()
    )
    cm_in = nav_cfg['collision_monitor']['ros__parameters']['cmd_vel_in_topic']
    assert teleop_mod.DEFAULT_CMD_VEL_TOPIC == cm_in == 'cmd_vel_smoothed'


# --- Bug 2 Tests: stm32_serial_bridge UART RX timeout ---


def test_uart_rx_alive_forwards_cmd_vel(bridge_fixture):
    node, fake_ser, _, _, _, _, _, _ = bridge_fixture
    node.parse_and_publish(build_rx_packet())

    twist = Twist()
    twist.linear.x = 0.15
    twist.angular.z = 0.25
    node.cmd_vel_callback(twist)
    node.tx_timer_callback()

    _, v_send, w_send, _ = unpack_tx_packet(fake_ser.written[-1])
    assert v_send == pytest.approx(0.15)
    assert w_send == pytest.approx(0.25)


def test_uart_rx_timeout_locks_motion_and_stops_fake_odom(bridge_fixture):
    node, fake_ser, odom_rec, _, _, errors, _, _ = bridge_fixture
    node.parse_and_publish(build_rx_packet())
    odom_rec.messages.clear()
    fake_ser.written.clear()
    errors.clear()

    # Simulate 0.75s elapsed with no RX (> 0.50s uart_rx_timeout)
    node.last_rx_time = node.get_clock().now() - Duration(nanoseconds=750_000_000)

    # Fresh /cmd_vel = 0.15 m/s arrives while RX is timed out
    twist = Twist()
    twist.linear.x = 0.15
    twist.angular.z = 0.40
    node.cmd_vel_callback(twist)
    node.tx_timer_callback()

    _, v_send, w_send, _ = unpack_tx_packet(fake_ser.written[-1])
    assert v_send == 0.0
    assert w_send == 0.0
    assert odom_rec.messages == []
    assert node.uart_online is False
    assert any('UART RX' in msg and 'khoa chuyen dong' in msg for msg in errors)


def test_uart_rx_recovery_unlocks_motion(bridge_fixture):
    node, fake_ser, _, _, _, _, _, infos = bridge_fixture
    node.last_rx_time = node.get_clock().now() - Duration(nanoseconds=750_000_000)
    node.tx_timer_callback()
    assert node.uart_online is False

    infos.clear()
    node.parse_and_publish(build_rx_packet(seq=2))
    assert node.uart_online is True
    assert any('khoi phuc UART RX' in msg for msg in infos)

    twist = Twist()
    twist.linear.x = 0.15
    node.cmd_vel_callback(twist)
    node.tx_timer_callback()

    _, v_send, _, _ = unpack_tx_packet(fake_ser.written[-1])
    assert v_send == pytest.approx(0.15)


# --- Bug 3 Tests: Independent IMU validation & EKF Option 3A ---


def test_imu_nan_still_publishes_odom_and_joints(bridge_fixture):
    node, _, odom_rec, imu_rec, joint_rec, _, warns, _ = bridge_fixture
    pkt = build_rx_packet(
        x=1.0,
        y=0.2,
        theta=0.1,
        linear_v=0.15,
        angular_w=0.3,
        encoders=(100, 110, 100, 110),
        imu_yaw=float('nan'),
        imu_status=bridge_mod.BNO055_STAT_OK,
    )
    node.parse_and_publish(pkt)

    assert node.uart_online is True
    assert node.last_rx_time is not None
    assert len(odom_rec.messages) == 1
    assert len(joint_rec.messages) == 1
    assert len(imu_rec.messages) == 0

    odom_msg = odom_rec.messages[0]
    assert odom_msg.pose.pose.position.x == pytest.approx(1.0)
    assert odom_msg.pose.pose.position.y == pytest.approx(0.2)
    assert odom_msg.twist.twist.linear.x == pytest.approx(0.15)
    assert odom_msg.twist.twist.angular.z == pytest.approx(0.3)
    assert odom_msg.twist.covariance[35] == pytest.approx(0.5)

    joint_msg = joint_rec.messages[0]
    rad_per_tick = (2.0 * math.pi) / node.ticks_per_rev
    assert joint_msg.position == pytest.approx([e * rad_per_tick for e in (100, 110, 100, 110)])
    assert any('IMU khong hop le' in msg for msg in warns)


def test_imu_gyro_spike_still_publishes_odom_and_joints(bridge_fixture):
    node, _, odom_rec, imu_rec, joint_rec, _, _, _ = bridge_fixture
    pkt = build_rx_packet(
        linear_v=0.12,
        angular_w=0.20,
        encoders=(200, 200, 200, 200),
        imu_gz=500.0,
        imu_status=bridge_mod.BNO055_STAT_OK,
    )
    node.parse_and_publish(pkt)

    assert len(odom_rec.messages) == 1
    assert len(joint_rec.messages) == 1
    assert len(imu_rec.messages) == 0


def test_valid_packet_publishes_all_three_with_3a_covariance_ratio(bridge_fixture):
    node, _, odom_rec, imu_rec, joint_rec, _, _, _ = bridge_fixture
    pkt = build_rx_packet(
        linear_v=0.15,
        angular_w=0.30,
        encoders=(300, 310, 300, 310),
        imu_yaw=15.0,
        imu_gz=17.2,
        imu_status=bridge_mod.BNO055_STAT_OK,
    )
    node.parse_and_publish(pkt)

    assert len(odom_rec.messages) == 1
    assert len(joint_rec.messages) == 1
    assert len(imu_rec.messages) == 1

    odom_cov_vyaw = odom_rec.messages[0].twist.covariance[35]
    imu_cov_vyaw = imu_rec.messages[0].angular_velocity_covariance[8]
    assert odom_cov_vyaw == pytest.approx(0.5)
    assert imu_cov_vyaw == pytest.approx(0.0005)
    assert odom_cov_vyaw / imu_cov_vyaw == pytest.approx(1000.0)


def test_ekf_yaml_option_3a():
    ekf_cfg = yaml.safe_load(
        (REPO_ROOT / 'tthrobot_base' / 'config' / 'ekf.yaml').read_text()
    )
    params = ekf_cfg['ekf_filter_node']['ros__parameters']
    assert params['odom0_config'][11] is True
    assert params['imu0_config'][11] is True
