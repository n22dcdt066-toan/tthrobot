#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import select
import sys
import termios
import time
import tty
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist

DEFAULT_CMD_VEL_TOPIC = 'cmd_vel_smoothed'
DEFAULT_INITIAL_REPEAT_TIMEOUT = 0.65
DEFAULT_RELEASE_TIMEOUT = 0.20
DEFAULT_LINEAR_SPEED = 0.15
DEFAULT_ANGULAR_SPEED = 0.90
DEFAULT_POLL_INTERVAL = 0.05

BANNER_TEMPLATE = """
==================================================
           TTHROBOT WASD TELEOP CONTROL
==================================================
  Điều khiển di chuyển:
              [ W ] Tiến
     [ A ] Trái      [ D ] Phải
              [ S ] Lùi

  Rẽ góc chéo:
     [ Q ] Tiến + Trái      [ E ] Tiến + Phải
     [ Z ] Lùi  + Trái      [ C ] Lùi  + Phải

  Phím Dừng:
     [ SPACE ] hoặc [ X ] : Dừng xe ngay lập tức

  Điều chỉnh tốc độ:
     [ + ] hoặc [ = ]     : Tăng tốc độ 10%
     [ - ]                : Giảm tốc độ 10%

  An toàn & Pipeline:
     Topic đích  : {topic} (-> collision_monitor -> /cmd_vel)
     Auto-stop   : Giữ nhịp đầu {initial_timeout:.2f}s | Dừng sau nhả {timeout:.2f}s

  Bấm [ CTRL + C ] để thoát chương trình.
==================================================
"""

moveBindings = {
    'w': (1.0, 0.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0, 0.0),
    'a': (0.0, 0.0, 0.0, 1.0),
    'd': (0.0, 0.0, 0.0, -1.0),
    'q': (1.0, 0.0, 0.0, 1.0),
    'e': (1.0, 0.0, 0.0, -1.0),
    'z': (-1.0, 0.0, 0.0, -1.0),
    'c': (-1.0, 0.0, 0.0, 1.0),
}

stopBindings = {' ', 'x'}

speedBindings = {
    '+': (1.1, 1.1),
    '=': (1.1, 1.1),
    '-': (0.9, 0.9),
}


class TeleopController:
    """Pure state machine for WASD teleop with two-stage dead-man release timeout."""

    def __init__(
        self,
        linear_speed: float = DEFAULT_LINEAR_SPEED,
        angular_speed: float = DEFAULT_ANGULAR_SPEED,
        release_timeout: float = DEFAULT_RELEASE_TIMEOUT,
        initial_repeat_timeout: float = DEFAULT_INITIAL_REPEAT_TIMEOUT,
    ) -> None:
        self.speed = float(linear_speed)
        self.turn = float(angular_speed)
        self.release_timeout = float(release_timeout)
        self.initial_repeat_timeout = float(initial_repeat_timeout)
        self.active_key: Optional[str] = None
        self.x = 0.0
        self.th = 0.0
        self.is_moving = False
        self.repeat_count = 0
        self.last_move_time: Optional[float] = None

    def handle_input(
        self, key: str, now: float
    ) -> tuple[Optional[tuple[float, float]], list[str]]:
        """Process one poll step and return (cmd_vel_tuple_or_None, log_messages)."""
        logs: list[str] = []
        norm_key = key.lower() if key else ''

        if norm_key in moveBindings:
            bx, _, _, bth = moveBindings[norm_key]
            prev_v = self.x * self.speed
            prev_w = self.th * self.turn
            new_v = bx * self.speed
            new_w = bth * self.turn
            self.last_move_time = now
            if self.is_moving and norm_key == self.active_key:
                self.repeat_count += 1
            else:
                self.repeat_count = 0
            if (
                not self.is_moving
                or norm_key != self.active_key
                or (new_v, new_w) != (prev_v, prev_w)
            ):
                logs.append(
                    f"[TELEOP] KEY='{norm_key}' -> CMD (v={new_v:.2f} m/s, w={new_w:.2f} rad/s)"
                )
            self.is_moving = True
            self.active_key = norm_key
            self.x = bx
            self.th = bth
            return (new_v, new_w), logs

        if norm_key in stopBindings:
            prev_v = self.x * self.speed
            prev_w = self.th * self.turn
            self.is_moving = False
            self.active_key = None
            self.x = 0.0
            self.th = 0.0
            self.repeat_count = 0
            self.last_move_time = None
            logs.append(
                f"[TELEOP] MANUAL STOP key={repr(norm_key)} "
                f"(prev v={prev_v:.2f}, w={prev_w:.2f}) -> STOP (v=0.00, w=0.00)"
            )
            return (0.0, 0.0), logs

        if norm_key in speedBindings:
            lin_scale, ang_scale = speedBindings[norm_key]
            self.speed *= lin_scale
            self.turn *= ang_scale
            logs.append(
                f"[TELEOP] SPEED ADJUST key='{norm_key}' -> "
                f"linear={self.speed:.2f} m/s, angular={self.turn:.2f} rad/s"
            )
            if self.is_moving:
                return (self.x * self.speed, self.th * self.turn), logs
            return None, logs

        # No key pressed (or unrecognized key)
        if self.is_moving:
            active_timeout = (
                self.release_timeout
                if self.repeat_count >= 1
                else self.initial_repeat_timeout
            )
            elapsed = (
                now - self.last_move_time
                if self.last_move_time is not None
                else active_timeout
            )
            if elapsed >= active_timeout:
                prev_key = self.active_key
                prev_v = self.x * self.speed
                prev_w = self.th * self.turn
                self.is_moving = False
                self.active_key = None
                self.x = 0.0
                self.th = 0.0
                self.repeat_count = 0
                self.last_move_time = None
                logs.append(
                    f"[TELEOP] KEY RELEASED timeout={elapsed:.2f}s "
                    f"(prev key='{prev_key}', v={prev_v:.2f}, w={prev_w:.2f}) -> STOP (v=0.00, w=0.00)"
                )
                return (0.0, 0.0), logs
            return (self.x * self.speed, self.th * self.turn), logs

        return None, logs


def read_keys(fd: int, timeout: float = DEFAULT_POLL_INTERVAL) -> str:
    """Wait up to timeout for input, then drain all currently queued bytes."""
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return ''
    chunks: list[bytes] = []
    while True:
        chunk = os.read(fd, 64)
        if not chunk:
            break
        chunks.append(chunk)
        ready, _, _ = select.select([fd], [], [], 0)
        if not ready:
            break
    return b''.join(chunks).decode('utf-8', errors='ignore')


def _make_twist(linear_x: float, angular_z: float) -> Twist:
    twist = Twist()
    twist.linear.x = float(linear_x)
    twist.angular.z = float(angular_z)
    return twist


def main():
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    rclpy.init()
    node = rclpy.create_node('teleop_wasd')

    node.declare_parameter('cmd_vel_topic', DEFAULT_CMD_VEL_TOPIC)
    node.declare_parameter('initial_repeat_timeout', DEFAULT_INITIAL_REPEAT_TIMEOUT)
    node.declare_parameter('release_timeout', DEFAULT_RELEASE_TIMEOUT)
    node.declare_parameter('linear_speed', DEFAULT_LINEAR_SPEED)
    node.declare_parameter('angular_speed', DEFAULT_ANGULAR_SPEED)
    node.declare_parameter('poll_interval', DEFAULT_POLL_INTERVAL)

    cmd_vel_topic = str(node.get_parameter('cmd_vel_topic').value)
    initial_repeat_timeout = float(node.get_parameter('initial_repeat_timeout').value)
    release_timeout = float(node.get_parameter('release_timeout').value)
    linear_speed = float(node.get_parameter('linear_speed').value)
    angular_speed = float(node.get_parameter('angular_speed').value)
    poll_interval = float(node.get_parameter('poll_interval').value)

    pub = node.create_publisher(Twist, cmd_vel_topic, 10)
    controller = TeleopController(
        linear_speed=linear_speed,
        angular_speed=angular_speed,
        release_timeout=release_timeout,
        initial_repeat_timeout=initial_repeat_timeout,
    )

    print(
        BANNER_TEMPLATE.format(
            topic=cmd_vel_topic,
            initial_timeout=initial_repeat_timeout,
            timeout=release_timeout,
        )
    )
    print(
        f"Tốc độ hiện tại: Thẳng = {controller.speed:.2f} m/s | "
        f"Quay = {controller.turn:.2f} rad/s"
    )

    try:
        # Keep cbreak mode enabled once for the entire loop so echoed characters never leak.
        tty.setcbreak(fd)
        while rclpy.ok():
            keys = read_keys(fd, poll_interval)
            if '\x03' in keys:  # Ctrl-C
                break

            now = time.monotonic()
            cmd = None
            logs: list[str] = []

            if keys:
                stop_key = next((ch for ch in keys if ch.lower() in stopBindings), None)
                if stop_key is not None:
                    cmd, logs = controller.handle_input(stop_key, now)
                else:
                    for ch in keys:
                        step_cmd, step_logs = controller.handle_input(ch, now)
                        if step_cmd is not None:
                            cmd = step_cmd
                        logs.extend(step_logs)
            else:
                cmd, logs = controller.handle_input('', now)

            for msg in logs:
                node.get_logger().info(msg)

            if cmd is not None:
                twist = _make_twist(cmd[0], cmd[1])
                pub.publish(twist)
                if cmd == (0.0, 0.0):
                    # Send twice on stop transition to guard against single-packet drop.
                    pub.publish(twist)

    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().error(f"[TELEOP] Error: {e}")

    finally:
        stop_twist = _make_twist(0.0, 0.0)
        pub.publish(stop_twist)
        node.get_logger().info("[TELEOP] EXIT -> STOP (v=0.00, w=0.00)")
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
