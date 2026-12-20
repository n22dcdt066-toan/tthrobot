#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Optional

DEFAULT_WAYPOINTS_FILE = (
    '/home/ros/tthrobot_ws/src/tthrobot/'
    'tthrobot_navigation/maps/waypoints.json'
)


@dataclass
class Waypoint:
    """Single 2D navigation waypoint in map coordinates."""

    x: float
    y: float
    yaw: Optional[float] = None
    name: str = ''


def yaw_to_quaternion_tuple(yaw: float) -> tuple[float, float, float, float]:
    """Convert planar yaw angle (radians) to (x, y, z, w) quaternion."""
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw angle (radians) from (x, y, z, w) quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def transform_point_2d(
    px: float,
    py: float,
    tx: float,
    ty: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
) -> tuple[float, float]:
    """Apply a 2D rigid transform (translation + planar quaternion) to (px, py)."""
    yaw = quaternion_to_yaw(qx, qy, qz, qw)
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    return (
        tx + cos_y * px - sin_y * py,
        ty + sin_y * px + cos_y * py,
    )


def compute_waypoint_yaws(
    waypoints: list[Waypoint], loop: bool = False
) -> list[float]:
    """Compute heading yaw for each waypoint, preserving explicit yaws."""
    n = len(waypoints)
    if n == 0:
        return []

    yaws: list[float] = []
    for idx, wp in enumerate(waypoints):
        if wp.yaw is not None and math.isfinite(wp.yaw):
            yaws.append(float(wp.yaw))
            continue

        if n == 1:
            yaws.append(0.0)
            continue

        if idx + 1 < n:
            nxt = waypoints[idx + 1]
        elif loop:
            nxt = waypoints[0]
        else:
            prev = waypoints[idx - 1]
            dx = wp.x - prev.x
            dy = wp.y - prev.y
            yaws.append(math.atan2(dy, dx) if (dx != 0.0 or dy != 0.0) else 0.0)
            continue

        dx = nxt.x - wp.x
        dy = nxt.y - wp.y
        yaws.append(math.atan2(dy, dx) if (dx != 0.0 or dy != 0.0) else 0.0)

    return yaws


def save_waypoints_file(
    path: Path | str, waypoints: list[Waypoint], frame_id: str = 'map'
) -> int:
    """Validate and save waypoints to a JSON file, creating parent dirs."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    serialized = []
    for idx, wp in enumerate(waypoints, start=1):
        if not (math.isfinite(wp.x) and math.isfinite(wp.y)):
            raise ValueError(f'Waypoint {idx} has non-finite coordinates')
        if wp.yaw is not None and not math.isfinite(wp.yaw):
            raise ValueError(f'Waypoint {idx} has non-finite yaw')
        serialized.append(
            {
                'name': wp.name or f'wp_{idx}',
                'x': round(float(wp.x), 4),
                'y': round(float(wp.y), 4),
                'yaw': round(float(wp.yaw), 4) if wp.yaw is not None else None,
            }
        )

    payload = {'frame_id': frame_id, 'waypoints': serialized}
    target.write_text(json.dumps(payload, indent=2) + '\n', encoding='utf-8')
    return len(serialized)


def load_waypoints_file(path: Path | str) -> list[Waypoint]:
    """Load and validate waypoints from a JSON file."""
    target = Path(path)
    data = json.loads(target.read_text(encoding='utf-8'))
    raw_list = data.get('waypoints', [])
    if not isinstance(raw_list, list):
        raise ValueError('Invalid waypoints JSON: "waypoints" must be a list')

    loaded: list[Waypoint] = []
    for idx, item in enumerate(raw_list, start=1):
        if not isinstance(item, dict):
            raise ValueError(f'Waypoint entry {idx} must be an object')
        x = float(item['x'])
        y = float(item['y'])
        raw_yaw = item.get('yaw')
        yaw = float(raw_yaw) if raw_yaw is not None else None
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f'Waypoint {idx} has non-finite coordinates')
        if yaw is not None and not math.isfinite(yaw):
            raise ValueError(f'Waypoint {idx} has non-finite yaw')
        name = str(item.get('name') or f'wp_{idx}')
        loaded.append(Waypoint(x=x, y=y, yaw=yaw, name=name))
    return loaded


class PatrolStateMachine:
    """Pure state machine governing multi-waypoint patrol execution."""

    def __init__(self, skip_failed_waypoint: bool = True) -> None:
        self.waypoints: list[Waypoint] = []
        self.state: str = 'IDLE'
        self.loop: bool = False
        self.lap: int = 0
        self.current_index: int = 0
        self.visited_indices: set[int] = set()
        self.consecutive_failures: int = 0
        self.skip_failed_waypoint: bool = skip_failed_waypoint
        self.last_event: str = 'READY'

    def add_waypoint(
        self,
        x: float,
        y: float,
        yaw: Optional[float] = None,
        name: str = '',
    ) -> tuple[bool, str]:
        """Append a finite 2D waypoint to the patrol list."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return False, 'Rejected waypoint with non-finite coordinates'
        if yaw is not None and not math.isfinite(yaw):
            return False, 'Rejected waypoint with non-finite yaw'
        idx = len(self.waypoints) + 1
        wp_name = name.strip() if name else f'wp_{idx}'
        self.waypoints.append(Waypoint(x=float(x), y=float(y), yaw=yaw, name=wp_name))
        self.last_event = f'ADDED #{idx} ({x:.2f}, {y:.2f})'
        return True, f'Added waypoint #{idx}: ({x:.2f}, {y:.2f})'

    def replace_waypoints(self, waypoints: list[Waypoint]) -> tuple[bool, str]:
        """Stop any active patrol and replace the waypoint list."""
        self.stop('WAYPOINTS_REPLACED')
        self.waypoints = list(waypoints)
        self.visited_indices.clear()
        self.current_index = 0
        self.lap = 0
        self.consecutive_failures = 0
        self.last_event = f'LOADED {len(self.waypoints)} waypoints'
        return True, f'Loaded {len(self.waypoints)} waypoints'

    def undo_waypoint(self) -> tuple[bool, str]:
        """Remove the last waypoint; adjust active index or stop if empty."""
        if not self.waypoints:
            return False, 'No waypoints to undo'
        removed_idx = len(self.waypoints) - 1
        removed = self.waypoints.pop()
        self.visited_indices.discard(removed_idx)
        if not self.waypoints:
            self.state = 'IDLE'
            self.current_index = 0
            self.lap = 0
            self.consecutive_failures = 0
        elif self.current_index >= len(self.waypoints):
            self.current_index = len(self.waypoints) - 1
        self.last_event = f'UNDONE {removed.name}'
        return True, f'Removed {removed.name} ({len(self.waypoints)} remaining)'

    def clear(self) -> tuple[bool, str]:
        """Stop patrol and delete all waypoints."""
        count = len(self.waypoints)
        self.waypoints.clear()
        self.visited_indices.clear()
        self.state = 'IDLE'
        self.loop = False
        self.lap = 0
        self.current_index = 0
        self.consecutive_failures = 0
        self.last_event = 'CLEARED'
        return True, f'Cleared {count} waypoints'

    def start(self, loop: bool = False) -> tuple[bool, str]:
        """Begin patrolling from waypoint #1."""
        if not self.waypoints:
            return False, 'No waypoints queued; click Publish Point on the map first'
        self.loop = bool(loop)
        self.state = 'MOVING'
        self.lap = 1
        self.current_index = 0
        self.visited_indices.clear()
        self.consecutive_failures = 0
        mode = 'loop' if self.loop else 'single-lap'
        self.last_event = f'STARTED ({mode})'
        return True, f'Started {mode} patrol across {len(self.waypoints)} waypoints'

    def stop(self, reason: str = 'STOPPED') -> tuple[bool, str]:
        """Return patrol state machine to IDLE."""
        was_active = self.state != 'IDLE'
        self.state = 'IDLE'
        self.last_event = reason
        msg = f'Patrol stopped ({reason})' if was_active else f'Patrol idle ({reason})'
        return True, msg

    def on_waypoint_succeeded(self) -> str:
        """Record arrival at current waypoint and decide next transition."""
        if self.state != 'MOVING' or not self.waypoints:
            return 'IGNORED'
        self.visited_indices.add(self.current_index)
        self.consecutive_failures = 0
        is_last = self.current_index + 1 >= len(self.waypoints)
        if is_last and not self.loop:
            self.state = 'IDLE'
            self.last_event = 'FINISHED'
            return 'FINISHED'
        self.state = 'WAITING'
        self.last_event = f'REACHED #{self.current_index + 1}'
        return 'DWELL'

    def advance_after_dwell(self) -> Optional[int]:
        """Advance to the next waypoint after dwell period completes."""
        if self.state != 'WAITING' or not self.waypoints:
            return None
        next_index = self.current_index + 1
        if next_index >= len(self.waypoints):
            if not self.loop:
                self.state = 'IDLE'
                self.last_event = 'FINISHED'
                return None
            next_index = 0
            self.lap += 1
            self.visited_indices.clear()
        self.current_index = next_index
        self.state = 'MOVING'
        self.last_event = f'MOVING -> #{self.current_index + 1}'
        return self.current_index

    def on_waypoint_failed(self) -> str:
        """Handle navigation failure for current waypoint."""
        if self.state != 'MOVING' or not self.waypoints:
            return 'IGNORED'
        failed_num = self.current_index + 1
        self.consecutive_failures += 1
        if (
            not self.skip_failed_waypoint
            or self.consecutive_failures >= len(self.waypoints)
        ):
            self.state = 'IDLE'
            self.last_event = f'ABORTED at #{failed_num}'
            return 'ABORTED'

        is_last = self.current_index + 1 >= len(self.waypoints)
        if is_last and not self.loop:
            self.state = 'IDLE'
            self.last_event = f'FINISHED (skipped #{failed_num})'
            return 'FINISHED'

        next_index = self.current_index + 1
        if next_index >= len(self.waypoints):
            next_index = 0
            self.lap += 1
            self.visited_indices.clear()

        self.current_index = next_index
        self.state = 'MOVING'
        self.last_event = f'SKIPPED #{failed_num} -> #{self.current_index + 1}'
        return 'NEXT'

    def status_text(self) -> str:
        """Return compact human-readable status for /patrol/status."""
        total = len(self.waypoints)
        mode = 'LOOP' if self.loop else 'ONCE'
        if self.state == 'IDLE':
            return f'IDLE | waypoints={total} | {self.last_event}'
        return (
            f'{self.state} ({mode}) | wp={self.current_index + 1}/{total} | '
            f'lap={self.lap} | {self.last_event}'
        )


try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Path as NavPath
    from nav2_msgs.action import NavigateToPose
    from std_msgs.msg import ColorRGBA, String
    from std_srvs.srv import Trigger
    import tf2_ros
    from visualization_msgs.msg import Marker, MarkerArray

    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


if ROS_AVAILABLE:

    class PatrolManagerNode(Node):
        """ROS 2 node enabling multi-point patrol directly from Foxglove."""

        def __init__(self) -> None:
            super().__init__('patrol_manager')

            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('robot_base_frame', 'base_footprint')
            self.declare_parameter('waypoints_file', DEFAULT_WAYPOINTS_FILE)
            self.declare_parameter('wait_at_waypoint_sec', 1.5)
            self.declare_parameter('skip_failed_waypoint', True)
            self.declare_parameter('auto_load_waypoints', True)
            self.declare_parameter('nav_server_timeout_sec', 2.0)

            self.map_frame = str(self.get_parameter('map_frame').value)
            self.robot_base_frame = str(self.get_parameter('robot_base_frame').value)
            self.waypoints_file = str(self.get_parameter('waypoints_file').value)
            self.wait_at_waypoint_sec = float(
                self.get_parameter('wait_at_waypoint_sec').value
            )
            skip_failed = bool(self.get_parameter('skip_failed_waypoint').value)
            auto_load = bool(self.get_parameter('auto_load_waypoints').value)
            self.nav_server_timeout_sec = float(
                self.get_parameter('nav_server_timeout_sec').value
            )

            self.sm = PatrolStateMachine(skip_failed_waypoint=skip_failed)
            self._goal_seq: int = 0
            self._active_goal_handle = None
            self._dwell_until = None
            self._latest_amcl_pose: Optional[tuple[float, float, float]] = None
            self._prev_marker_count: int = 0
            self._prev_had_line: bool = False

            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

            latched_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.marker_pub = self.create_publisher(
                MarkerArray, '/patrol/markers', latched_qos
            )
            self.path_pub = self.create_publisher(
                NavPath, '/patrol/path', latched_qos
            )
            self.status_pub = self.create_publisher(
                String, '/patrol/status', latched_qos
            )

            self.nav_client = ActionClient(
                self, NavigateToPose, 'navigate_to_pose'
            )

            self.create_subscription(
                PointStamped, '/clicked_point', self._clicked_point_cb, 10
            )
            self.create_subscription(
                PoseWithCovarianceStamped, '/amcl_pose', self._amcl_pose_cb, 10
            )
            self.create_subscription(
                PoseStamped, '/goal_pose', self._manual_goal_cb, 10
            )
            self.create_subscription(
                String, '/patrol/command', self._command_cb, 10
            )

            self.create_service(Trigger, '/patrol/start', self._srv_start)
            self.create_service(Trigger, '/patrol/start_loop', self._srv_start_loop)
            self.create_service(Trigger, '/patrol/stop', self._srv_stop)
            self.create_service(Trigger, '/patrol/clear', self._srv_clear)
            self.create_service(Trigger, '/patrol/undo', self._srv_undo)
            self.create_service(
                Trigger, '/patrol/add_current_pose', self._srv_add_current_pose
            )
            self.create_service(Trigger, '/patrol/save', self._srv_save)
            self.create_service(Trigger, '/patrol/load', self._srv_load)

            self.create_timer(0.2, self._dwell_timer_cb)
            self.create_timer(1.0, self._publish_visuals)

            if auto_load and Path(self.waypoints_file).is_file():
                try:
                    loaded = load_waypoints_file(self.waypoints_file)
                    self.sm.replace_waypoints(loaded)
                    self.get_logger().info(
                        f'Auto-loaded {len(loaded)} waypoints from {self.waypoints_file}'
                    )
                except Exception as exc:
                    self.get_logger().warning(
                        f'Could not auto-load {self.waypoints_file}: {exc}'
                    )

            self._publish_visuals()
            self.get_logger().info(
                'Foxglove Patrol Manager ready '
                '(click Publish Point -> /clicked_point, call /patrol/start or /patrol/start_loop)'
            )

        def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
            pos = msg.pose.pose.position
            ori = msg.pose.pose.orientation
            yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
            self._latest_amcl_pose = (float(pos.x), float(pos.y), yaw)

        def _clicked_point_cb(self, msg: PointStamped) -> None:
            px = float(msg.point.x)
            py = float(msg.point.y)
            src_frame = msg.header.frame_id.strip() or self.map_frame

            if src_frame != self.map_frame:
                try:
                    tf_msg = self.tf_buffer.lookup_transform(
                        self.map_frame,
                        src_frame,
                        rclpy.time.Time(),
                        timeout=Duration(seconds=0.2),
                    )
                    t = tf_msg.transform.translation
                    r = tf_msg.transform.rotation
                    px, py = transform_point_2d(
                        px, py, t.x, t.y, r.x, r.y, r.z, r.w
                    )
                except Exception as exc:
                    self.get_logger().warning(
                        f'Ignoring /clicked_point in frame "{src_frame}" '
                        f'(TF to {self.map_frame} unavailable): {exc}'
                    )
                    return

            ok, text = self.sm.add_waypoint(px, py)
            if ok:
                self.get_logger().info(text)
            else:
                self.get_logger().warning(text)
            self._publish_visuals()

        def _manual_goal_cb(self, _msg: PoseStamped) -> None:
            if self.sm.state != 'IDLE':
                # Let Nav2 handle the user's new manual /goal_pose without canceling it.
                self._goal_seq += 1
                self._active_goal_handle = None
                self._dwell_until = None
                self.sm.stop('YIELDED_TO_MANUAL_GOAL')
                self.get_logger().info(
                    'Manual /goal_pose received: yielding patrol control'
                )
                self._publish_visuals()

        def _command_cb(self, msg: String) -> None:
            cmd = msg.data.strip().lower()
            handlers = {
                'start': lambda: self._handle_start(loop=False),
                'loop': lambda: self._handle_start(loop=True),
                'start_loop': lambda: self._handle_start(loop=True),
                'stop': self._handle_stop,
                'clear': self._handle_clear,
                'undo': self._handle_undo,
                'add_here': self._handle_add_current_pose,
                'add_current_pose': self._handle_add_current_pose,
                'save': self._handle_save,
                'load': self._handle_load,
            }
            handler = handlers.get(cmd)
            if handler is None:
                self.get_logger().warning(f'Unknown /patrol/command: "{msg.data}"')
                return
            ok, text = handler()
            log_fn = self.get_logger().info if ok else self.get_logger().warning
            log_fn(text)

        def _srv_start(self, _req, res):
            res.success, res.message = self._handle_start(loop=False)
            return res

        def _srv_start_loop(self, _req, res):
            res.success, res.message = self._handle_start(loop=True)
            return res

        def _srv_stop(self, _req, res):
            res.success, res.message = self._handle_stop()
            return res

        def _srv_clear(self, _req, res):
            res.success, res.message = self._handle_clear()
            return res

        def _srv_undo(self, _req, res):
            res.success, res.message = self._handle_undo()
            return res

        def _srv_add_current_pose(self, _req, res):
            res.success, res.message = self._handle_add_current_pose()
            return res

        def _srv_save(self, _req, res):
            res.success, res.message = self._handle_save()
            return res

        def _srv_load(self, _req, res):
            res.success, res.message = self._handle_load()
            return res

        def _cancel_active_goal(self) -> None:
            self._goal_seq += 1
            self._dwell_until = None
            handle = self._active_goal_handle
            self._active_goal_handle = None
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().warning(f'Failed to cancel active goal: {exc}')

        def _handle_start(self, loop: bool) -> tuple[bool, str]:
            if not self.sm.waypoints:
                return False, 'No waypoints queued; use Publish Point (/clicked_point) first'
            if not self.nav_client.wait_for_server(
                timeout_sec=self.nav_server_timeout_sec
            ):
                return False, 'navigate_to_pose action server not ready'

            self._cancel_active_goal()
            ok, text = self.sm.start(loop=loop)
            self._publish_visuals()
            if ok:
                self._send_current_waypoint()
            return ok, text

        def _handle_stop(self) -> tuple[bool, str]:
            self._cancel_active_goal()
            ok, text = self.sm.stop('STOPPED')
            self._publish_visuals()
            return ok, text

        def _handle_clear(self) -> tuple[bool, str]:
            self._cancel_active_goal()
            ok, text = self.sm.clear()
            self._publish_visuals()
            return ok, text

        def _handle_undo(self) -> tuple[bool, str]:
            was_active = self.sm.state != 'IDLE'
            removed_idx = len(self.sm.waypoints) - 1
            retarget = was_active and self.sm.current_index == removed_idx
            ok, text = self.sm.undo_waypoint()
            if not ok:
                return False, text
            if was_active and (self.sm.state == 'IDLE' or retarget):
                self._cancel_active_goal()
                if self.sm.state == 'MOVING':
                    self._send_current_waypoint()
            self._publish_visuals()
            return True, text

        def _lookup_robot_pose(self) -> Optional[tuple[float, float, float]]:
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    self.map_frame,
                    self.robot_base_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.2),
                )
                t = tf_msg.transform.translation
                r = tf_msg.transform.rotation
                return (float(t.x), float(t.y), quaternion_to_yaw(r.x, r.y, r.z, r.w))
            except Exception:
                return self._latest_amcl_pose

        def _handle_add_current_pose(self) -> tuple[bool, str]:
            pose = self._lookup_robot_pose()
            if pose is None:
                return False, 'Robot pose in map frame not available yet'
            x, y, yaw = pose
            ok, text = self.sm.add_waypoint(x, y, yaw=yaw)
            self._publish_visuals()
            return ok, text

        def _handle_save(self) -> tuple[bool, str]:
            if not self.sm.waypoints:
                return False, 'No waypoints to save'
            try:
                count = save_waypoints_file(
                    self.waypoints_file, self.sm.waypoints, frame_id=self.map_frame
                )
                return True, f'Saved {count} waypoints to {self.waypoints_file}'
            except Exception as exc:
                return False, f'Failed to save waypoints: {exc}'

        def _handle_load(self) -> tuple[bool, str]:
            target = Path(self.waypoints_file)
            if not target.is_file():
                return False, f'Waypoints file not found: {self.waypoints_file}'
            try:
                loaded = load_waypoints_file(target)
                self._cancel_active_goal()
                ok, text = self.sm.replace_waypoints(loaded)
                self._publish_visuals()
                return ok, text
            except Exception as exc:
                return False, f'Failed to load waypoints: {exc}'

        def _send_current_waypoint(self) -> None:
            if self.sm.state != 'MOVING' or not self.sm.waypoints:
                return

            idx = self.sm.current_index
            wp = self.sm.waypoints[idx]
            yaws = compute_waypoint_yaws(self.sm.waypoints, loop=self.sm.loop)
            yaw = yaws[idx]
            qx, qy, qz, qw = yaw_to_quaternion_tuple(yaw)

            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = self.map_frame
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = wp.x
            goal.pose.pose.position.y = wp.y
            goal.pose.pose.position.z = 0.0
            goal.pose.pose.orientation.x = qx
            goal.pose.pose.orientation.y = qy
            goal.pose.pose.orientation.z = qz
            goal.pose.pose.orientation.w = qw

            self._goal_seq += 1
            seq = self._goal_seq
            self.get_logger().info(
                f'Patrol -> #{idx + 1}/{len(self.sm.waypoints)} '
                f'({wp.x:.2f}, {wp.y:.2f}, yaw={yaw:.2f})'
            )
            send_future = self.nav_client.send_goal_async(goal)
            send_future.add_done_callback(
                lambda fut, s=seq: self._goal_response_cb(fut, s)
            )
            self._publish_visuals()

        def _goal_response_cb(self, future, seq: int) -> None:
            if seq != self._goal_seq or self.sm.state != 'MOVING':
                return
            try:
                goal_handle = future.result()
            except Exception as exc:
                self.get_logger().error(f'navigate_to_pose send error: {exc}')
                self._handle_navigation_failure()
                return

            if not goal_handle.accepted:
                self.get_logger().warning('navigate_to_pose goal rejected')
                self._handle_navigation_failure()
                return

            self._active_goal_handle = goal_handle
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda fut, s=seq: self._result_cb(fut, s)
            )

        def _result_cb(self, future, seq: int) -> None:
            if seq != self._goal_seq:
                return
            self._active_goal_handle = None
            if self.sm.state != 'MOVING':
                return

            try:
                wrapped = future.result()
                status = wrapped.status
            except Exception as exc:
                self.get_logger().error(f'navigate_to_pose result error: {exc}')
                self._handle_navigation_failure()
                return

            if status == GoalStatus.STATUS_SUCCEEDED:
                outcome = self.sm.on_waypoint_succeeded()
                self._publish_visuals()
                if outcome == 'FINISHED':
                    self.get_logger().info('Patrol finished all waypoints!')
                elif outcome == 'DWELL':
                    if self.wait_at_waypoint_sec <= 0.0:
                        if self.sm.advance_after_dwell() is not None:
                            self._send_current_waypoint()
                    else:
                        self._dwell_until = (
                            self.get_clock().now()
                            + Duration(seconds=self.wait_at_waypoint_sec)
                        )
                return

            if status == GoalStatus.STATUS_CANCELED:
                return

            self.get_logger().warning(
                f'Waypoint #{self.sm.current_index + 1} failed (status={status})'
            )
            self._handle_navigation_failure()

        def _handle_navigation_failure(self) -> None:
            outcome = self.sm.on_waypoint_failed()
            self._publish_visuals()
            if outcome == 'NEXT':
                self._send_current_waypoint()
            elif outcome in ('ABORTED', 'FINISHED'):
                self.get_logger().warning(f'Patrol ended: {self.sm.last_event}')

        def _dwell_timer_cb(self) -> None:
            if self.sm.state != 'WAITING' or self._dwell_until is None:
                return
            if self.get_clock().now() >= self._dwell_until:
                self._dwell_until = None
                if self.sm.advance_after_dwell() is not None:
                    self._send_current_waypoint()

        def _publish_visuals(self) -> None:
            status_msg = String()
            status_msg.data = self.sm.status_text()
            self.status_pub.publish(status_msg)

            now_msg = self.get_clock().now().to_msg()
            markers = MarkerArray()
            yaws = compute_waypoint_yaws(self.sm.waypoints, loop=self.sm.loop)

            for idx, wp in enumerate(self.sm.waypoints):
                is_active = (
                    self.sm.state in ('MOVING', 'WAITING')
                    and idx == self.sm.current_index
                )
                is_done = idx in self.sm.visited_indices

                if is_active:
                    color = ColorRGBA(r=1.0, g=0.55, b=0.0, a=0.95)
                elif is_done:
                    color = ColorRGBA(r=0.15, g=0.80, b=0.30, a=0.90)
                else:
                    color = ColorRGBA(r=0.15, g=0.55, b=1.0, a=0.90)

                cylinder = Marker()
                cylinder.header.frame_id = self.map_frame
                cylinder.header.stamp = now_msg
                cylinder.ns = 'patrol_points'
                cylinder.id = idx
                cylinder.type = Marker.CYLINDER
                cylinder.action = Marker.ADD
                cylinder.frame_locked = True
                cylinder.pose.position.x = wp.x
                cylinder.pose.position.y = wp.y
                cylinder.pose.position.z = 0.08
                cylinder.pose.orientation.w = 1.0
                cylinder.scale.x = 0.18 if is_active else 0.14
                cylinder.scale.y = 0.18 if is_active else 0.14
                cylinder.scale.z = 0.14 if is_active else 0.12
                cylinder.color = color
                markers.markers.append(cylinder)

                qx, qy, qz, qw = yaw_to_quaternion_tuple(yaws[idx])
                arrow = Marker()
                arrow.header.frame_id = self.map_frame
                arrow.header.stamp = now_msg
                arrow.ns = 'patrol_headings'
                arrow.id = idx
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.frame_locked = True
                arrow.pose.position.x = wp.x
                arrow.pose.position.y = wp.y
                arrow.pose.position.z = 0.12
                arrow.pose.orientation.x = qx
                arrow.pose.orientation.y = qy
                arrow.pose.orientation.z = qz
                arrow.pose.orientation.w = qw
                arrow.scale.x = 0.22
                arrow.scale.y = 0.04
                arrow.scale.z = 0.04
                arrow.color = color
                markers.markers.append(arrow)

                label = Marker()
                label.header.frame_id = self.map_frame
                label.header.stamp = now_msg
                label.ns = 'patrol_labels'
                label.id = idx
                label.type = Marker.TEXT_VIEW_FACING
                label.action = Marker.ADD
                label.frame_locked = True
                label.pose.position.x = wp.x
                label.pose.position.y = wp.y
                label.pose.position.z = 0.28
                label.pose.orientation.w = 1.0
                label.scale.x = 0.16
                label.scale.y = 0.16
                label.scale.z = 0.16
                label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
                label.text = f'#{idx + 1}'
                markers.markers.append(label)

            n_wps = len(self.sm.waypoints)
            for idx in range(n_wps, self._prev_marker_count):
                for ns in ('patrol_points', 'patrol_headings', 'patrol_labels'):
                    del_m = Marker()
                    del_m.header.frame_id = self.map_frame
                    del_m.header.stamp = now_msg
                    del_m.ns = ns
                    del_m.id = idx
                    del_m.action = Marker.DELETE
                    markers.markers.append(del_m)

            has_line = n_wps >= 2
            if has_line:
                line = Marker()
                line.header.frame_id = self.map_frame
                line.header.stamp = now_msg
                line.ns = 'patrol_path'
                line.id = 0
                line.type = Marker.LINE_STRIP
                line.action = Marker.ADD
                line.frame_locked = True
                line.pose.orientation.w = 1.0
                line.scale.x = 0.04
                line.scale.y = 0.04
                line.scale.z = 0.04
                line.color = ColorRGBA(r=0.10, g=0.85, b=0.95, a=0.85)
                line.points = [Point(x=wp.x, y=wp.y, z=0.08) for wp in self.sm.waypoints]
                if self.sm.loop:
                    first = self.sm.waypoints[0]
                    line.points.append(Point(x=first.x, y=first.y, z=0.08))
                markers.markers.append(line)
            elif self._prev_had_line:
                del_line = Marker()
                del_line.header.frame_id = self.map_frame
                del_line.header.stamp = now_msg
                del_line.ns = 'patrol_path'
                del_line.id = 0
                del_line.action = Marker.DELETE
                markers.markers.append(del_line)

            self._prev_marker_count = n_wps
            self._prev_had_line = has_line

            if markers.markers:
                self.marker_pub.publish(markers)

            nav_path = NavPath()
            nav_path.header.frame_id = self.map_frame
            nav_path.header.stamp = now_msg
            for idx, wp in enumerate(self.sm.waypoints):
                pose_st = PoseStamped()
                pose_st.header = nav_path.header
                pose_st.pose.position.x = wp.x
                pose_st.pose.position.y = wp.y
                pose_st.pose.position.z = 0.05
                qx, qy, qz, qw = yaw_to_quaternion_tuple(yaws[idx])
                pose_st.pose.orientation.x = qx
                pose_st.pose.orientation.y = qy
                pose_st.pose.orientation.z = qz
                pose_st.pose.orientation.w = qw
                nav_path.poses.append(pose_st)
            if self.sm.loop and n_wps >= 2:
                first_pose = PoseStamped()
                first_pose.header = nav_path.header
                first_pose.pose = nav_path.poses[0].pose
                nav_path.poses.append(first_pose)
            self.path_pub.publish(nav_path)


def main(args=None) -> None:
    if not ROS_AVAILABLE:
        raise RuntimeError('rclpy is not available in this Python environment')
    rclpy.init(args=args)
    node = PatrolManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
