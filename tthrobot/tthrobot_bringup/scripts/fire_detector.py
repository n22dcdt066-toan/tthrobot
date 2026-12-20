#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Real-time YOLOv8n RK3588 NPU fire/smoke detector node for Foxglove."""

from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import sys
import threading
import time
from typing import Deque, Dict, List, Optional, Sequence, Set, Tuple

import cv2
import numpy as np

DEFAULT_MODEL_NAME = 'fire_yolov8n_320_rk3588_fp16.rknn'
DEFAULT_LIB_NAME = 'librknnrt.so'

INSTALL_FIRE_RKNN_DIR = Path(
    '/home/ros/tthrobot_ws/install/tthrobot_bringup/share/tthrobot_bringup/fire_rknn'
)
REPO_FIRE_RKNN_DIR = Path(__file__).resolve().parents[1] / 'fire_rknn'
HOME_FIRE_RKNN_DIR = Path('/home/radxarock5c/fire_rknn')


def candidate_fire_rknn_dirs() -> List[Path]:
    return [INSTALL_FIRE_RKNN_DIR, REPO_FIRE_RKNN_DIR, HOME_FIRE_RKNN_DIR]


def resolve_asset_path(explicit: str, relative_path: str) -> Path:
    """Resolve model/library path across container install dir, repo, and home."""
    if explicit:
        p = Path(explicit)
        if p.is_file():
            return p
        raise FileNotFoundError(f'Configured asset not found: {p}')
    for base in candidate_fire_rknn_dirs():
        p = base / relative_path
        if p.is_file():
            return p
    searched = ', '.join(str(b / relative_path) for b in candidate_fire_rknn_dirs())
    raise FileNotFoundError(f'Could not locate {relative_path}; searched: {searched}')


for _dir in candidate_fire_rknn_dirs():
    if (_dir / 'postprocess.py').is_file() and (_dir / 'rknn_ctypes.py').is_file():
        _dir_str = str(_dir)
        if _dir_str not in sys.path:
            sys.path.insert(0, _dir_str)
        break

from postprocess import Detection, decode_outputs, draw_detections, letterbox  # noqa: E402
from rknn_ctypes import RKNNRunner  # noqa: E402


def ros_image_to_bgr(
    data: bytes | bytearray | memoryview,
    height: int,
    width: int,
    encoding: str,
    step: int,
) -> np.ndarray:
    """Convert raw ROS sensor_msgs/Image bytes to a contiguous BGR uint8 array."""
    enc = encoding.strip().lower()
    channels_map = {
        'bgr8': 3,
        'rgb8': 3,
        'bgra8': 4,
        'rgba8': 4,
        'mono8': 1,
        '8uc1': 1,
        '8uc3': 3,
    }
    if enc not in channels_map:
        raise ValueError(f'Unsupported image encoding: {encoding}')

    channels = channels_map[enc]
    row_bytes = width * channels
    buf = np.frombuffer(data, dtype=np.uint8)
    expected_step = step if step >= row_bytes else row_bytes
    if buf.size < height * expected_step:
        raise ValueError(
            f'Image buffer too small: got {buf.size}, need {height * expected_step}'
        )
    rows = buf[: height * expected_step].reshape((height, expected_step))
    img = rows[:, :row_bytes].reshape((height, width, channels))

    if enc in ('bgr8', '8uc3'):
        return np.ascontiguousarray(img)
    if enc == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    return cv2.cvtColor(img[:, :, 0], cv2.COLOR_GRAY2BGR)


def ros_depth_to_meters(
    data: bytes | bytearray | memoryview,
    height: int,
    width: int,
    encoding: str,
    step: int,
) -> Optional[np.ndarray]:
    """Convert ROS depth Image bytes (16UC1 mm or 32FC1 m) to float32 meters."""
    enc = encoding.strip().lower()
    if enc == '16uc1':
        itemsize = 2
        row_bytes = width * itemsize
        expected_step = step if step >= row_bytes else row_bytes
        buf = np.frombuffer(data, dtype=np.uint8)
        if buf.size < height * expected_step:
            return None
        rows = buf[: height * expected_step].reshape((height, expected_step))
        depth_mm = rows[:, :row_bytes].copy().view(np.uint16).reshape((height, width))
        return depth_mm.astype(np.float32) * 0.001

    if enc == '32fc1':
        itemsize = 4
        row_bytes = width * itemsize
        expected_step = step if step >= row_bytes else row_bytes
        buf = np.frombuffer(data, dtype=np.uint8)
        if buf.size < height * expected_step:
            return None
        rows = buf[: height * expected_step].reshape((height, expected_step))
        return rows[:, :row_bytes].copy().view(np.float32).reshape((height, width))

    return None


def estimate_bbox_depth_m(
    depth_m: np.ndarray,
    bbox: Tuple[float, float, float, float],
    min_m: float = 0.25,
    max_m: float = 6.0,
) -> Optional[float]:
    """Estimate object distance (meters) from median valid depth in central 40% box."""
    if depth_m is None or depth_m.size == 0:
        return None
    dh, dw = depth_m.shape[:2]
    x1, y1, x2, y2 = bbox
    cx = 0.5 * (x1 + x2)
    cy = 0.5 * (y1 + y2)
    hw = max(2.0, 0.2 * (x2 - x1))
    hh = max(2.0, 0.2 * (y2 - y1))

    ix1 = max(0, min(dw - 1, int(math.floor(cx - hw))))
    ix2 = max(ix1 + 1, min(dw, int(math.ceil(cx + hw))))
    iy1 = max(0, min(dh - 1, int(math.floor(cy - hh))))
    iy2 = max(iy1 + 1, min(dh, int(math.ceil(cy + hh))))

    patch = depth_m[iy1:iy2, ix1:ix2]
    valid = patch[np.isfinite(patch) & (patch >= min_m) & (patch <= max_m)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def project_pixel_to_3d(
    u: float,
    v: float,
    z_m: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> Tuple[float, float, float]:
    """Back-project pixel (u, v) and depth z_m (meters) to optical 3D point."""
    x = (u - cx) * z_m / fx
    y = (v - cy) * z_m / fy
    return (float(x), float(y), float(z_m))


def transform_point_3d(
    px: float,
    py: float,
    pz: float,
    tx: float,
    ty: float,
    tz: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
) -> Tuple[float, float, float]:
    """Apply a 3D rigid transform (translation + quaternion) to (px, py, pz)."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm > 0.0:
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz

    rx = (1.0 - 2.0 * (yy + zz)) * px + (2.0 * (xy - wz)) * py + (2.0 * (xz + wy)) * pz
    ry = (2.0 * (xy + wz)) * px + (1.0 - 2.0 * (xx + zz)) * py + (2.0 * (yz - wx)) * pz
    rz = (2.0 * (xz - wy)) * px + (2.0 * (yz + wx)) * py + (1.0 - 2.0 * (xx + yy)) * pz
    return (float(tx + rx), float(ty + ry), float(tz + rz))


def filter_detections_by_classes(
    detections: Sequence[Detection],
    class_names: Sequence[str],
    allowed_classes: Set[str],
) -> List[Detection]:
    """Keep only detections whose class name is in allowed_classes."""
    return [
        det
        for det in detections
        if (
            (class_names[det[5]].strip().lower() if 0 <= det[5] < len(class_names) else '')
            in allowed_classes
        )
    ]


class FireAlertTracker:
    """Sliding-window confirmation + cooldown tracker to suppress single-frame noise."""

    def __init__(
        self,
        alert_classes: Sequence[str] = ('fire',),
        confirm_window: int = 5,
        confirm_hits: int = 3,
        cooldown_sec: float = 10.0,
    ) -> None:
        self.alert_classes: Set[str] = {c.strip().lower() for c in alert_classes if c.strip()}
        self.confirm_window: int = max(1, int(confirm_window))
        self.confirm_hits: int = max(1, min(self.confirm_window, int(confirm_hits)))
        self.cooldown_sec: float = max(0.0, float(cooldown_sec))
        self._history: Deque[bool] = deque(maxlen=self.confirm_window)
        self._last_trigger_time: Optional[float] = None

    def update(
        self,
        detections: Sequence[Detection],
        class_names: Sequence[str],
        now_sec: float,
    ) -> Dict[str, object]:
        matching = [
            det
            for det in detections
            if (
                (class_names[det[5]].strip().lower() if 0 <= det[5] < len(class_names) else '')
                in self.alert_classes
            )
        ]
        matching.sort(key=lambda d: d[4], reverse=True)
        has_hit = len(matching) > 0
        self._history.append(has_hit)
        hits = sum(self._history)
        alert_active = hits >= self.confirm_hits

        should_trigger_action = False
        if alert_active:
            if (
                self._last_trigger_time is None
                or (now_sec - self._last_trigger_time) >= self.cooldown_sec
            ):
                should_trigger_action = True
                self._last_trigger_time = now_sec

        return {
            'alert_active': alert_active,
            'hits': hits,
            'window': self.confirm_window,
            'should_trigger_action': should_trigger_action,
            'top_detection': matching[0] if matching else None,
        }


def render_annotated_frame(
    img_bgr: np.ndarray,
    detections: Sequence[Detection],
    class_names: Sequence[str],
    distances_m: Sequence[Optional[float]],
    infer_ms: float,
    fps: float,
    alert_active: bool,
    hits: int,
    window: int,
) -> np.ndarray:
    """Draw detections, distance labels, and compact realtime status HUD."""
    canvas = draw_detections(img_bgr, detections, class_names)

    for det, dist_m in zip(detections, distances_m):
        if dist_m is None:
            continue
        x1, _y1, _x2, y2 = det[0], det[1], det[2], det[3]
        p_dist = (max(2, int(round(x1)) + 2), min(canvas.shape[0] - 4, int(round(y2)) - 4))
        cv2.putText(
            canvas,
            f'{dist_m:.2f}m',
            p_dist,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )

    w = canvas.shape[1]
    overlay = canvas.copy()
    bar_color = (0, 0, 200) if alert_active else (24, 24, 24)
    cv2.rectangle(overlay, (0, 0), (w, 24), bar_color, -1)
    cv2.addWeighted(overlay, 0.72, canvas, 0.28, 0.0, canvas)

    if alert_active:
        hud = f'FIRE ALERT [{hits}/{window}] | {infer_ms:.1f}ms | {fps:.1f}FPS'
    else:
        hud = f'NPU {infer_ms:.1f}ms | {fps:.1f}FPS | det={len(detections)}'

    cv2.putText(
        canvas,
        hud,
        (6, 17),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return canvas


try:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from std_msgs.msg import Bool, ColorRGBA, String
    from std_srvs.srv import Trigger
    import tf2_ros
    from visualization_msgs.msg import Marker, MarkerArray

    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


if ROS_AVAILABLE:

    class FireDetectorNode(Node):
        """ROS 2 Jazzy node running fire_yolov8n_320 on RK3588 NPU for Foxglove."""

        def __init__(self) -> None:
            super().__init__('fire_detector')

            self.declare_parameter('model_path', '')
            self.declare_parameter('lib_path', '')
            self.declare_parameter('core_mask', '0_1_2')
            self.declare_parameter('imgsz', 320)
            self.declare_parameter('classes', 'fire,smoke')
            self.declare_parameter('alert_classes', 'fire')
            self.declare_parameter('only_alert_classes', True)
            self.declare_parameter('conf_thres', 0.12)
            self.declare_parameter('iou_thres', 0.45)
            self.declare_parameter('confirm_window', 3)
            self.declare_parameter('confirm_hits', 1)
            self.declare_parameter('alert_cooldown_sec', 10.0)
            self.declare_parameter('max_fps', 15.0)
            self.declare_parameter('jpeg_quality', 80)
            self.declare_parameter('color_topic', '/camera/color/image_raw')
            self.declare_parameter('depth_topic', '/camera/depth/image_raw')
            self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
            self.declare_parameter('target_frame', 'map')
            self.declare_parameter('stop_patrol_on_fire', False)

            model_param = str(self.get_parameter('model_path').value)
            lib_param = str(self.get_parameter('lib_path').value)
            self.core_mask = str(self.get_parameter('core_mask').value)
            self.imgsz = int(self.get_parameter('imgsz').value)
            self.class_names = [
                c.strip() for c in str(self.get_parameter('classes').value).split(',') if c.strip()
            ]
            alert_classes = [
                c.strip()
                for c in str(self.get_parameter('alert_classes').value).split(',')
                if c.strip()
            ]
            self.conf_thres = float(self.get_parameter('conf_thres').value)
            self.iou_thres = float(self.get_parameter('iou_thres').value)
            confirm_window = int(self.get_parameter('confirm_window').value)
            confirm_hits = int(self.get_parameter('confirm_hits').value)
            cooldown_sec = float(self.get_parameter('alert_cooldown_sec').value)
            self.max_fps = max(0.5, float(self.get_parameter('max_fps').value))
            self.jpeg_quality = int(max(30, min(95, int(self.get_parameter('jpeg_quality').value))))
            color_topic = str(self.get_parameter('color_topic').value)
            depth_topic = str(self.get_parameter('depth_topic').value)
            camera_info_topic = str(self.get_parameter('camera_info_topic').value)
            self.target_frame = str(self.get_parameter('target_frame').value)
            self.only_alert_classes = bool(self.get_parameter('only_alert_classes').value)
            self.stop_patrol_on_fire = bool(self.get_parameter('stop_patrol_on_fire').value)

            model_path = resolve_asset_path(model_param, f'models/{DEFAULT_MODEL_NAME}')
            lib_path = resolve_asset_path(lib_param, f'lib/{DEFAULT_LIB_NAME}')

            self.runner = RKNNRunner(
                model_path=model_path,
                lib_path=lib_path,
                core_mask=self.core_mask,
            )
            self.get_logger().info(
                f'Loaded RKNN model {model_path.name} on NPU core_mask={self.core_mask} '
                f'(classes={self.class_names}, conf={self.conf_thres})'
            )

            self.tracker = FireAlertTracker(
                alert_classes=alert_classes,
                confirm_window=confirm_window,
                confirm_hits=confirm_hits,
                cooldown_sec=cooldown_sec,
            )

            self._lock = threading.Lock()
            self._frame_event = threading.Event()
            self._stop_event = threading.Event()
            self._latest_color: Optional[Image] = None
            self._latest_depth: Optional[Image] = None
            self._camera_k: Optional[Tuple[float, float, float, float]] = None
            self._prev_marker_present = False
            self._prev_marker_frame = self.target_frame

            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

            sensor_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            latched_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )

            self.compressed_pub = self.create_publisher(
                CompressedImage, '/fire/image_annotated/compressed', 1
            )
            self.raw_pub = self.create_publisher(
                Image, '/fire/image_annotated', 1
            )
            self.detected_pub = self.create_publisher(
                Bool, '/fire/detected', 1
            )
            self.alert_pub = self.create_publisher(
                String, '/fire/alert', 1
            )
            self.marker_pub = self.create_publisher(
                MarkerArray, '/fire/markers', latched_qos
            )

            self.stop_patrol_client = self.create_client(Trigger, '/patrol/stop')

            self.create_subscription(Image, color_topic, self._color_cb, sensor_qos)
            self.create_subscription(Image, depth_topic, self._depth_cb, sensor_qos)
            self.create_subscription(
                CameraInfo, camera_info_topic, self._camera_info_cb, sensor_qos
            )

            self._worker = threading.Thread(target=self._inference_loop, daemon=True)
            self._worker.start()

            self.get_logger().info(
                f'Fire detector ready (sub={color_topic}, '
                f'pub=/fire/image_annotated/compressed, /fire/detected, /fire/alert, /fire/markers)'
            )

        def _color_cb(self, msg: Image) -> None:
            with self._lock:
                self._latest_color = msg
            self._frame_event.set()

        def _depth_cb(self, msg: Image) -> None:
            with self._lock:
                self._latest_depth = msg

        def _camera_info_cb(self, msg: CameraInfo) -> None:
            if len(msg.k) >= 9 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
                with self._lock:
                    self._camera_k = (
                        float(msg.k[0]),
                        float(msg.k[4]),
                        float(msg.k[2]),
                        float(msg.k[5]),
                    )

        def _inference_loop(self) -> None:
            min_period = 1.0 / self.max_fps
            last_run = 0.0
            fps_ema = 0.0
            prev_t = time.perf_counter()

            while not self._stop_event.is_set():
                if not self._frame_event.wait(timeout=0.2):
                    continue
                self._frame_event.clear()

                now_mono = time.perf_counter()
                wait_s = min_period - (now_mono - last_run)
                if wait_s > 0.0:
                    time.sleep(wait_s)

                with self._lock:
                    color_msg = self._latest_color
                    self._latest_color = None
                    depth_msg = self._latest_depth
                    cam_k = self._camera_k

                if color_msg is None:
                    continue

                last_run = time.perf_counter()
                try:
                    self._process_frame(color_msg, depth_msg, cam_k, fps_ema)
                except Exception as exc:
                    self.get_logger().warning(f'Frame processing error: {exc}')
                    continue

                dt = max(1e-4, time.perf_counter() - prev_t)
                prev_t = time.perf_counter()
                inst_fps = 1.0 / dt
                fps_ema = inst_fps if fps_ema == 0.0 else (0.8 * fps_ema + 0.2 * inst_fps)

        def _process_frame(
            self,
            color_msg: Image,
            depth_msg: Optional[Image],
            cam_k: Optional[Tuple[float, float, float, float]],
            fps_display: float,
        ) -> None:
            img_bgr = ros_image_to_bgr(
                color_msg.data,
                int(color_msg.height),
                int(color_msg.width),
                color_msg.encoding,
                int(color_msg.step),
            )
            img_rgb, scale, pad_left, pad_top = letterbox(img_bgr, new_shape=self.imgsz)

            t0 = time.perf_counter()
            outputs = self.runner.infer_nhwc_uint8(img_rgb)
            infer_ms = (time.perf_counter() - t0) * 1000.0

            detections = decode_outputs(
                outputs=outputs,
                orig_shape=img_bgr.shape[:2],
                scale=scale,
                pad_left=pad_left,
                pad_top=pad_top,
                conf_thres=self.conf_thres,
                iou_thres=self.iou_thres,
            )
            if self.only_alert_classes:
                detections = filter_detections_by_classes(
                    detections, self.class_names, self.tracker.alert_classes
                )

            depth_m = None
            if depth_msg is not None:
                depth_m = ros_depth_to_meters(
                    depth_msg.data,
                    int(depth_msg.height),
                    int(depth_msg.width),
                    depth_msg.encoding,
                    int(depth_msg.step),
                )

            distances_m: List[Optional[float]] = []
            for det in detections:
                if depth_m is not None:
                    sx = depth_m.shape[1] / float(img_bgr.shape[1])
                    sy = depth_m.shape[0] / float(img_bgr.shape[0])
                    scaled_box = (det[0] * sx, det[1] * sy, det[2] * sx, det[3] * sy)
                    distances_m.append(estimate_bbox_depth_m(depth_m, scaled_box))
                else:
                    distances_m.append(None)

            now_sec = time.monotonic()
            state = self.tracker.update(detections, self.class_names, now_sec)
            alert_active = bool(state['alert_active'])
            hits = int(state['hits'])
            window = int(state['window'])
            top_det = state['top_detection']

            if state['should_trigger_action'] and self.stop_patrol_on_fire:
                self._try_stop_patrol()

            annotated = render_annotated_frame(
                img_bgr=img_bgr,
                detections=detections,
                class_names=self.class_names,
                distances_m=distances_m,
                infer_ms=infer_ms,
                fps=fps_display if fps_display > 0.0 else (1000.0 / max(infer_ms, 1.0)),
                alert_active=alert_active,
                hits=hits,
                window=window,
            )

            stamp = color_msg.header.stamp
            frame_id = color_msg.header.frame_id or 'camera_color_optical_frame'

            ok, jpg = cv2.imencode(
                '.jpg', annotated, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
            )
            if ok:
                comp = CompressedImage()
                comp.header.stamp = stamp
                comp.header.frame_id = frame_id
                comp.format = 'jpeg'
                comp.data = jpg.tobytes()
                self.compressed_pub.publish(comp)

            if self.raw_pub.get_subscription_count() > 0:
                raw_msg = Image()
                raw_msg.header.stamp = stamp
                raw_msg.header.frame_id = frame_id
                raw_msg.height = int(annotated.shape[0])
                raw_msg.width = int(annotated.shape[1])
                raw_msg.encoding = 'bgr8'
                raw_msg.is_bigendian = 0
                raw_msg.step = int(annotated.shape[1] * 3)
                raw_msg.data = annotated.tobytes()
                self.raw_pub.publish(raw_msg)

            det_msg = Bool()
            det_msg.data = alert_active
            self.detected_pub.publish(det_msg)

            alert_msg = String()
            fps_out = fps_display if fps_display > 0.0 else (1000.0 / max(infer_ms, 1.0))
            if alert_active and top_det is not None:
                top_dist = None
                for det, dist_m in zip(detections, distances_m):
                    if det is top_det:
                        top_dist = dist_m
                        break
                dist_part = f' dist={top_dist:.2f}m' if top_dist is not None else ''
                alert_msg.data = (
                    f'CO LUA! conf={top_det[4]:.2f}{dist_part} | '
                    f'NPU {infer_ms:.1f}ms | {fps_out:.1f}FPS'
                )
            elif alert_active:
                alert_msg.data = (
                    f'CO LUA! [{hits}/{window}] | NPU {infer_ms:.1f}ms | {fps_out:.1f}FPS'
                )
            else:
                max_fire_prob = 0.0
                if len(outputs) == 6:
                    alert_idxs = [
                        i
                        for i, name in enumerate(self.class_names)
                        if name.strip().lower() in self.tracker.alert_classes
                    ]
                    if not alert_idxs:
                        alert_idxs = [0]
                    for head_idx in (1, 3, 5):
                        cls_arr = outputs[head_idx]
                        for c_idx in alert_idxs:
                            if 0 <= c_idx < cls_arr.shape[1]:
                                val = float(np.max(cls_arr[0, c_idx]))
                                if val > max_fire_prob:
                                    max_fire_prob = val
                alert_msg.data = (
                    f'KHONG CO LUA (max={max_fire_prob:.2f}) | '
                    f'NPU {infer_ms:.1f}ms | {fps_out:.1f}FPS'
                )
            self.alert_pub.publish(alert_msg)

            self._publish_fire_marker(
                alert_active=alert_active,
                top_det=top_det,
                depth_m=depth_m,
                img_shape=img_bgr.shape[:2],
                cam_k=cam_k,
                cam_frame=frame_id,
            )

        def _try_stop_patrol(self) -> None:
            if not self.stop_patrol_client.service_is_ready():
                return
            try:
                self.stop_patrol_client.call_async(Trigger.Request())
                self.get_logger().warning('FIRE ALERT confirmed! Requested /patrol/stop')
            except Exception as exc:
                self.get_logger().warning(f'Failed to call /patrol/stop: {exc}')

        def _publish_fire_marker(
            self,
            alert_active: bool,
            top_det: Optional[Detection],
            depth_m: Optional[np.ndarray],
            img_shape: Tuple[int, int],
            cam_k: Optional[Tuple[float, float, float, float]],
            cam_frame: str,
        ) -> None:
            now_msg = self.get_clock().now().to_msg()
            if not alert_active or top_det is None or depth_m is None or cam_k is None:
                if self._prev_marker_present:
                    arr = MarkerArray()
                    for ns, mid in (('fire_point', 0), ('fire_label', 0)):
                        m = Marker()
                        m.header.frame_id = self._prev_marker_frame
                        m.header.stamp = now_msg
                        m.ns = ns
                        m.id = mid
                        m.action = Marker.DELETE
                        arr.markers.append(m)
                    self.marker_pub.publish(arr)
                    self._prev_marker_present = False
                return

            sx = depth_m.shape[1] / float(img_shape[1])
            sy = depth_m.shape[0] / float(img_shape[0])
            scaled_box = (
                top_det[0] * sx,
                top_det[1] * sy,
                top_det[2] * sx,
                top_det[3] * sy,
            )
            dist_m = estimate_bbox_depth_m(depth_m, scaled_box)
            if dist_m is None:
                return

            u = 0.5 * (top_det[0] + top_det[2])
            v = 0.5 * (top_det[1] + top_det[3])
            fx, fy, cx, cy = cam_k
            px, py, pz = project_pixel_to_3d(u, v, dist_m, fx, fy, cx, cy)
            marker_frame = cam_frame

            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    cam_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.1),
                )
                t = tf_msg.transform.translation
                r = tf_msg.transform.rotation
                px, py, pz = transform_point_3d(
                    px, py, pz, t.x, t.y, t.z, r.x, r.y, r.z, r.w
                )
                marker_frame = self.target_frame
            except Exception:
                pass

            arr = MarkerArray()
            sphere = Marker()
            sphere.header.frame_id = marker_frame
            sphere.header.stamp = now_msg
            sphere.ns = 'fire_point'
            sphere.id = 0
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.frame_locked = True
            sphere.pose.position.x = px
            sphere.pose.position.y = py
            sphere.pose.position.z = max(0.15, pz)
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.22
            sphere.scale.y = 0.22
            sphere.scale.z = 0.22
            sphere.color = ColorRGBA(r=1.0, g=0.15, b=0.05, a=0.92)
            arr.markers.append(sphere)

            label = Marker()
            label.header.frame_id = marker_frame
            label.header.stamp = now_msg
            label.ns = 'fire_label'
            label.id = 0
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.frame_locked = True
            label.pose.position.x = px
            label.pose.position.y = py
            label.pose.position.z = max(0.15, pz) + 0.25
            label.pose.orientation.w = 1.0
            label.scale.x = 0.16
            label.scale.y = 0.16
            label.scale.z = 0.16
            label.color = ColorRGBA(r=1.0, g=0.95, b=0.80, a=1.0)
            label.text = f'FIRE {top_det[4]:.2f} ({dist_m:.1f}m)'
            arr.markers.append(label)

            self.marker_pub.publish(arr)
            self._prev_marker_present = True
            self._prev_marker_frame = marker_frame

        def destroy_node(self) -> bool:
            self._stop_event.set()
            self._frame_event.set()
            if self._worker.is_alive():
                self._worker.join(timeout=1.0)
            self.runner.release()
            return super().destroy_node()


def main(args=None) -> None:
    if not ROS_AVAILABLE:
        raise RuntimeError('rclpy is not available in this Python environment')
    rclpy.init(args=args)
    node = FireDetectorNode()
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
