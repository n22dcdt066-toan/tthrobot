"""Preprocessing, 6-head YOLOv8 DFL postprocessing, NMS, and visualization."""

from __future__ import annotations

from typing import List, Sequence, Tuple

import cv2
import numpy as np

STRIDES: Tuple[int, int, int] = (8, 16, 32)
REG_MAX: int = 16
DFL_BINS: np.ndarray = np.arange(REG_MAX, dtype=np.float32)

# BGR colors for drawing bounding boxes (cycles if more classes)
PALETTE_BGR: Tuple[Tuple[int, int, int], ...] = (
    (0, 69, 255),    # orange-red (fire)
    (180, 180, 180), # light gray (smoke)
    (0, 220, 0),
    (255, 180, 0),
)

Detection = Tuple[float, float, float, float, float, int]  # x1, y1, x2, y2, conf, cls_id


def letterbox(
    img_bgr: np.ndarray,
    new_shape: int = 320,
    color: Tuple[int, int, int] = (114, 114, 114),
) -> Tuple[np.ndarray, float, int, int]:
    """Resize BGR image keeping aspect ratio with padding, returning RGB uint8."""
    orig_h, orig_w = img_bgr.shape[:2]
    scale = min(new_shape / orig_h, new_shape / orig_w)
    new_w = int(round(orig_w * scale))
    new_h = int(round(orig_h * scale))

    if (orig_w, orig_h) != (new_w, new_h):
        resized = cv2.resize(img_bgr, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = img_bgr

    dw = (new_shape - new_w) / 2.0
    dh = (new_shape - new_h) / 2.0
    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw + 0.1))

    # Ensure exact output shape new_shape x new_shape even under rounding edge cases
    bottom += new_shape - (new_h + top + bottom)
    right += new_shape - (new_w + left + right)

    padded_bgr = cv2.copyMakeBorder(
        resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color
    )
    img_rgb = cv2.cvtColor(padded_bgr, cv2.COLOR_BGR2RGB)
    return img_rgb, scale, left, top


def _softmax(x: np.ndarray, axis: int = 1) -> np.ndarray:
    x_max = np.max(x, axis=axis, keepdims=True)
    e = np.exp(x - x_max)
    return e / np.sum(e, axis=axis, keepdims=True)


def _nms_xyxy(boxes: np.ndarray, scores: np.ndarray, iou_thres: float) -> List[int]:
    """Pure NumPy NMS on [x1, y1, x2, y2] boxes."""
    if len(boxes) == 0:
        return []
    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]

    keep: List[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(x1[i], x1[rest])
        yy1 = np.maximum(y1[i], y1[rest])
        xx2 = np.minimum(x2[i], x2[rest])
        yy2 = np.minimum(y2[i], y2[rest])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[rest] - inter + 1e-6
        iou = inter / union
        order = rest[iou <= iou_thres]
    return keep


def decode_outputs(
    outputs: Sequence[np.ndarray],
    orig_shape: Tuple[int, int],
    scale: float,
    pad_left: int,
    pad_top: int,
    conf_thres: float = 0.25,
    iou_thres: float = 0.45,
) -> List[Detection]:
    """Decode 6 decoupled YOLOv8 DFL heads [box_0, cls_0, box_1, cls_1, box_2, cls_2].

    Note: cls_0, cls_1, cls_2 are already post-Sigmoid probabilities in this ONNX graph.
    Do NOT apply sigmoid again.
    """
    if len(outputs) != 6:
        raise ValueError(f"Expected 6 output tensors, got {len(outputs)}")

    all_boxes = []
    all_scores = []
    all_cls_ids = []

    for idx, stride in enumerate(STRIDES):
        box_raw = np.asarray(outputs[2 * idx], dtype=np.float32)
        cls_prob = np.asarray(outputs[2 * idx + 1], dtype=np.float32)

        if box_raw.ndim != 4 or cls_prob.ndim != 4:
            raise ValueError(
                f"Head {idx} expected 4D tensors, got box={box_raw.shape}, cls={cls_prob.shape}"
            )

        _, box_c, h, w = box_raw.shape
        if box_c != 4 * REG_MAX:
            raise ValueError(f"Head {idx} expected {4 * REG_MAX} box channels, got {box_c}")

        # (1, 64, H, W) -> (4, 16, H, W) -> softmax over 16 bins -> expectation
        dfl = box_raw[0].reshape(4, REG_MAX, h, w)
        dfl_prob = _softmax(dfl, axis=1)
        dist = np.tensordot(DFL_BINS, dfl_prob, axes=([0], [1]))  # (4, H, W)

        gy, gx = np.meshgrid(
            np.arange(h, dtype=np.float32) + 0.5,
            np.arange(w, dtype=np.float32) + 0.5,
            indexing="ij",
        )
        x1 = (gx - dist[0]) * stride
        y1 = (gy - dist[1]) * stride
        x2 = (gx + dist[2]) * stride
        y2 = (gy + dist[3]) * stride

        boxes = np.stack((x1, y1, x2, y2), axis=-1).reshape(-1, 4)

        # cls_prob is already post-Sigmoid: (1, C, H, W) -> (H*W, C)
        scores_mat = cls_prob[0].transpose(1, 2, 0).reshape(-1, cls_prob.shape[1])
        cls_ids = np.argmax(scores_mat, axis=1)
        confs = scores_mat[np.arange(scores_mat.shape[0]), cls_ids]

        mask = confs >= conf_thres
        if np.any(mask):
            all_boxes.append(boxes[mask])
            all_scores.append(confs[mask])
            all_cls_ids.append(cls_ids[mask])

    if not all_boxes:
        return []

    boxes_cat = np.concatenate(all_boxes, axis=0)
    scores_cat = np.concatenate(all_scores, axis=0)
    cls_ids_cat = np.concatenate(all_cls_ids, axis=0)

    # Unscale to original image coordinates and clip
    orig_h, orig_w = orig_shape[:2]
    boxes_cat[:, [0, 2]] = (boxes_cat[:, [0, 2]] - pad_left) / scale
    boxes_cat[:, [1, 3]] = (boxes_cat[:, [1, 3]] - pad_top) / scale
    boxes_cat[:, [0, 2]] = np.clip(boxes_cat[:, [0, 2]], 0.0, float(orig_w))
    boxes_cat[:, [1, 3]] = np.clip(boxes_cat[:, [1, 3]], 0.0, float(orig_h))

    # Class-wise NMS
    detections: List[Detection] = []
    for cls_id in np.unique(cls_ids_cat):
        cls_mask = np.where(cls_ids_cat == cls_id)[0]
        keep = _nms_xyxy(boxes_cat[cls_mask], scores_cat[cls_mask], iou_thres)
        for k in keep:
            gi = cls_mask[k]
            bx1, by1, bx2, by2 = boxes_cat[gi]
            detections.append(
                (float(bx1), float(by1), float(bx2), float(by2), float(scores_cat[gi]), int(cls_id))
            )

    detections.sort(key=lambda d: d[4], reverse=True)
    return detections


def draw_detections(
    img_bgr: np.ndarray,
    detections: Sequence[Detection],
    class_names: Sequence[str],
) -> np.ndarray:
    """Return a copy of img_bgr with bounding boxes and labels drawn."""
    canvas = img_bgr.copy()
    for x1, y1, x2, y2, conf, cls_id in detections:
        color = PALETTE_BGR[cls_id % len(PALETTE_BGR)]
        p1 = (int(round(x1)), int(round(y1)))
        p2 = (int(round(x2)), int(round(y2)))
        cv2.rectangle(canvas, p1, p2, color, 2)

        name = class_names[cls_id] if 0 <= cls_id < len(class_names) else f"cls_{cls_id}"
        label = f"{name} {conf:.2f}"
        (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        ty1 = max(p1[1] - th - baseline - 4, 0)
        ty2 = ty1 + th + baseline + 4
        cv2.rectangle(canvas, (p1[0], ty1), (p1[0] + tw + 6, ty2), color, -1)
        cv2.putText(
            canvas,
            label,
            (p1[0] + 3, ty2 - baseline - 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
    return canvas
