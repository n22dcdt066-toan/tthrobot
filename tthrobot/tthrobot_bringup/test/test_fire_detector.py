import math
from pathlib import Path
import sys
import unittest

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / 'scripts'
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import fire_detector as fd  # noqa: E402


class TestFireDetectorHelpers(unittest.TestCase):
    def test_ros_image_to_bgr_rgb_and_padded_step(self) -> None:
        rgb = np.zeros((2, 3, 3), dtype=np.uint8)
        rgb[0, 0] = [255, 10, 20]  # R=255, G=10, B=20
        padded = np.zeros((2, 12), dtype=np.uint8)
        padded[:, :9] = rgb.reshape((2, 9))
        bgr = fd.ros_image_to_bgr(padded.tobytes(), 2, 3, 'rgb8', 12)
        self.assertEqual(bgr.shape, (2, 3, 3))
        np.testing.assert_array_equal(bgr[0, 0], [20, 10, 255])

        rgba = np.zeros((2, 2, 4), dtype=np.uint8)
        rgba[1, 1] = [100, 150, 200, 255]
        bgr2 = fd.ros_image_to_bgr(rgba.tobytes(), 2, 2, 'rgba8', 8)
        np.testing.assert_array_equal(bgr2[1, 1], [200, 150, 100])

    def test_depth_conversion_and_bbox_median(self) -> None:
        depth_mm = np.full((10, 10), 1500, dtype=np.uint16)
        depth_mm[5, 5] = 0  # invalid pixel
        depth_mm[4, 4] = 9000  # out-of-range pixel
        depth_m = fd.ros_depth_to_meters(depth_mm.tobytes(), 10, 10, '16UC1', 20)
        self.assertIsNotNone(depth_m)
        dist = fd.estimate_bbox_depth_m(depth_m, (1.0, 1.0, 9.0, 9.0))
        self.assertIsNotNone(dist)
        self.assertAlmostEqual(dist, 1.5, places=3)

        depth_f32 = np.full((6, 6), 2.25, dtype=np.float32)
        depth_m2 = fd.ros_depth_to_meters(depth_f32.tobytes(), 6, 6, '32FC1', 24)
        self.assertIsNotNone(depth_m2)
        self.assertAlmostEqual(float(depth_m2[2, 2]), 2.25, places=4)

    def test_project_pixel_and_transform_3d(self) -> None:
        px, py, pz = fd.project_pixel_to_3d(160.0, 120.0, 2.0, 280.0, 280.0, 160.0, 120.0)
        self.assertAlmostEqual(px, 0.0, places=6)
        self.assertAlmostEqual(py, 0.0, places=6)
        self.assertAlmostEqual(pz, 2.0, places=6)

        # Rotate +90 deg around Z and translate by (1, 2, 0.5)
        s = math.sin(math.pi / 4.0)
        c = math.cos(math.pi / 4.0)
        tx, ty, tz = fd.transform_point_3d(1.0, 0.0, 0.0, 1.0, 2.0, 0.5, 0.0, 0.0, s, c)
        self.assertAlmostEqual(tx, 1.0, places=6)
        self.assertAlmostEqual(ty, 3.0, places=6)
        self.assertAlmostEqual(tz, 0.5, places=6)

    def test_alert_tracker_confirmation_and_cooldown(self) -> None:
        tracker = fd.FireAlertTracker(
            alert_classes=('fire',), confirm_window=5, confirm_hits=3, cooldown_sec=10.0
        )
        fire_det = [(10.0, 10.0, 50.0, 50.0, 0.8, 0)]
        smoke_det = [(10.0, 10.0, 50.0, 50.0, 0.9, 1)]
        classes = ('fire', 'smoke')

        self.assertFalse(tracker.update(smoke_det, classes, 1.0)['alert_active'])
        self.assertFalse(tracker.update(fire_det, classes, 2.0)['alert_active'])
        self.assertFalse(tracker.update(fire_det, classes, 3.0)['alert_active'])

        res3 = tracker.update(fire_det, classes, 4.0)
        self.assertTrue(res3['alert_active'])
        self.assertTrue(res3['should_trigger_action'])

        # Within cooldown: still alert_active, but do not re-trigger one-shot action
        res4 = tracker.update(fire_det, classes, 8.0)
        self.assertTrue(res4['alert_active'])
        self.assertFalse(res4['should_trigger_action'])

        # After cooldown expires: re-triggers
        res5 = tracker.update(fire_det, classes, 15.0)
        self.assertTrue(res5['alert_active'])
        self.assertTrue(res5['should_trigger_action'])

    def test_filter_detections_by_classes(self) -> None:
        dets = [
            (10.0, 10.0, 50.0, 50.0, 0.80, 0),  # fire
            (60.0, 10.0, 90.0, 50.0, 0.90, 1),  # smoke
        ]
        filtered = fd.filter_detections_by_classes(dets, ('fire', 'smoke'), {'fire'})
        self.assertEqual(len(filtered), 1)
        self.assertEqual(filtered[0][5], 0)

    def test_render_annotated_frame(self) -> None:
        img = np.zeros((240, 320, 3), dtype=np.uint8)
        dets = [(40.0, 50.0, 140.0, 160.0, 0.82, 0)]
        out = fd.render_annotated_frame(
            img, dets, ('fire', 'smoke'), [1.4], 12.5, 15.0, True, 3, 5
        )
        self.assertEqual(out.shape, (240, 320, 3))
        self.assertEqual(out.dtype, np.uint8)
        self.assertGreater(int(out.sum()), 0)


class TestFireDetectorLiveNPU(unittest.TestCase):
    def test_live_rk3588_npu_inference_pipeline(self) -> None:
        fire_dir = Path(__file__).resolve().parents[1] / 'fire_rknn'
        model_path = fire_dir / 'models' / fd.DEFAULT_MODEL_NAME
        lib_path = fire_dir / 'lib' / fd.DEFAULT_LIB_NAME
        self.assertTrue(model_path.is_file())
        self.assertTrue(lib_path.is_file())

        expected_shapes = [
            (1, 64, 40, 40),
            (1, 2, 40, 40),
            (1, 64, 20, 20),
            (1, 2, 20, 20),
            (1, 64, 10, 10),
            (1, 2, 10, 10),
        ]

        with fd.RKNNRunner(model_path=model_path, lib_path=lib_path, core_mask='0_1_2') as runner:
            self.assertEqual(runner.output_shapes, expected_shapes)
            dummy_bgr = np.zeros((240, 320, 3), dtype=np.uint8)
            img_rgb, scale, pad_l, pad_t = fd.letterbox(dummy_bgr, new_shape=320)
            outputs = runner.infer_nhwc_uint8(img_rgb)
            self.assertEqual(len(outputs), 6)
            for out, exp in zip(outputs, expected_shapes):
                self.assertEqual(out.shape, exp)
                self.assertEqual(out.dtype, np.float32)
            dets = fd.decode_outputs(
                outputs=outputs,
                orig_shape=(240, 320),
                scale=scale,
                pad_left=pad_l,
                pad_top=pad_t,
                conf_thres=0.35,
                iou_thres=0.45,
            )
            self.assertIsInstance(dets, list)


if __name__ == '__main__':
    unittest.main()
