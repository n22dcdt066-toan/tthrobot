import math
from pathlib import Path
import sys
import tempfile
import unittest

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / 'scripts'
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import patrol_manager as pm  # noqa: E402


class TestPatrolGeometryAndPersistence(unittest.TestCase):
    def test_quaternion_roundtrip_and_2d_transform(self) -> None:
        yaw = math.pi / 2.0
        qx, qy, qz, qw = pm.yaw_to_quaternion_tuple(yaw)
        self.assertAlmostEqual(pm.quaternion_to_yaw(qx, qy, qz, qw), yaw, places=6)

        mx, my = pm.transform_point_2d(1.0, 0.0, 2.0, 3.0, qx, qy, qz, qw)
        self.assertAlmostEqual(mx, 2.0, places=6)
        self.assertAlmostEqual(my, 4.0, places=6)

    def test_compute_waypoint_yaws_open_loop_and_explicit(self) -> None:
        wps = [
            pm.Waypoint(0.0, 0.0),
            pm.Waypoint(1.0, 0.0),
            pm.Waypoint(1.0, 1.0, yaw=-0.5),
            pm.Waypoint(0.0, 1.0),
        ]
        open_yaws = pm.compute_waypoint_yaws(wps, loop=False)
        self.assertAlmostEqual(open_yaws[0], 0.0, places=6)
        self.assertAlmostEqual(open_yaws[1], math.pi / 2.0, places=6)
        self.assertAlmostEqual(open_yaws[2], -0.5, places=6)
        self.assertAlmostEqual(open_yaws[3], math.pi, places=6)

        loop_yaws = pm.compute_waypoint_yaws(wps, loop=True)
        self.assertAlmostEqual(loop_yaws[3], -math.pi / 2.0, places=6)

    def test_save_and_load_waypoints_roundtrip(self) -> None:
        wps = [
            pm.Waypoint(1.23456, -0.5, yaw=None, name='dock'),
            pm.Waypoint(2.0, 3.5, yaw=1.57, name='desk'),
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            file_path = Path(tmpdir) / 'nested' / 'waypoints.json'
            count = pm.save_waypoints_file(file_path, wps)
            self.assertEqual(count, 2)
            self.assertTrue(file_path.is_file())

            loaded = pm.load_waypoints_file(file_path)
            self.assertEqual(len(loaded), 2)
            self.assertEqual(loaded[0].name, 'dock')
            self.assertAlmostEqual(loaded[0].x, 1.2346, places=4)
            self.assertAlmostEqual(loaded[0].y, -0.5, places=4)
            self.assertIsNone(loaded[0].yaw)
            self.assertEqual(loaded[1].name, 'desk')
            self.assertAlmostEqual(loaded[1].yaw, 1.57, places=4)


class TestPatrolStateMachine(unittest.TestCase):
    def test_add_reject_nonfinite_undo_and_clear(self) -> None:
        sm = pm.PatrolStateMachine()
        ok, _ = sm.add_waypoint(float('nan'), 1.0)
        self.assertFalse(ok)
        ok, _ = sm.add_waypoint(1.0, float('inf'))
        self.assertFalse(ok)

        self.assertTrue(sm.add_waypoint(1.0, 2.0)[0])
        self.assertTrue(sm.add_waypoint(3.0, 4.0)[0])
        self.assertEqual(len(sm.waypoints), 2)

        self.assertTrue(sm.undo_waypoint()[0])
        self.assertEqual(len(sm.waypoints), 1)

        self.assertTrue(sm.clear()[0])
        self.assertEqual(len(sm.waypoints), 0)
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm.undo_waypoint()[0])

    def test_single_lap_patrol_lifecycle(self) -> None:
        sm = pm.PatrolStateMachine()
        self.assertFalse(sm.start(loop=False)[0])

        sm.add_waypoint(0.0, 0.0)
        sm.add_waypoint(1.0, 0.0)
        ok, _ = sm.start(loop=False)
        self.assertTrue(ok)
        self.assertEqual(sm.state, 'MOVING')
        self.assertEqual(sm.lap, 1)
        self.assertEqual(sm.current_index, 0)

        self.assertEqual(sm.on_waypoint_succeeded(), 'DWELL')
        self.assertEqual(sm.state, 'WAITING')
        self.assertEqual(sm.visited_indices, {0})

        self.assertEqual(sm.advance_after_dwell(), 1)
        self.assertEqual(sm.state, 'MOVING')

        self.assertEqual(sm.on_waypoint_succeeded(), 'FINISHED')
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.visited_indices, {0, 1})

    def test_loop_patrol_wraps_and_increments_lap(self) -> None:
        sm = pm.PatrolStateMachine()
        sm.add_waypoint(0.0, 0.0)
        sm.add_waypoint(1.0, 0.0)
        sm.start(loop=True)

        self.assertEqual(sm.on_waypoint_succeeded(), 'DWELL')
        self.assertEqual(sm.advance_after_dwell(), 1)
        self.assertEqual(sm.on_waypoint_succeeded(), 'DWELL')
        self.assertEqual(sm.advance_after_dwell(), 0)
        self.assertEqual(sm.state, 'MOVING')
        self.assertEqual(sm.lap, 2)
        self.assertEqual(sm.visited_indices, set())

    def test_failure_skip_and_abort_behavior(self) -> None:
        sm_skip = pm.PatrolStateMachine(skip_failed_waypoint=True)
        sm_skip.add_waypoint(0.0, 0.0)
        sm_skip.add_waypoint(1.0, 0.0)
        sm_skip.start(loop=True)

        self.assertEqual(sm_skip.on_waypoint_failed(), 'NEXT')
        self.assertEqual(sm_skip.current_index, 1)
        self.assertEqual(sm_skip.state, 'MOVING')

        self.assertEqual(sm_skip.on_waypoint_failed(), 'ABORTED')
        self.assertEqual(sm_skip.state, 'IDLE')

        sm_strict = pm.PatrolStateMachine(skip_failed_waypoint=False)
        sm_strict.add_waypoint(0.0, 0.0)
        sm_strict.add_waypoint(1.0, 0.0)
        sm_strict.start(loop=True)
        self.assertEqual(sm_strict.on_waypoint_failed(), 'ABORTED')
        self.assertEqual(sm_strict.state, 'IDLE')


if __name__ == '__main__':
    unittest.main()
