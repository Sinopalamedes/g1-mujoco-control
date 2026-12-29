import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motion_control import PlanarController, evaluate_quality


class MotionControlTests(unittest.TestCase):
    def test_reference_uses_initial_heading(self):
        quaternion = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
        controller = PlanarController([1, 2], quaternion, [0.2, 0, 0])
        result = controller.evaluate(5, [1, 3], quaternion)
        np.testing.assert_allclose(result['reference_position_world_m'], [1, 3], atol=1e-12)
        np.testing.assert_allclose(result['policy_command'], [0.2, 0, 0], atol=1e-12)

    def test_zero_task_corrects_position_and_heading(self):
        controller = PlanarController([0, 0], [1, 0, 0, 0], [0, 0, 0])
        result = controller.evaluate(1, [0.1, -0.1], [1, 0, 0, 0])
        np.testing.assert_allclose(result['policy_command'], [-0.05, 0.05, 0])

    def test_heading_wrap_and_command_limits(self):
        quaternion = [0, 0, 0, 1]
        controller = PlanarController([0, 0], [1, 0, 0, 0], [0.2, 0, 0])
        result = controller.evaluate(1, [100, 100], quaternion)
        self.assertTrue(np.all(np.abs(result['policy_command']) <= [0.5, 0.3, 0.5]))
        self.assertLessEqual(abs(result['yaw_error_rad']), math.pi)

    def test_stop_ramp_integrates_reference_then_holds(self):
        controller = PlanarController([0, 0], [1, 0, 0, 0], [0.2, 0, 0])
        controller.request_stop(2)
        controller.request_stop(3)
        half = controller.evaluate(3, [0.55, 0], [1, 0, 0, 0])
        np.testing.assert_allclose(half['task_command'], [0.1, 0, 0])
        np.testing.assert_allclose(half['reference_position_world_m'], [0.55, 0])
        end = controller.evaluate(8, [0.6, 0], [1, 0, 0, 0])
        np.testing.assert_allclose(end['reference_position_world_m'], [0.6, 0])
        np.testing.assert_allclose(end['policy_command'], [0, 0, 0], atol=1e-12)
        self.assertEqual(end['motion_phase'], 'holding')

    def test_quality_rejects_drift_and_requires_physical_holding_window(self):
        samples = []
        for second in range(9):
            samples.append({'sim_time_s': second, 'base_position_m': [0, 0, 0.78],
                            'base_linear_velocity_world_m_s': [0, 0, 0], 'tilt_rad': 0.05,
                            'position_error_world_m': [0, 0], 'yaw_error_rad': 0,
                            'task_requested_command': [0.2, 0, 0], 'stop_requested_sim_s': 2,
                            'base_linear_velocity_body_m_s': [0.2, 0, 0]})
        result = evaluate_quality(samples)
        self.assertTrue(result['passed'])
        self.assertTrue(result['stop_verified'])
        samples[-1]['position_error_world_m'] = [0, 0.3]
        self.assertFalse(evaluate_quality(samples)['passed'])
        self.assertFalse(evaluate_quality(samples[:3])['stop_verified'])


if __name__ == '__main__':
    unittest.main()
