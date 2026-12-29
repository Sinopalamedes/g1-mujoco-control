import copy
import sys
import unittest
import json
import tempfile
import subprocess
from unittest.mock import patch
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import g1_baseline as baseline


class ContractTests(unittest.TestCase):
    def setUp(self):
        self.config = baseline.load_config(baseline.DEFAULT_CONFIG)

    def test_rejects_invalid_dimensions_and_nonfinite_parameters(self):
        for key, value in [('num_obs', 46), ('control_decimation', 0),
                           ('simulation_dt', float('nan')), ('kps', [1])]:
            with self.subTest(key=key):
                config = copy.deepcopy(self.config)
                config[key] = value
                with self.assertRaises(ValueError):
                    baseline.validate_config(config)

    def test_observation_order_scaling_and_phase(self):
        import mujoco
        model = mujoco.MjModel.from_xml_path(str(self.config['xml_path']))
        data = mujoco.MjData(model)
        baseline.reset(model, data, None, self.config)
        data.qvel[3:6] = [4, 8, 12]
        data.qvel[6:] = 2
        obs = baseline.observation(self.config, data, np.ones(12), [0.1, 0.2, 0.3])
        self.assertEqual(obs.shape, (47,))
        np.testing.assert_allclose(obs[:9], [1, 2, 3, 0, 0, -1, 0.2, 0.4, 0.075])
        np.testing.assert_allclose(obs[9:21], np.zeros(12), atol=1e-7)
        np.testing.assert_allclose(obs[21:33], np.full(12, 0.1))
        np.testing.assert_allclose(obs[33:45], np.ones(12))
        np.testing.assert_allclose(obs[45:], [0, 1])

    def test_rejects_bad_policy_outputs(self):
        for action in [np.zeros(11), np.full(12, np.nan), np.full((2, 12), 1)]:
            with self.assertRaises(ValueError):
                baseline.validate_action(action)

    def test_fall_and_nonfinite_detection(self):
        import mujoco
        model = mujoco.MjModel.from_xml_path(str(self.config['xml_path']))
        data = mujoco.MjData(model)
        baseline.reset(model, data, None, self.config)
        height = data.qpos[2]
        baseline.check_state(data, height, 0.6, 0.8)
        data.qpos[2] = height * 0.5
        with self.assertRaises(baseline.SafetyStop):
            baseline.check_state(data, height, 0.6, 0.8)
        data.qpos[2] = float('nan')
        with self.assertRaises(baseline.SafetyStop):
            baseline.check_state(data, height, 0.6, 0.8)

    def test_recurrent_policy_reset_restores_initial_output(self):
        import mujoco
        import torch
        model = mujoco.MjModel.from_xml_path(self.config['xml_path'])
        data = mujoco.MjData(model)
        policy = torch.jit.load(self.config['policy_path']).eval()
        baseline.reset(model, data, policy, self.config)
        obs = baseline.observation(self.config, data, np.zeros(12), [0, 0, 0])
        first = baseline.infer(policy, obs).copy()
        for _ in range(5):
            baseline.infer(policy, obs)
        baseline.reset(model, data, policy, self.config)
        np.testing.assert_array_equal(baseline.infer(policy, obs), first)

    def test_model_rejects_reordered_actuators(self):
        import mujoco
        model = mujoco.MjModel.from_xml_path(self.config['xml_path'])
        model.actuator_trnid[[0, 1]] = model.actuator_trnid[[1, 0]]
        with self.assertRaises(ValueError):
            baseline.validate_model(model, self.config)

    def test_mujoco_automatic_reset_is_a_failure(self):
        import mujoco
        import torch
        model = mujoco.MjModel.from_xml_path(self.config['xml_path'])
        data = mujoco.MjData(model)
        policy = torch.jit.load(self.config['policy_path']).eval()
        baseline.reset(model, data, policy, self.config)
        data.qvel[0] = 1e12
        args = baseline.parser().parse_args(['run', '--duration', '0.02'])
        with self.assertRaisesRegex(baseline.SafetyStop, 'simulator'):
            baseline.simulate(model, data, policy, self.config, args, [], {'dropped_samples': 0})


class ExecutionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.args = baseline.parser().parse_args(['run', '--duration', '0.1', '--output', self.temp.name])

    def result(self):
        directories = list(Path(self.temp.name).iterdir())
        self.assertEqual(len(directories), 1)
        directory = directories[0]
        return directory, json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))

    def test_short_run_preserves_hashed_telemetry_and_identity(self):
        self.assertEqual(baseline.execute(self.args), 0)
        directory, result = self.result()
        self.assertEqual(result['execution']['outcome'], 'succeeded')
        samples = [json.loads(s) for s in (directory / 'telemetry.ndjson').read_text().splitlines()]
        self.assertEqual([s['step'] for s in samples], [10, 20, 30, 40, 50])
        self.assertEqual(result['metrics']['sample_count'], 5)
        self.assertGreater(result['metrics']['compute_wall_s_p50_p95_max'][0], 0)
        self.assertEqual(result['inputs']['joint_order'][0], 'left_hip_pitch_joint')
        for artifact in result['artifacts']:
            self.assertEqual(baseline.sha256(directory / artifact['path']), artifact['sha256'])
        self.assertTrue(result['lifecycle']['control_zero_verified'])

    def test_observer_receives_recorded_post_interval_state(self):
        observed = []

        def observe(sample, model, data):
            self.assertAlmostEqual(sample['sim_time_s'], data.time)
            observed.append(sample['policy_command'])

        self.assertEqual(baseline.execute(self.args, observer=observe), 0)
        directory, _ = self.result()
        recorded = [json.loads(s)['policy_command'] for s in (directory / 'telemetry.ndjson').read_text().splitlines()]
        self.assertEqual(observed, recorded)

    def test_scheduled_stop_keeps_physics_running_and_verifies_holding(self):
        self.args = baseline.parser().parse_args(['run', '--duration', '10', '--command', '0.2', '0', '0',
                                                  '--motion-mode', 'pose', '--stop-at', '3', '--output', self.temp.name])
        self.assertEqual(baseline.execute(self.args), 0)
        directory, result = self.result()
        self.assertTrue(result['metrics']['motion_quality']['stop_verified'])
        self.assertGreater(result['lifecycle']['final_sim_time_s'], 9.9)
        rows = [json.loads(s) for s in (directory / 'telemetry.ndjson').read_text().splitlines()]
        self.assertEqual(rows[-1]['motion_phase'], 'holding')
        self.assertEqual(rows[-1]['command'], [0, 0, 0])
        self.assertIn('left', rows[-1]['foot_contacts'])
        self.assertIn('policy_command', rows[-1])

    def test_stop_file_decelerates_before_cancelled_exit(self):
        import mujoco
        signal = Path(self.temp.name) / 'request.stop'
        args = baseline.parser().parse_args(['run', '--duration', '30', '--command', '0.2', '0', '0',
                                              '--stop-file', str(signal), '--output', self.temp.name])
        original_step = mujoco.mj_step

        def request_after_motion(model, data):
            original_step(model, data)
            if data.time >= 2:
                signal.touch(exist_ok=True)

        with patch.object(mujoco, 'mj_step', side_effect=request_after_motion):
            self.assertEqual(baseline.execute(args), 130)
        path = next(Path(self.temp.name).glob('*/manifest.json'))
        result = json.loads(path.read_text(encoding='utf-8'))
        self.assertEqual(result['execution']['outcome'], 'cancelled')
        self.assertTrue(result['lifecycle']['base_hold_verified'])
        self.assertTrue(result['metrics']['motion_quality']['passed'])
        self.assertGreater(result['lifecycle']['final_sim_time_s'], 7.9)

    def test_missing_config_is_blocked_with_error_evidence(self):
        self.args.config = str(Path(self.temp.name) / 'missing.yaml')
        self.assertEqual(baseline.execute(self.args), 2)
        directory, result = self.result()
        self.assertEqual(result['execution']['outcome'], 'blocked')
        self.assertTrue((directory / 'error.txt').is_file())

    def test_timeout_and_cancellation_keep_distinct_terminal_states(self):
        for error, code, outcome in [(TimeoutError('test'), 3, 'timed_out'),
                                      (KeyboardInterrupt(), 130, 'cancelled'),
                                      (baseline.SafetyStop('fall_detected'), 2, 'failed')]:
            with self.subTest(outcome=outcome), tempfile.TemporaryDirectory() as directory:
                self.args.output = directory
                with patch.object(baseline, 'simulate', side_effect=error):
                    self.assertEqual(baseline.execute(self.args), code)
                path = next(Path(directory).glob('*/manifest.json'))
                result = json.loads(path.read_text(encoding='utf-8'))
                self.assertEqual(result['execution']['outcome'], outcome)
                self.assertTrue(result['lifecycle']['control_zero_verified'])

    def test_sample_limit_is_reported_when_run_finishes(self):
        self.args.max_samples = 1
        self.assertEqual(baseline.execute(self.args), 2)
        _, result = self.result()
        self.assertEqual(result['integrity']['dropped_samples'], 4)
        self.assertEqual(result['integrity']['state'], 'partial')

    def test_sample_limit_is_reported_even_when_later_inference_fails(self):
        self.args.max_samples = 1
        original = baseline.infer
        calls = [0]

        def failing_inference(policy, obs):
            calls[0] += 1
            if calls[0] == 5:
                raise ValueError('injected policy failure')
            return original(policy, obs)

        with patch.object(baseline, 'infer', side_effect=failing_inference):
            self.assertEqual(baseline.execute(self.args), 2)
        _, result = self.result()
        self.assertEqual(result['integrity']['dropped_samples'], 2)
        self.assertEqual(result['integrity']['state'], 'partial')

    def test_telemetry_write_failure_leaves_failed_manifest(self):
        original = Path.open

        def fail_telemetry(path, *args, **kwargs):
            if path.name == 'telemetry.ndjson':
                raise OSError('injected disk failure')
            return original(path, *args, **kwargs)

        with patch.object(Path, 'open', fail_telemetry):
            self.assertEqual(baseline.execute(self.args), 4)
        _, result = self.result()
        self.assertEqual(result['execution']['error_code'], 'EvidenceWriteError')
        self.assertEqual(result['integrity']['state'], 'partial')

    def test_missing_dependencies_still_create_blocked_manifest(self):
        result = subprocess.run([sys.executable, '-S', str(Path(baseline.__file__)),
                                 'check', '--output', self.temp.name], capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        _, manifest = self.result()
        self.assertEqual(manifest['execution']['outcome'], 'blocked')

    def test_interrupt_during_substeps_records_missing_tail(self):
        import mujoco
        original = mujoco.mj_step
        calls = [0]

        def interrupted_step(model, data):
            original(model, data)
            calls[0] += 1
            if calls[0] == 2:
                raise KeyboardInterrupt()

        with patch.object(mujoco, 'mj_step', side_effect=interrupted_step):
            self.assertEqual(baseline.execute(self.args), 130)
        _, result = self.result()
        self.assertEqual(result['integrity']['state'], 'partial')
        self.assertEqual(result['lifecycle']['final_step'], 2)
        self.assertEqual(result['integrity']['unlogged_tail_steps'], 2)


if __name__ == '__main__':
    unittest.main()
