import json
import sys
import tempfile
import unittest
import platform
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import baseline_suite as suite


class BaselineSuiteTests(unittest.TestCase):
    def test_missing_profile_keeps_terminal_report(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.assertEqual(suite.execute(root / 'missing.json', root / 'output'), 1)
            reports = list((root / 'output').glob('*/report.json'))
            self.assertEqual(len(reports), 1)
            result = json.loads(reports[0].read_text())
            self.assertEqual(result['outcome'], 'failed')
            self.assertIn('FileNotFoundError', result['errors'][0])

    def test_cancelled_test_process_keeps_cancelled_suite_state(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            profile = {'files': {}, 'python': platform.python_version(), 'os': platform.system(),
                       'dependencies': {}, 'groups': [], 'repetitions': 1, 'process_timeout_s': 1}
            path = root / 'profile.json'
            path.write_text(json.dumps(profile))
            with patch.object(suite, 'launch', return_value={'outcome': 'cancelled', 'exit_code': -1}):
                self.assertEqual(suite.execute(path, root / 'output'), 130)
            report = next((root / 'output').glob('*/report.json'))
            self.assertEqual(json.loads(report.read_text())['outcome'], 'cancelled')

    def test_frozen_files_reject_drift(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            asset = root / 'model.xml'
            asset.write_text('original')
            profile = {'files': {'model.xml': suite.runner.sha256(asset)}}
            suite.verify_files(profile, root)
            asset.write_text('changed')
            with self.assertRaisesRegex(ValueError, 'model.xml'):
                suite.verify_files(profile, root)

    def test_physics_comparison_ignores_wall_clock_only(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'telemetry.ndjson'
            sample = {'step': 10, 'sim_time_s': 0.02, 'action': [0.1],
                      'compute_wall_s': 0.001, 'inference_wall_s': 0.0001}
            path.write_text(json.dumps(sample) + '\n')
            original = suite.physics_hash(path)
            sample['compute_wall_s'] = 0.002
            path.write_text(json.dumps(sample) + '\n')
            self.assertEqual(suite.physics_hash(path), original)
            sample['action'] = [0.2]
            path.write_text(json.dumps(sample) + '\n')
            self.assertNotEqual(suite.physics_hash(path), original)

    def test_supervisor_terminates_stalled_owned_process(self):
        with tempfile.TemporaryDirectory() as directory:
            child = 'import time; time.sleep(20)'
            parent = ('import subprocess,sys,time; '
                      f'subprocess.Popen([sys.executable,"-c",{child!r}]); '
                      'print("child started",flush=True); time.sleep(20)')
            result = suite.launch([sys.executable, '-c', parent],
                                  Path(directory), 1.0, Path(directory) / 'process.log')
            self.assertEqual(result['outcome'], 'timed_out')
            self.assertTrue(result['cleanup_verified'])

    def test_evidence_verification_rejects_hash_damage(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            artifact = root / 'telemetry.ndjson'
            artifact.write_text('')
            manifest = {'execution': {'outcome': 'blocked', 'exit_code': 2},
                        'artifacts': [{'path': 'telemetry.ndjson', 'sha256': suite.runner.sha256(artifact)}]}
            (root / 'manifest.json').write_text(json.dumps(manifest))
            artifact.write_text('damaged')
            with self.assertRaisesRegex(ValueError, 'hash'):
                suite.verify_artifacts(root, manifest)


if __name__ == '__main__':
    unittest.main()
