import json
import sys
import tempfile
import time
import unittest
import subprocess
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import demo_server
from demo_worker import encode_png


class DemoTests(unittest.TestCase):
    def test_adapter_failure_overrides_successful_physics_result(self):
        with tempfile.TemporaryDirectory() as directory:
            controller = demo_server.Controller(Path(directory))
            self.addCleanup(controller.close)
            controller.directory = Path(directory)
            run = Path(directory) / 'runs/example'
            run.mkdir(parents=True)
            (run / 'manifest.json').write_text(json.dumps({'execution': {'outcome': 'succeeded', 'exit_code': 0}}))
            (Path(directory) / 'console.log').write_text('adapter cleanup failed')
            controller.session = {'ended_at_utc': None, 'session_id': 'example'}
            controller.process = subprocess.Popen([sys.executable, '-c', 'raise SystemExit(1)'])
            controller.process.wait()
            self.assertEqual(controller.snapshot()['status'], 'failed')
            self.assertIn('exit', controller.session['error'])

    def test_png_contains_actual_rgb_pixels(self):
        pixels = np.array([[[255, 0, 0], [0, 255, 0]]], dtype=np.uint8)
        png = encode_png(pixels)
        self.assertEqual(png[:8], b'\x89PNG\r\n\x1a\n')
        offset = 8
        while offset < len(png):
            length = int.from_bytes(png[offset:offset + 4], 'big')
            if png[offset + 4:offset + 8] == b'IDAT':
                self.assertEqual(zlib.decompress(png[offset + 8:offset + 8 + length]),
                                 b'\x00\xff\x00\x00\x00\xff\x00')
                break
            offset += length + 12
        else:
            self.fail('missing PNG image data')

    def test_idle_state_and_invalid_commands(self):
        with tempfile.TemporaryDirectory() as directory:
            controller = demo_server.Controller(Path(directory))
            self.addCleanup(controller.close)
            self.assertEqual(controller.snapshot()['status'], 'idle')
            for command in [{'mode': 'arbitrary', 'duration': 30},
                            {'mode': 'forward', 'duration': -1},
                            {'mode': 'forward', 'duration': True}]:
                with self.assertRaises(ValueError):
                    controller.start(command)

    def test_stop_reaps_real_worker_and_preserves_cancelled_run(self):
        with tempfile.TemporaryDirectory() as directory:
            controller = demo_server.Controller(Path(directory))
            self.addCleanup(controller.close)
            controller.start({'mode': 'forward', 'duration': 30})
            with self.assertRaises(RuntimeError):
                controller.start({'mode': 'forward', 'duration': 30})
            controller.stop()
            deadline = time.monotonic() + 20
            while controller.snapshot()['running'] and time.monotonic() < deadline:
                time.sleep(0.1)
            state = controller.snapshot()
            self.assertFalse(state['running'])
            self.assertEqual(state['status'], 'cancelled')
            manifest = controller.result()
            self.assertEqual(manifest['execution']['outcome'], 'cancelled')
            self.assertTrue(manifest['lifecycle']['control_zero_verified'])


if __name__ == '__main__':
    unittest.main()
