"""Local browser console for the frozen G1 locomotion baseline."""
import argparse
import json
import os
import subprocess
import sys
import threading
import time
import uuid
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import baseline_suite
import g1_baseline as runner

WEB = Path(__file__).with_name('web')


class Controller:
    def __init__(self, output):
        self.output = Path(output).resolve()
        self.lock = threading.RLock()
        self.process = None
        self.directory = None
        self.log = None
        self.stopping_at = None
        self.deadline = None
        self.session = None
        self.forced = None

    def start(self, request):
        mode = request.get('mode')
        duration = request.get('duration')
        if mode not in ('zero', 'forward') or type(duration) is not int or duration not in (30, 60, 120):
            raise ValueError('mode must be zero/forward and duration must be 30/60/120')
        with self.lock:
            self._refresh()
            if self.process is not None and self.process.poll() is None:
                raise RuntimeError('a demonstration is already running')
            profile = json.loads(baseline_suite.PROFILE.read_text(encoding='utf-8'))
            baseline_suite.verify_files(profile)
            baseline_suite.verify_environment(profile)
            identifier = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex[:8]
            self.directory = self.output / identifier
            self.directory.mkdir(parents=True, exist_ok=False)
            self.stopping_at = None
            self.forced = None
            command = [sys.executable, str(Path(__file__).with_name('demo_worker.py')),
                       '--directory', str(self.directory), '--mode', mode, '--duration', str(duration)]
            self.session = {'schema_version': 'g1-web-demo/v1', 'session_id': identifier,
                            'started_at_utc': runner.utc_now(), 'ended_at_utc': None,
                            'mode': mode, 'duration': duration, 'status': 'starting', 'exit_code': None,
                            'source': {str(p.relative_to(runner.ROOT)).replace('\\', '/'): runner.sha256(p)
                                       for p in [Path(__file__), Path(__file__).with_name('demo_worker.py'), WEB / 'index.html']},
                            'profile_sha256': runner.sha256(baseline_suite.PROFILE), 'command': command}
            runner.write_json(self.directory / 'session.json', self.session)
            try:
                self.log = (self.directory / 'console.log').open('w', encoding='utf-8')
                self.process = subprocess.Popen(command, cwd=self.directory, stdout=self.log, stderr=subprocess.STDOUT,
                                                start_new_session=os.name != 'nt')
                self.deadline = time.monotonic() + duration * 3 + 40
            except OSError as error:
                if self.log:
                    self.log.close()
                self.session.update(status='blocked', error=str(error), ended_at_utc=runner.utc_now())
                runner.write_json(self.directory / 'session.json', self.session)
                raise
            return self.snapshot()

    def _refresh(self):
        if self.process is None:
            return
        now = time.monotonic()
        if self.process.poll() is None:
            if now > self.deadline or (self.stopping_at and now - self.stopping_at > 12):
                self.forced = 'timed_out' if now > self.deadline else 'interrupted'
                baseline_suite.terminate_owned(self.process)
            else:
                return
        if self.session.get('ended_at_utc') is None:
            result = self.result()
            status = result.get('execution', {}).get('outcome', 'failed')
            expected_code = result.get('execution', {}).get('exit_code')
            if result and (expected_code is None or expected_code != self.process.returncode):
                status = 'failed'
                self.session['error'] = 'adapter exit code differs from physical run result; inspect console.log'
            self.session.update(status=self.forced or status, exit_code=self.process.returncode,
                                ended_at_utc=runner.utc_now(), process_cleanup_verified=True,
                                console_sha256=runner.sha256(self.directory / 'console.log'))
            if not result:
                self.session['error'] = 'worker exited without finalized evidence; inspect console.log'
            if self.forced:
                self.session['error'] = 'supervisor terminated owned process; original run state retained'
            if self.log:
                self.log.close()
            runner.write_json(self.directory / 'session.json', self.session)

    def snapshot(self):
        with self.lock:
            self._refresh()
            if self.directory is None:
                return {'status': 'idle', 'running': False, 'live': False, 'history': []}
            state = {}
            try:
                state = json.loads((self.directory / 'state.json').read_text(encoding='utf-8'))
            except (OSError, ValueError):
                pass
            running = self.process is not None and self.process.poll() is None
            status = ('stopping' if self.stopping_at else ('running' if state else 'starting')) if running else self.session['status']
            state.update(status=status, running=running, session_id=self.session['session_id'],
                         live=bool(running and state.get('frame_path') and time.monotonic() - state.get('updated_monotonic', 0) < 2),
                         error=self.session.get('error'), evidence_available=bool(list((self.directory / 'runs').glob('*/manifest.json'))))
            return state

    def stop(self):
        with self.lock:
            self._refresh()
            if self.process is not None and self.process.poll() is None:
                (self.directory / 'stop.request').touch()
                if self.stopping_at is None:
                    self.stopping_at = time.monotonic()
            return self.snapshot()

    def result(self):
        with self.lock:
            if self.directory is None:
                return {}
            paths = list((self.directory / 'runs').glob('*/manifest.json'))
            return json.loads(paths[0].read_text(encoding='utf-8')) if len(paths) == 1 else {}

    def frame(self):
        with self.lock:
            state = self.snapshot()
            relative = state.get('frame_path')
            return (self.directory / relative).read_bytes() if relative else None

    def close(self):
        if self.process is None:
            return
        self.stop()
        if self.process is not None and self.process.poll() is None:
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.forced = 'interrupted'
                baseline_suite.terminate_owned(self.process)
        with self.lock:
            self._refresh()


def handler(controller):
    class Handler(BaseHTTPRequestHandler):
        def send(self, code, body, content_type):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, code, value):
            self.send(code, json.dumps(value, ensure_ascii=False).encode('utf-8'), 'application/json; charset=utf-8')

        def do_GET(self):
            try:
                path = urlparse(self.path).path
                if path == '/':
                    self.send(200, (WEB / 'index.html').read_bytes(), 'text/html; charset=utf-8')
                elif path == '/api/state':
                    self.send_json(200, controller.snapshot())
                elif path == '/api/result':
                    self.send_json(200, controller.result())
                elif path == '/frame.png':
                    frame = controller.frame()
                    self.send(200 if frame else 204, frame or b'', 'image/png')
                else:
                    self.send_json(404, {'error': 'not found'})
            except (OSError, ValueError) as error:
                self.send_json(500, {'error': str(error)})

        def do_POST(self):
            try:
                origin = self.headers.get('Origin')
                if origin and urlparse(origin).netloc != self.headers.get('Host'):
                    self.send_json(403, {'error': 'origin rejected'})
                    return
                length = int(self.headers.get('Content-Length', 0))
                if self.headers.get_content_type() != 'application/json' or not 0 < length <= 4096:
                    raise ValueError('small application/json request required')
                request = json.loads(self.rfile.read(length))
                if not isinstance(request, dict):
                    raise ValueError('JSON object required')
                if self.path == '/api/start':
                    self.send_json(200, controller.start(request))
                elif self.path == '/api/stop':
                    self.send_json(200, controller.stop())
                else:
                    self.send_json(404, {'error': 'not found'})
            except (ValueError, KeyError) as error:
                self.send_json(400, {'error': str(error)})
            except RuntimeError as error:
                self.send_json(409, {'error': str(error)})
            except OSError as error:
                self.send_json(500, {'error': str(error)})

        def log_message(self, format, *args):
            if args and str(args[1]).startswith(('4', '5')):
                super().log_message(format, *args)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8124)
    args = parser.parse_args()
    controller = Controller(runner.ROOT / 'evidence/web-demo')
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler(controller))
    server.timeout = 0.25
    print(f'G1 console ready: http://127.0.0.1:{server.server_port}', flush=True)
    try:
        while True:
            server.handle_request()
            controller.snapshot()
    except KeyboardInterrupt:
        pass
    finally:
        controller.close()
        server.server_close()


if __name__ == '__main__':
    main()
