"""Live rendering adapter around the frozen locomotion runner."""
import argparse
import json
import struct
import time
import zlib
from collections import deque
from pathlib import Path

import g1_baseline as runner


def encode_png(rgb):
    height, width, channels = rgb.shape
    if channels != 3:
        raise ValueError('RGB image required')

    def chunk(kind, payload):
        return (struct.pack('>I', len(payload)) + kind + payload
                + struct.pack('>I', zlib.crc32(kind + payload) & 0xffffffff))

    rows = b''.join(b'\x00' + row.tobytes() for row in rgb)
    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    return b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header) + chunk(b'IDAT', zlib.compress(rows, 2)) + chunk(b'IEND', b'')


def publish(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, allow_nan=False), encoding='utf-8')
    for attempt in range(5):
        try:
            temporary.replace(path)
            return
        except PermissionError:
            if attempt == 4:
                raise
            time.sleep(0.002)


def run(directory, mode, duration):
    import mujoco
    import numpy as np

    directory = Path(directory).resolve()
    frames = directory / 'frames'
    frames.mkdir()
    command = [0.2, 0., 0.] if mode == 'forward' else [0., 0., 0.]
    args = runner.parser().parse_args([
        'run', '--duration', str(duration), '--command', *map(str, command),
        '--wall-timeout', str(duration * 3 + 20), '--output', str(directory / 'runs'),
        '--motion-mode', 'pose', '--stop-file', str(directory / 'stop.request')
    ])
    renderer = None
    camera = mujoco.MjvCamera()
    camera.distance = 2.6
    camera.azimuth = 135
    camera.elevation = -18
    camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    camera.trackbodyid = 1
    history = deque(maxlen=600)
    wall_start = None
    image_id = 0
    frame_path = None
    frame_time = None
    def observe(sample, model, data):
        nonlocal renderer, wall_start, image_id, frame_path, frame_time
        if wall_start is None:
            wall_start = time.perf_counter() - data.time
        number = sample['step']
        if number % 50 == 0:
            if number % 100 == 0:
                if renderer is None:
                    renderer = mujoco.Renderer(model, height=360, width=640)
                renderer.update_scene(data, camera=camera)
                frame = renderer.render()
                image_id += 1
                frame_time = float(data.time)
                frame_path = f'frames/frame-{image_id:06d}.png'
                (directory / frame_path).write_bytes(encode_png(frame))
                old = frames / f'frame-{image_id - 10:06d}.png'
                try:
                    old.unlink(missing_ok=True)
                except PermissionError:
                    pass
            item = {'time': float(data.time), 'x': float(data.qpos[0]), 'y': float(data.qpos[1]),
                    'speed': sample['base_linear_velocity_body_m_s'][0], 'target': sample['command'][0],
                    'height': float(data.qpos[2]), 'tilt': sample['tilt_rad'],
                    'torque': float(np.abs(data.ctrl).max()), 'yaw_error': sample['yaw_error_rad'],
                    'position_error': float(np.linalg.norm(sample['position_error_world_m']))}
            history.append(item)
            publish(directory / 'state.json', {
                **item, 'command': command, 'policy_command': sample['policy_command'],
                'motion_phase': sample['motion_phase'], 'foot_contacts': sample['foot_contacts'],
                'step': number, 'duration': duration,
                'contact_count': int(data.ncon), 'image_id': image_id, 'frame_path': frame_path, 'frame_time': frame_time,
                'updated_monotonic': time.monotonic(), 'history': list(history)
            })
        delay = wall_start + data.time - time.perf_counter()
        if delay > 0:
            time.sleep(delay)

    try:
        code = runner.execute(args, observer=observe)
    finally:
        if renderer is not None:
            renderer.close()
    for path in (directory / 'runs').glob('*/manifest.json'):
        manifest = json.loads(path.read_text(encoding='utf-8'))
        manifest['source']['files']['development/demo_worker.py'] = runner.sha256(__file__)
        manifest['presentation'] = {'kind': 'live_browser_mujoco', 'frame_size': [640, 360],
                                    'timing_note': 'control compute timing excludes observer rendering/pacing'}
        runner.write_json(path, manifest)
    return code


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--mode', choices=['zero', 'forward'], required=True)
    parser.add_argument('--duration', type=int, choices=[30, 60, 120], required=True)
    options = parser.parse_args()
    raise SystemExit(run(options.directory, options.mode, options.duration))
