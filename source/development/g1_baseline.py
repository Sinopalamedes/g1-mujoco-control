"""Headless G1 locomotion baseline. Run --help for the public CLI."""
import argparse
import hashlib
import importlib.metadata
import json
import math
import platform
import sys
import time
import traceback
import uuid
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
UPSTREAM = ROOT / 'upstream' / 'unitree_rl_gym'
DEFAULT_CONFIG = UPSTREAM / 'deploy/deploy_mujoco/configs/g1.yaml'
JOINTS = [f'{side}_{joint}_joint' for side in ('left', 'right')
          for joint in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')]


class SafetyStop(RuntimeError):
    pass


class MotionQualityFailure(RuntimeError):
    pass


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    temporary.replace(path)


def validate_config(config):
    import numpy as np
    if config['num_actions'] != 12 or config['num_obs'] != 47:
        raise ValueError('G1 contract requires 12 actions and 47 observations')
    decimation = config['control_decimation']
    if isinstance(decimation, bool) or not isinstance(decimation, int) or decimation <= 0:
        raise ValueError('control_decimation must be a positive integer')
    for name in ('simulation_dt', 'simulation_duration', 'ang_vel_scale',
                 'dof_pos_scale', 'dof_vel_scale', 'action_scale'):
        value = float(config[name])
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be finite and positive')
    for name, size in [('kps', 12), ('kds', 12), ('default_angles', 12),
                       ('cmd_scale', 3), ('cmd_init', 3)]:
        values = np.asarray(config[name], dtype=np.float64)
        if values.shape != (size,) or not np.isfinite(values).all():
            raise ValueError(f'{name} requires {size} finite values')
        if name in ('kps', 'kds') and (values < 0).any():
            raise ValueError(f'{name} must be nonnegative')


def load_config(path):
    import yaml
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    validate_config(config)
    for key in ('policy_path', 'xml_path'):
        value = config[key].replace('{LEGGED_GYM_ROOT_DIR}', str(UPSTREAM))
        resolved = Path(value)
        if not resolved.is_absolute():
            resolved = Path(path).resolve().parent / resolved
        config[key] = str(resolved.resolve())
    return config


def gravity(quaternion):
    import numpy as np
    w, x, y, z = quaternion
    return np.array([2 * (-z*x + w*y), -2 * (z*y + w*x),
                     1 - 2 * (w*w + z*z)])


def observation(config, data, action, command):
    import numpy as np
    phase = 2 * math.pi * data.time / 0.8
    obs = np.concatenate([
        data.qvel[3:6] * config['ang_vel_scale'], gravity(data.qpos[3:7]),
        np.asarray(command) * config['cmd_scale'],
        (data.qpos[7:] - config['default_angles']) * config['dof_pos_scale'],
        data.qvel[6:] * config['dof_vel_scale'], action, [math.sin(phase), math.cos(phase)]
    ]).astype(np.float32)
    if obs.shape != (47,) or not np.isfinite(obs).all():
        raise ValueError('invalid observation')
    return obs


def validate_action(action):
    import numpy as np
    action = np.asarray(action)
    if action.shape != (12,) or not np.isfinite(action).all():
        raise ValueError('policy must return 12 finite actions')
    return action


def check_state(data, initial_height, min_height_ratio, max_tilt):
    import numpy as np
    if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
        raise SafetyStop('nonfinite_state')
    tilt = math.acos(float(np.clip(-gravity(data.qpos[3:7])[2], -1, 1)))
    if data.qpos[2] < initial_height * min_height_ratio or tilt > max_tilt:
        raise SafetyStop('fall_detected')


def reset(model, data, policy, config):
    import mujoco
    mujoco.mj_resetData(model, data)
    data.qpos[7:] = config['default_angles']
    data.qvel[:] = 0
    data.ctrl[:] = 0
    if policy is not None and hasattr(policy, 'reset_memory'):
        policy.reset_memory()
    mujoco.mj_forward(model, data)


def validate_model(model, config):
    import mujoco
    import numpy as np
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(j))
             for j in model.actuator_trnid[:, 0]]
    if model.nq != 19 or model.nv != 18 or model.nu != 12 or names != JOINTS:
        raise ValueError('model dimensions or actuator joint order mismatch')
    joint_ids = model.actuator_trnid[:, 0]
    if not np.array_equal(model.jnt_qposadr[joint_ids], np.arange(7, 19)):
        raise ValueError('unsupported qpos mapping')
    if not np.array_equal(model.jnt_dofadr[joint_ids], np.arange(6, 18)):
        raise ValueError('unsupported velocity mapping')
    if not np.all(model.jnt_actfrclimited[joint_ids]):
        raise ValueError('model must define actuator force limits')
    if not np.allclose(model.actuator_gear[:, 0], 1) or np.any(model.actuator_gear[:, 1:]):
        raise ValueError('unsupported actuator gear')
    limits = model.jnt_actfrcrange[joint_ids].copy()
    if not np.isfinite(limits).all() or np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError('invalid torque limits')
    angles = np.asarray(config['default_angles'])
    ranges = model.jnt_range[joint_ids]
    if np.any(angles < ranges[:, 0]) or np.any(angles > ranges[:, 1]):
        raise ValueError('default angles outside joint limits')
    return limits


def infer(policy, obs):
    import torch
    with torch.inference_mode():
        output = policy(torch.from_numpy(obs).unsqueeze(0))
    action = output.detach().cpu().numpy()
    if action.shape != (1, 12):
        raise ValueError('policy output must have shape [1,12]')
    return validate_action(action[0])


def summarize(samples):
    if not samples:
        return {'sample_count': 0, 'speed_rmse_m_s': None, 'reason': 'no physical samples'}
    import numpy as np
    errors = np.asarray([np.asarray(s['base_linear_velocity_body_m_s'])[:2]
                         - np.asarray(s['command'])[:2] for s in samples])
    periods = np.asarray([s['compute_wall_s'] for s in samples])
    positions = np.asarray([s['joint_position_rad'] for s in samples])
    return {
        'definition_version': 'g1-baseline/v1', 'sample_count': len(samples),
        'window_sim_s': [samples[0]['sim_time_s'], samples[-1]['sim_time_s']],
        'speed_rmse_m_s': float(np.sqrt(np.mean(np.sum(errors**2, axis=1)))),
        'height_min_m': min(s['base_position_m'][2] for s in samples),
        'tilt_max_rad': max(s['tilt_rad'] for s in samples),
        'compute_wall_s_p50_p95_max': [float(v) for v in np.percentile(periods, [50, 95, 100])],
        'compute_overruns': int(np.sum(periods > samples[0]['control_period_sim_s'])),
        'torque_clip_count': sum(s['torque_clip_count'] for s in samples),
        'joint_position_min_max_rad': np.stack([positions.min(axis=0), positions.max(axis=0)], axis=1).tolist(),
        'joint_velocity_abs_max_rad_s': np.max(np.abs([s['joint_velocity_rad_s'] for s in samples]), axis=0).tolist(),
        'command_torque_abs_max_nm': np.max(np.abs([s['command_torque_nm'] for s in samples]), axis=0).tolist(),
        'actuator_force_abs_max_nm': np.max(np.abs([s['actuator_force_nm'] for s in samples]), axis=0).tolist(),
        'yaw_rate_rmse_rad_s': float(np.sqrt(np.mean([(s['base_angular_velocity_body_rad_s'][2] - s['command'][2])**2 for s in samples]))),
        'sampling': 'post-control interval, initial transient included; wall compute excludes final disk writes'
    }


def simulate(model, data, policy, config, args, samples, integrity, observer=None):
    import mujoco
    import numpy as np
    limits = validate_model(model, config)
    initial_height = float(data.qpos[2])
    action = np.zeros(12, dtype=np.float32)
    target = np.asarray(config['default_angles']).copy()
    start = time.perf_counter()
    steps = math.ceil(args.duration / config['simulation_dt'])
    executed = 0
    from motion_control import PlanarController, foot_contacts
    motion_mode = getattr(args, 'motion_mode', 'velocity')
    controller = PlanarController(data.qpos[:2], data.qpos[3:7], args.command) if motion_mode == 'pose' else None
    if controller is not None and args.stop_file and Path(args.stop_file).exists():
        raise KeyboardInterrupt()
    if controller is not None and args.stop_at is not None:
        controller.request_stop(args.stop_at)
    feet = {side: model.body(f'{side}_ankle_roll_link').id for side in ('left', 'right')}
    while executed < steps:
        cycle_start = time.perf_counter()
        if cycle_start - start >= args.wall_timeout:
            raise TimeoutError('wall_time_budget_exceeded')
        check_state(data, initial_height, args.min_height_ratio, args.max_tilt)
        if controller is not None and args.stop_file and Path(args.stop_file).exists():
            if controller.stop_time is None:
                controller.request_stop(data.time)
                steps = math.ceil((data.time + 6.) / config['simulation_dt'])
        motion = controller.evaluate(data.time, data.qpos[:2], data.qpos[3:7]) if controller is not None else None
        task_command = motion['task_command'] if motion else args.command
        policy_command = motion['policy_command'] if motion else args.command
        obs = observation(config, data, action, policy_command)
        inference_start = time.perf_counter()
        action = infer(policy, obs)
        inference_s = time.perf_counter() - inference_start
        if time.perf_counter() - start >= args.wall_timeout:
            raise TimeoutError('wall_time_budget_exceeded_after_inference')
        target = np.asarray(config['default_angles']) + action * config['action_scale']
        clipped = 0
        for _ in range(min(config['control_decimation'], steps - executed)):
            if time.perf_counter() - start >= args.wall_timeout:
                raise TimeoutError('wall_time_budget_exceeded')
            torque = (target - data.qpos[7:]) * config['kps'] - data.qvel[6:] * config['kds']
            if not np.isfinite(torque).all():
                raise SafetyStop('nonfinite_torque')
            limited = np.clip(torque, limits[:, 0], limits[:, 1])
            clipped += int(np.count_nonzero(torque != limited))
            data.ctrl[:] = limited
            before_step_time = data.time
            mujoco.mj_step(model, data)
            executed += 1
            if any(w.number for w in data.warning):
                raise SafetyStop('simulator_warning_or_automatic_reset')
            if not math.isclose(data.time, before_step_time + model.opt.timestep, abs_tol=1e-10):
                raise SafetyStop('simulator_time_discontinuity')
            # Preserve the triggering state before reporting a fall.
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                raise SafetyStop('nonfinite_state')
            tilt = math.acos(float(np.clip(-gravity(data.qpos[3:7])[2], -1, 1)))
            if data.qpos[2] < initial_height * args.min_height_ratio or tilt > args.max_tilt:
                break
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, data.qpos[3:7])
        velocity_body = rotation.reshape(3, 3).T @ data.qvel[:3]
        sample = {
            'step': executed, 'sim_time_s': float(data.time),
            'command': list(task_command), 'base_position_m': data.qpos[:3].tolist(),
            'base_quaternion_wxyz': data.qpos[3:7].tolist(),
            'base_linear_velocity_world_m_s': data.qvel[:3].tolist(),
            'base_linear_velocity_body_m_s': velocity_body.tolist(),
            'base_angular_velocity_body_rad_s': data.qvel[3:6].tolist(),
            'joint_position_rad': data.qpos[7:].tolist(), 'joint_velocity_rad_s': data.qvel[6:].tolist(),
            'action': action.tolist(), 'target_joint_position_rad': target.tolist(),
            'command_torque_nm': data.ctrl.tolist(), 'actuator_force_nm': data.actuator_force.tolist(),
            'contact_count': int(data.ncon), 'tilt_rad': tilt, 'inference_wall_s': inference_s,
            'compute_wall_s': time.perf_counter() - cycle_start,
            'control_period_sim_s': config['simulation_dt'] * config['control_decimation'],
            'torque_clip_count': clipped
        }
        if controller is not None:
            final_reference = controller.evaluate(data.time, data.qpos[:2], data.qpos[3:7])
            sample.update(final_reference)
            # Reference errors are post-interval, commands are those actually used before stepping.
            sample['policy_command'] = list(policy_command)
            sample['foot_contacts'] = foot_contacts(model, data, feet)
            sample['contact_solve_sim_time_s'] = max(0., float(data.time-model.opt.timestep))
        if len(samples) < args.max_samples:
            samples.append(sample)
        else:
            integrity['dropped_samples'] += 1
        check_state(data, initial_height, args.min_height_ratio, args.max_tilt)
        if observer is not None:
            observer(sample, model, data)


def execute(args, observer=None):
    run_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex[:8]
    run_dir = Path(args.output) / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    manifest = {
        'schema_version': 'experiment-evidence/v1', 'project_id': '04-nav2-mujoco',
        'run_id': run_id, 'experiment_id': args.mode, 'parent_run_id': args.parent_run_id,
        'source': {'revision': None, 'dirty': None, 'unknown_reason': 'project root has no Git repository',
                   'hash_algorithm': 'sha256', 'files': {'development/g1_baseline.py': sha256(__file__)}},
        'environment': {'os': platform.platform(), 'python': platform.python_version(), 'dependencies': {}},
        'inputs': {'seed': 0, 'config_path': str(Path(args.config).resolve()),
                   'requested': vars(args), 'effective_config': None},
        'timing': {'started_at_utc': utc_now(), 'ended_at_utc': None,
                   'clock': 'MuJoCo simulation seconds; perf_counter monotonic wall seconds for compute',
                   'wall_clock_resolution_s': time.get_clock_info('perf_counter').resolution,
                   'alignment': 'command before interval -> post-interval physical state'},
        'execution': {'command_redacted': ' '.join(sys.argv), 'exit_code': None,
                      'outcome': 'unknown', 'error_code': None},
        'integrity': {'state': 'partial', 'missing': ['run not finalized'], 'dropped_samples': 0},
        'artifacts': [], 'metrics': {},
        'lifecycle': {'stop_verified': None, 'cleanup_verified': None,
                      'reason': 'simulation not initialized; physical standstill not measured', 'reset_count': 0}
    }
    write_json(run_dir / 'manifest.json', manifest)
    samples = []
    data = None
    code = 1
    error_text = None
    try:
        for package in ('numpy', 'PyYAML', 'torch', 'mujoco'):
            manifest['environment']['dependencies'][package] = importlib.metadata.version(package)
        import mujoco
        import numpy as np
        import torch
        torch.set_num_threads(1)
        torch.manual_seed(0)
        config = load_config(args.config)
        manifest['source']['files']['development/motion_control.py'] = sha256(Path(__file__).with_name('motion_control.py'))
        if args.motion_mode == 'pose':
            manifest['inputs']['motion_controller'] = {'kind': 'MuJoCo ground-truth planar feedback',
                                                      'position_gain_per_s': 0.5, 'yaw_gain_per_s': 1.5,
                                                      'stop_ramp_s': 2., 'stop_hold_observation_s': 6.}
        manifest['inputs']['effective_config'] = config
        manifest['inputs']['config_sha256'] = sha256(args.config)
        manifest['inputs']['assets'] = {
            'policy': {'path': config['policy_path'], 'sha256': sha256(config['policy_path'])},
            'model': {'path': config['xml_path'], 'sha256': sha256(config['xml_path'])}
        }
        # Includes mesh and included XML identities, not only the scene entry file.
        asset_root = Path(config['xml_path']).parent
        manifest['inputs']['model_files'] = {
            str(p.relative_to(asset_root)).replace('\\', '/'): sha256(p)
            for p in sorted(asset_root.rglob('*')) if p.is_file()
        }
        model = mujoco.MjModel.from_xml_path(config['xml_path'])
        model.opt.timestep = config['simulation_dt']
        limits = validate_model(model, config)
        manifest['inputs']['joint_order'] = JOINTS
        manifest['inputs']['torque_limits_nm'] = limits.tolist()
        manifest['inputs']['observation_contract'] = {
            '0:3': 'angular velocity * ang_vel_scale', '3:6': 'projected gravity, body frame',
            '6:9': 'vx vy yaw_rate * cmd_scale', '9:21': '(q-default) * dof_pos_scale',
            '21:33': 'dq * dof_vel_scale', '33:45': 'previous action',
            '45:47': 'sin cos of 0.8 second phase', 'action': 'target=default+action*action_scale'
        }
        policy = torch.jit.load(config['policy_path'], map_location='cpu').eval()
        data = mujoco.MjData(model)
        reset(model, data, policy, config)
        infer(policy, observation(config, data, np.zeros(12), args.command))
        reset(model, data, policy, config)
        manifest['lifecycle']['reset_count'] = 2
        manifest['inputs']['initial_qpos'] = data.qpos.tolist()
        write_json(run_dir / 'manifest.json', manifest)
        if args.mode == 'run':
            simulate(model, data, policy, config, args, samples, manifest['integrity'], observer)
            if args.motion_mode == 'pose':
                from motion_control import evaluate_quality
                quality = evaluate_quality(samples)
                manifest['motion_quality'] = quality
                if not quality['passed'] or manifest['integrity']['dropped_samples']:
                    raise MotionQualityFailure('motion quality or evidence completeness criteria failed')
        manifest['execution'].update(outcome='succeeded')
        code = 0
        if args.mode == 'run' and args.stop_file and Path(args.stop_file).exists():
            manifest['execution'].update(outcome='cancelled', message='controlled stop and base holding completed')
            code = 130
    except KeyboardInterrupt:
        manifest['execution'].update(outcome='cancelled', error_code='KeyboardInterrupt')
        error_text = traceback.format_exc()
        code = 130
    except TimeoutError:
        manifest['execution'].update(outcome='timed_out', error_code='TimeoutError')
        error_text = traceback.format_exc()
        code = 3
    except Exception as error:
        outcome = 'blocked' if isinstance(error, (ImportError, FileNotFoundError)) else 'failed'
        manifest['execution'].update(outcome=outcome, error_code=type(error).__name__, message=str(error))
        error_text = traceback.format_exc()
        code = 2
    finally:
        if data is not None:
            data.ctrl[:] = 0
            final_step = round(data.time / model.opt.timestep)
            last_sample_step = samples[-1]['step'] if samples else 0
            manifest['integrity']['unlogged_tail_steps'] = max(0, final_step - last_sample_step)
            manifest['lifecycle']['final_step'] = final_step
            manifest['lifecycle']['simulator_warnings'] = [
                {'index': i, 'count': int(w.number), 'last_info': int(w.lastinfo)}
                for i, w in enumerate(data.warning) if w.number
            ]
            manifest['lifecycle']['automatic_reset_suspected'] = any(w.number for w in data.warning)
            # Persist finite terminal state even if interruption prevented the next telemetry record.
            manifest['lifecycle']['final_qpos'] = [float(v) if math.isfinite(v) else None for v in data.qpos]
            manifest['lifecycle']['final_qvel'] = [float(v) if math.isfinite(v) else None for v in data.qvel]
            manifest['lifecycle'].update(cleanup_verified=True, control_zero_verified=bool(np.all(data.ctrl == 0)),
                                         final_sim_time_s=float(data.time),
                                         reason='simulation stepped no further; physical standstill not measured')
        manifest['execution']['exit_code'] = code
        manifest['timing']['ended_at_utc'] = utc_now()
        manifest['metrics'] = summarize(samples)
        if 'motion_quality' in manifest:
            manifest['metrics']['motion_quality'] = manifest['motion_quality']
            manifest['lifecycle']['base_hold_verified'] = manifest['motion_quality']['stop_verified']
        manifest['metrics']['fall_count'] = int(manifest['execution'].get('message') == 'fall_detected')
        manifest['metrics']['physical_attempt_count'] = int(args.mode == 'run' and data is not None)
        manifest['integrity']['not_collected'] = ['contact forces', 'video', 'physical standstill']
        missing = []
        dropped = manifest['integrity']['dropped_samples']
        tail = manifest['integrity'].get('unlogged_tail_steps', 0)
        if tail:
            missing.append('control-interval telemetry tail missing; terminal state retained in lifecycle')
        if dropped:
            missing.append('telemetry buffer capacity exceeded')
        manifest['integrity'].update(state='partial' if dropped or tail else 'complete', missing=missing)
        try:
            telemetry = run_dir / 'telemetry.ndjson'
            with telemetry.open('w', encoding='utf-8') as stream:
                for sample in samples:
                    stream.write(json.dumps(sample, allow_nan=False) + '\n')
            if error_text:
                (run_dir / 'error.txt').write_text(error_text, encoding='utf-8')
            analysis = ('# 运行分析\n\n'
                        f"预期为完成 {args.mode}，实际终态为 {manifest['execution']['outcome']}。\n\n"
                        f"采样数为 {len(samples)}，仿真末时刻见 manifest.json 的 lifecycle。"
                        '命令在区间前应用，遥测记录区间结束状态。\n\n'
                        '事实见 telemetry.ndjson 和 manifest.json，异常堆栈见实际存在的 error.txt。'
                        '当前未推断根因。失败后检查配置/映射/首次异常状态，在新 run ID 下复现，'
                        '使用 parent_run_id 关联。完整接触力、视频和物理停稳为当前缺口。\n')
            (run_dir / 'analysis.md').write_text(analysis, encoding='utf-8')
            for path in sorted(run_dir.iterdir()):
                if path.name in ('telemetry.ndjson', 'analysis.md', 'error.txt'):
                    manifest['artifacts'].append({'path': path.name, 'role': path.stem,
                                                  'sha256': sha256(path), 'locator_kind': 'line'})
        except OSError as error:
            code = 4
            manifest['execution'].update(outcome='failed', exit_code=code, error_code='EvidenceWriteError', message=str(error))
            manifest['integrity'].update(state='partial')
            manifest['integrity']['missing'].append('artifact write failed')
        write_json(run_dir / 'manifest.json', manifest)
    print(json.dumps({'run_dir': str(run_dir), 'outcome': manifest['execution']['outcome'], 'exit_code': code}))
    return code


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument('mode', choices=('check', 'run'))
    result.add_argument('--config', default=str(DEFAULT_CONFIG))
    result.add_argument('--output', default=str(ROOT / 'evidence'))
    result.add_argument('--duration', type=float, default=5.0, help='simulation seconds, maximum 300')
    result.add_argument('--command', nargs=3, type=float, default=[0., 0., 0.], metavar=('VX', 'VY', 'YAW_RATE'))
    result.add_argument('--wall-timeout', type=float, default=60.)
    result.add_argument('--min-height-ratio', type=float, default=0.6)
    result.add_argument('--max-tilt', type=float, default=0.8, help='radians from upright')
    result.add_argument('--max-samples', type=int, default=20000)
    result.add_argument('--parent-run-id')
    result.add_argument('--motion-mode', choices=('pose', 'velocity'), default='pose',
                        help='pose uses simulated state feedback; velocity retains the r3 direct policy command')
    result.add_argument('--stop-at', type=float, help='simulation time to begin a two-second controlled stop')
    result.add_argument('--stop-file', help='internal stop request file; observe physical holding for six more seconds')
    return result


def main(argv=None):
    cli = parser()
    args = cli.parse_args(argv)
    for name in ('duration', 'wall_timeout', 'min_height_ratio', 'max_tilt'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            cli.error(f'{name} must be finite and positive')
    if args.duration > 300 or args.min_height_ratio >= 1 or args.max_tilt > math.pi:
        cli.error('duration <= 300, height ratio < 1, tilt <= pi required')
    if not 1 <= args.max_samples <= 100000:
        cli.error('max_samples must be in [1,100000]')
    if args.stop_at is not None and (not math.isfinite(args.stop_at) or not 0 <= args.stop_at <= args.duration-5):
        cli.error('stop_at must allow at least five seconds before duration ends')
    if args.motion_mode == 'velocity' and (args.stop_at is not None or args.stop_file):
        cli.error('controlled stop requires pose motion mode')
    if any(not math.isfinite(v) or abs(v) > limit for v, limit in zip(args.command, [0.5, 0.3, 0.5])):
        cli.error('command limits are |vx|<=0.5, |vy|<=0.3 m/s, |yaw_rate|<=0.5 rad/s')
    try:
        return execute(args)
    except OSError as error:
        print(f'Evidence output unavailable: {error}', file=sys.stderr)
        return 4


if __name__ == '__main__':
    sys.exit(main())
