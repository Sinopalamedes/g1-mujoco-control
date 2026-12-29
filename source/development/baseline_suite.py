"""Run the frozen G1 software baseline in supervised, independent processes."""
import argparse
import hashlib
import importlib.metadata
import json
import math
import os
import platform
import signal
import subprocess
import sys
import uuid
from datetime import datetime, timezone
from pathlib import Path

import g1_baseline as runner

PROFILE = Path(__file__).with_name('baseline_profile.json')


def verify_files(profile, root=runner.ROOT):
    for relative, expected in profile['files'].items():
        path = (root / relative).resolve()
        if not path.is_relative_to(root.resolve()) or not path.is_file():
            raise ValueError(f'frozen file missing or outside project: {relative}')
        if runner.sha256(path) != expected:
            raise ValueError(f'frozen file changed: {relative}')


def verify_environment(profile):
    if platform.python_version() != profile['python'] or platform.system() != profile['os']:
        raise ValueError('Python or operating system differs from frozen profile')
    for name, expected in profile['dependencies'].items():
        if importlib.metadata.version(name) != expected:
            raise ValueError(f'dependency differs from frozen profile: {name}')


def physics_hash(path):
    digest = hashlib.sha256()
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            sample = json.loads(line)
            sample.pop('compute_wall_s', None)
            sample.pop('inference_wall_s', None)
            encoded = json.dumps(sample, sort_keys=True, separators=(',', ':'), allow_nan=False)
            digest.update((encoded + '\n').encode('utf-8'))
    return digest.hexdigest()


def verify_artifacts(directory, manifest):
    for artifact in manifest['artifacts']:
        path = (directory / artifact['path']).resolve()
        if not path.is_relative_to(directory.resolve()) or not path.is_file():
            raise ValueError('artifact missing or outside run directory')
        if runner.sha256(path) != artifact['sha256']:
            raise ValueError(f"artifact hash mismatch: {artifact['path']}")


def terminate_owned(process):
    """Terminate only the process tree created by this supervisor."""
    if process.poll() is not None:
        return
    if os.name == 'nt':
        result = subprocess.run(['taskkill', '/PID', str(process.pid), '/T', '/F'],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
        if result.returncode and process.poll() is None:
            raise RuntimeError('unable to terminate owned process tree')
    else:
        os.killpg(process.pid, signal.SIGKILL)
    process.wait(timeout=10)


def launch(command, cwd, timeout, log):
    with log.open('w', encoding='utf-8') as stream:
        process = subprocess.Popen(command, cwd=cwd, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=os.name != 'nt')
        outcome = 'succeeded'
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            outcome = 'timed_out'
            terminate_owned(process)
        except KeyboardInterrupt:
            outcome = 'cancelled'
            terminate_owned(process)
    return {'command': command, 'outcome': outcome, 'exit_code': process.returncode,
            'cleanup_verified': process.poll() is not None, 'log_sha256': runner.sha256(log)}


def cases(profile):
    result = [('check', 'check', [], 'succeeded', 0, None)]
    for group in profile['groups']:
        for repeat in range(profile['repetitions']):
            command_args = ['--command'] + [str(v) for v in group['command']]
            if 'stop_at' in group:
                command_args += ['--stop-at', str(group['stop_at'])]
            result.append((f"{group['name']}-{repeat + 1}", 'run',
                           command_args,
                           'succeeded', 0, group['name']))
    result.extend([
        ('timeout', 'run', ['--wall-timeout', '0.000001'], 'timed_out', 3, None),
        ('protection', 'run', ['--max-tilt', '0.001'], 'failed', 2, None),
        ('missing-config', 'check', ['--config', str(runner.ROOT / 'development/nonexistent-baseline-config.yaml')],
         'blocked', 2, None),
        ('recovery', 'run', [], 'succeeded', 0, 'zero')
    ])
    return result


def verify_run(directory, profile, mode, expected_outcome, expected_code, command):
    manifest = json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))
    execution = manifest['execution']
    if execution['outcome'] != expected_outcome or execution['exit_code'] != expected_code:
        raise ValueError(f'unexpected run result: {execution}')
    if manifest['run_id'] != directory.name:
        raise ValueError('run identity mismatch')
    if manifest['source']['files']['development/g1_baseline.py'] != profile['files']['development/g1_baseline.py']:
        raise ValueError('executed source identity mismatch')
    verify_artifacts(directory, manifest)
    paths = {a['path'] for a in manifest['artifacts']}
    if not {'telemetry.ndjson', 'analysis.md'}.issubset(paths):
        raise ValueError('required artifacts missing')
    if expected_code and 'error.txt' not in paths:
        raise ValueError('failure traceback missing')
    if mode == 'run':
        lifecycle = manifest['lifecycle']
        if not lifecycle['cleanup_verified'] or not lifecycle['control_zero_verified']:
            raise ValueError('simulation control cleanup not verified')
        if lifecycle['simulator_warnings'] or lifecycle['reset_count'] != 2:
            raise ValueError('unexpected simulator warning or reset')
    if expected_outcome == 'succeeded':
        inputs = manifest['inputs']
        if inputs['config_sha256'] != profile['files'][profile['config']]:
            raise ValueError('executed configuration identity mismatch')
        effective = inputs['effective_config']
        for asset in ('policy', 'model'):
            path = Path(inputs['assets'][asset]['path'])
            relative = str(path.relative_to(runner.ROOT)).replace('\\', '/')
            if inputs['assets'][asset]['sha256'] != profile['files'][relative]:
                raise ValueError('executed model or policy identity mismatch')
        if manifest['integrity']['state'] != 'complete' or manifest['integrity']['dropped_samples']:
            raise ValueError('normal-run evidence incomplete')
        requested = inputs['requested']
        if requested['command'] != command:
            raise ValueError('executed velocity command mismatch')
        if mode == 'run':
            expected_steps = math.ceil(profile['duration_s'] / effective['simulation_dt'])
            expected_samples = math.ceil(expected_steps / effective['control_decimation'])
            if manifest['lifecycle']['final_step'] != expected_steps:
                raise ValueError('physical run duration incomplete')
            samples = [json.loads(line) for line in (directory / 'telemetry.ndjson').read_text(encoding='utf-8').splitlines()]
            steps = [min(i * effective['control_decimation'], expected_steps) for i in range(1, expected_samples + 1)]
            if [sample['step'] for sample in samples] != steps:
                raise ValueError('telemetry steps incomplete or unordered')
            if manifest['metrics']['sample_count'] != expected_samples or manifest['metrics']['fall_count']:
                raise ValueError('physical samples missing or fall detected')
            if inputs['requested'].get('motion_mode') == 'pose':
                quality = manifest['metrics'].get('motion_quality', {})
                if not quality.get('passed'):
                    raise ValueError('motion quality criteria failed')
                if inputs['requested'].get('stop_at') is not None and not quality.get('stop_verified'):
                    raise ValueError('physical base holding after stop not verified')
            if not math.isclose(samples[-1]['sim_time_s'], expected_steps * effective['simulation_dt'], abs_tol=1e-8):
                raise ValueError('simulation time mismatch')
        return manifest
    if expected_outcome == 'failed' and execution.get('message') != 'fall_detected':
        raise ValueError('expected protection did not trigger')
    return manifest


def execute(profile_path, output, parent_run_id=None):
    identifier = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex[:8]
    directory = Path(output).resolve() / identifier
    directory.mkdir(parents=True, exist_ok=False)
    report = {'schema_version': 'g1-baseline-suite/v1', 'run_id': identifier,
              'project_id': '04-nav2-mujoco', 'started_at_utc': runner.utc_now(),
              'ended_at_utc': None, 'outcome': 'unknown', 'errors': [], 'cases': [],
              'profile_sha256': None, 'source_sha256': runner.sha256(__file__),
              'parent_run_id': parent_run_id,
              'environment': {'os': platform.platform(), 'python': platform.python_version()},
              'unexecuted_cases': [], 'stop_verified': None}
    report_path = directory / 'report.json'
    runner.write_json(report_path, report)
    code = 1
    try:
        report['profile_sha256'] = runner.sha256(profile_path)
        profile = json.loads(Path(profile_path).read_text(encoding='utf-8'))
        report['profile'] = profile
        report['unexecuted_cases'] = [case[0] for case in cases(profile)]
        runner.write_json(report_path, report)
        verify_files(profile)
        verify_environment(profile)
        test_command = [sys.executable, '-m', 'unittest', 'discover', '-s',
                        str(runner.ROOT / 'development/tests'), '-v']
        report['tests'] = launch(test_command, directory, profile['process_timeout_s'], directory / 'tests.log')
        if report['tests']['outcome'] == 'cancelled':
            raise KeyboardInterrupt()
        if report['tests']['outcome'] != 'succeeded' or report['tests']['exit_code'] != 0:
            raise ValueError('unit tests did not complete successfully')
        hashes = {}
        parent_id = None
        for name, mode, extra, expected, expected_code, group in cases(profile):
            case_dir = directory / name
            case_dir.mkdir()
            command = [sys.executable, str(runner.ROOT / 'development/g1_baseline.py'), mode,
                       '--config', str(runner.ROOT / profile['config']), '--output', str(case_dir / 'runs'),
                       '--duration', str(profile['duration_s']), '--wall-timeout', str(profile['loop_timeout_s']),
                       '--motion-mode', profile.get('motion_mode', 'pose'),
                       '--min-height-ratio', str(profile['min_height_ratio']), '--max-tilt', str(profile['max_tilt']),
                       '--max-samples', str(profile['max_samples'])] + extra
            if name == 'recovery' and parent_id:
                command += ['--parent-run-id', parent_id]
            result = {'name': name, 'expected_outcome': expected, 'passed': False}
            report['cases'].append(result)
            report['unexecuted_cases'].remove(name)
            runner.write_json(report_path, report)
            result['supervisor'] = launch(command, case_dir, profile['process_timeout_s'], case_dir / 'console.log')
            if result['supervisor']['outcome'] == 'cancelled':
                raise KeyboardInterrupt()
            if result['supervisor']['outcome'] != 'succeeded' or result['supervisor']['exit_code'] != expected_code:
                raise ValueError(f'{name}: process did not return expected exit status')
            runs = list((case_dir / 'runs').glob('*/manifest.json'))
            if len(runs) != 1:
                raise ValueError(f'{name}: expected one child manifest')
            expected_command = next((g['command'] for g in profile['groups'] if g['name'] == group), [0., 0., 0.])
            manifest = verify_run(runs[0].parent, profile, mode, expected, expected_code, expected_command)
            result['manifest'] = str(runs[0].relative_to(directory)).replace('\\', '/')
            result['manifest_sha256'] = runner.sha256(runs[0])
            result['metrics'] = manifest['metrics']
            if name == 'missing-config':
                parent_id = manifest['run_id']
            if group:
                physical = physics_hash(runs[0].parent / 'telemetry.ndjson')
                if group in hashes and hashes[group] != physical:
                    raise ValueError(f'{name}: physical replay differs from first {group} run')
                hashes[group] = physical
                result['physics_sha256'] = physical
            result['passed'] = True
            runner.write_json(report_path, report)
            print(f'{name}: passed', flush=True)
        verify_files(profile)
        verify_environment(profile)
        if runner.sha256(profile_path) != report['profile_sha256']:
            raise ValueError('baseline profile changed during execution')
        report['physics_sha256'] = hashes
        report['outcome'] = 'succeeded'
        code = 0
    except KeyboardInterrupt:
        report['outcome'] = 'cancelled'
        report['errors'].append('suite interrupted by user')
        code = 130
    except Exception as error:
        report['outcome'] = 'failed'
        report['errors'].append(f'{type(error).__name__}: {error}')
    finally:
        report['ended_at_utc'] = runner.utc_now()
        report['exit_code'] = code
        runner.write_json(report_path, report)
    print(json.dumps({'report': str(report_path), 'outcome': report['outcome'], 'exit_code': code}))
    return code


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, default=PROFILE)
    parser.add_argument('--output', type=Path, default=runner.ROOT / 'evidence/baseline')
    parser.add_argument('--parent-run-id', help='link this suite to a previous suite run')
    args = parser.parse_args()
    try:
        return execute(args.profile, args.output, args.parent_run_id)
    except OSError as error:
        print(f'Baseline evidence unavailable: {error}', file=sys.stderr)
        return 4


if __name__ == '__main__':
    sys.exit(main())
