"""Offline bounded GPU validation, queued behind the exclusive benchmark lock."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time


def publish(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, indent=2) + '\n')
    temporary.replace(path)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(config, output):
    output.mkdir(parents=True, exist_ok=True)
    state_path = output / 'progress.json'
    # A separate nonblocking lock prevents duplicate waiting runners.
    with (output / 'runner.lock').open('a') as own_lock:
        fcntl.flock(own_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if state_path.exists():
            raise RuntimeError('Existing run evidence retained; choose a new output directory')
        state = {'pid': os.getpid(), 'status': 'waiting_for_formal_matrix',
                 'started_unix': time.time(), 'stages': [],
                 'scope': 'bounded full-trajectory correctness; no paired speed claim'}
        publish(state_path, state)
        with Path(config['machine_lock']).open('a') as lock:
            # No CUDA, hardware observer, build, or artifact copying before this lock.
            fcntl.flock(lock, fcntl.LOCK_EX)
            predecessor = json.loads(Path(config['matrix_progress']).read_text())
            state['predecessor_status'] = predecessor.get('status')
            if predecessor.get('status') != 'complete':
                state.update(status='predecessor_not_complete', finished_unix=time.time())
                publish(state_path, state)
                return 2
            state.update(status='running', acquired_unix=time.time())
            publish(state_path, state)
            os.sched_setaffinity(0, set(config['cpu_affinity']))
            environment = dict(os.environ)
            for key in tuple(environment):
                if key.startswith(('UMR_GPU_REFINE', 'UMR_GPU_QDLDL', 'UMR_MOCK_CORRUPT')) or key in ('LD_PRELOAD', 'CUDA_MPS_PIPE_DIRECTORY', 'CUDA_MPS_LOG_DIRECTORY'):
                    environment.pop(key)
            for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
                environment[key] = '1'
            environment['CUDA_VISIBLE_DEVICES'] = config['gpu_uuid']
            files = [config['native_binary'], config['harness'], config['manifest']]
            for variant in config['variants']:
                files += [variant['runtime'], variant['cubin'], variant['probe'], variant['full_script']]
                if variant.get('smoke_script'):
                    files += [variant['smoke_script'], variant['artifact_hashes'],
                              str(Path(variant['artifact_directory']) / 'artifacts/synthetic'),
                              str(Path(variant['artifact_directory']) / 'stage/target/release/umr-clarabel-runtime')]
            state['hashes_before'] = {path: digest(path) for path in sorted(set(files))}
            frozen_binary = output / 'frozen_fused_driver'
            shutil.copy2(config['native_binary'], frozen_binary)
            state['frozen_driver_sha256'] = digest(frozen_binary)
            publish(state_path, state)

            def stage(name, command, timeout):
                item = {'name': name, 'argv': command, 'timeout_seconds': timeout,
                        'started_unix': time.time()}
                state['stages'].append(item)
                publish(state_path, state)
                with (output / (name + '.log')).open('w') as log:
                    child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                             env=environment, start_new_session=True)
                    item['pid'] = child.pid
                    publish(state_path, state)
                    try:
                        item['exit_code'] = child.wait(timeout=timeout)
                    except subprocess.TimeoutExpired:
                        item['timed_out'] = True
                        try:
                            os.killpg(child.pid, signal.SIGTERM)
                        except ProcessLookupError:
                            pass
                        try:
                            child.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(child.pid, signal.SIGKILL)
                            child.wait()
                        item['exit_code'] = child.returncode
                    finally:
                        # Clean any descendants even if the wrapper exited unexpectedly.
                        try:
                            os.killpg(child.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                item['finished_unix'] = time.time()
                item['accepted'] = item['exit_code'] == 0 and not item.get('timed_out')
                publish(state_path, state)
                return item['accepted']

            for variant in config['variants']:
                name = variant['name']
                if variant.get('smoke_script'):
                    command = [config['python'], variant['smoke_script'], 'smoke', '--version', variant['version'],
                               '--native-source', config['native_source'], '--out', variant['artifact_directory'],
                               '--python', config['python'], '--oracle-script', config['oracle_script']]
                    if not stage(name + '_mixed_gate', command, 120):
                        continue
                destination = output / (name + '_full8')
                command = [config['python'], variant['full_script'], '--harness', config['harness'],
                           '--binary', str(frozen_binary), '--root', config['root'], '--manifest', config['manifest'],
                           '--runtime', variant['runtime'], '--cubin', variant['cubin'], '--out', str(destination),
                           '--workers', '8', '--jobs', 'all', '--case-name', name, '--timeout', '600']
                # 600 is the driver's compute budget; outer grace permits atomic report/cleanup.
                accepted = stage(name + '_full8', command, 615)
                report_path = destination / 'report.json'
                if not report_path.exists():
                    destination.mkdir(parents=True, exist_ok=True)
                    publish(destination / 'runner_failure.json', {'accepted': False,
                            'reason': 'Full trajectory wrapper did not publish a report',
                            'stage': state['stages'][-1]})
                if accepted:
                    report = json.loads(report_path.read_text())
                    item = state['stages'][-1]
                    item['accepted'] = bool(report.get('artifacts_unchanged') and
                        report.get('frames') == config['expected_frames'] and
                        report.get('result', {}).get('exact') and
                        report.get('result', {}).get('gpu_execution_verified'))
                    publish(state_path, state)
            state['hashes_after'] = {path: digest(path) for path in state['hashes_before']}
            state['artifacts_unchanged'] = state['hashes_before'] == state['hashes_after']
            state['status'] = 'complete'
            state['all_accepted'] = state['artifacts_unchanged'] and all(x['accepted'] for x in state['stages'])
            state['finished_unix'] = time.time()
            publish(state_path, state)
            return 0 if state['all_accepted'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    try:
        raise SystemExit(run(json.loads(args.config.read_text()), args.out))
    except Exception as error:
        args.out.mkdir(parents=True, exist_ok=True)
        publish(args.out / 'runner_exception.json', {'error': repr(error), 'pid': os.getpid(), 'time': time.time()})
        progress = args.out / 'progress.json'
        if progress.exists():
            state = json.loads(progress.read_text())
            if state.get('pid') == os.getpid():
                state.update(status='failed', error=repr(error), finished_unix=time.time())
                publish(progress, state)
        raise
