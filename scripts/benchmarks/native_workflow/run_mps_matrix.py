"""Compare CUDA MPS on/off with matched native normal-kernel process workloads."""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import signal
import shutil
import statistics
import subprocess
import sys
import tempfile
import threading
import time

from measure_parallel_backends import publish_json, sha256


CONTROL = 'nvidia-cuda-mps-control'


def command(argv, environment=None, input_text=None):
    result = subprocess.run(argv, env=environment, input=input_text, capture_output=True,
                            text=True, timeout=20, check=True)
    return result.stdout.strip()


def control(environment, request):
    return command([CONTROL], environment, request + '\n')


def pids(output):
    if output and any(not line.strip().isdigit() for line in output.splitlines()):
        raise RuntimeError(f'Unexpected MPS PID response {output!r}')
    return [int(line) for line in output.splitlines()]


def poll_until(condition, description, seconds=15):
    deadline = time.monotonic() + seconds
    while not condition():
        if time.monotonic() >= deadline:
            raise TimeoutError(description)
        time.sleep(0.1)


def assert_idle(gpu):
    active = command(['nvidia-smi', '-i', gpu, '--query-compute-apps=pid,process_name',
                      '--format=csv,noheader'])
    if active:
        raise RuntimeError(f'GPU {gpu} has active CUDA processes: {active}')
    result = subprocess.run(['pgrep', '-af', r'^([^ ]*/)?nvidia-cuda-mps-(control|server)( |$)'],
                            text=True, capture_output=True, timeout=5, check=False)
    if result.returncode not in (0, 1):
        raise RuntimeError(f'MPS process check failed: {result.stderr}')
    if result.stdout.strip():
        raise RuntimeError(f'An MPS service is already active: {result.stdout.strip()}')


@contextmanager
def private_mode(gpu, mode, output, metadata):
    assert_idle(gpu)
    # Use a short local socket path and retain daemon logs with the report.
    private = Path(tempfile.mkdtemp(prefix='umr-mps-'))
    metadata['private_directory'] = str(private)
    try:
        pipe = private / 'p'
        pipe.mkdir(mode=0o700)
        logs = output / 'mps_logs'
        logs.mkdir(mode=0o700)
        environment = dict(os.environ, CUDA_VISIBLE_DEVICES=gpu, CUDA_MPS_PIPE_DIRECTORY=str(pipe),
                           CUDA_MPS_LOG_DIRECTORY=str(logs))
        for key in ('CUDA_MPS_ACTIVE_THREAD_PERCENTAGE', 'CUDA_MPS_PINNED_DEVICE_MEM_LIMIT',
                    'CUDA_MPS_ENABLE_PER_CTX_DEVICE_MULTIPROCESSOR_PARTITIONING',
                    'CUDA_MPS_CLIENT_PRIORITY'):
            environment.pop(key, None)
        if mode == 'off':
            yield environment
            assert_idle(gpu)
            return
        pid_path = pipe / 'nvidia-cuda-mps-control.pid'
        command([CONTROL, '-d'], environment)
        try:
            def daemon_ready():
                if not pid_path.exists():
                    return False
                try:
                    control(environment, 'get_server_list')
                except subprocess.SubprocessError:
                    return False
                return True

            poll_until(daemon_ready, 'Private MPS daemon did not become ready')
            metadata['daemon_pid'] = int(pid_path.read_text().strip())
            yield environment
        finally:
            if 'daemon_pid' not in metadata:
                if not pid_path.exists():
                    raise RuntimeError(f'Private MPS daemon PID is missing; pipe retained at {pipe}')
                metadata['daemon_pid'] = int(pid_path.read_text().strip())
            servers = pids(control(environment, 'get_server_list'))
            metadata['server_pids'] = servers

            def clients_exited():
                clients = {server: pids(control(environment, f'get_client_list {server}'))
                           for server in servers}
                metadata['clients_after'] = clients
                return not any(clients.values())

            poll_until(clients_exited, f'MPS clients are still attached; private pipe retained at {pipe}')
            control(environment, 'quit')
            tracked = [*servers, metadata.get('daemon_pid')]
            poll_until(lambda: not any(Path(f'/proc/{pid}').exists() for pid in tracked if pid),
                       f'Private MPS processes did not exit {tracked}')
            metadata['cleaned_up'] = True
        assert_idle(gpu)
        if not metadata['server_pids'] and metadata.get('benchmark_code') == 0:
            raise RuntimeError('MPS-on trial completed without an observed server')
    finally:
        if mode == 'off' or metadata.get('cleaned_up'):
            shutil.rmtree(private)


def verify_warm_workers(environment, gpu, mode, marker):
    expected = set(marker['driver_pids'])
    if not expected or any(not isinstance(pid, int) or not Path(f'/proc/{pid}').exists()
                           for pid in expected):
        raise RuntimeError(f'Warm-worker marker lists invalid PIDs: {marker}')
    evidence = {}
    if mode == 'on':
        servers = pids(control(environment, 'get_server_list'))
        evidence['clients_by_server'] = {server: pids(control(environment, f'get_client_list {server}'))
                                         for server in servers}
        active = set().union(*evidence['clients_by_server'].values())
    else:
        active = set(pids(command(['nvidia-smi', '-i', gpu, '--query-compute-apps=pid',
                                   '--format=csv,noheader'])))
        evidence['direct_cuda_pids'] = sorted(active)
    absent = expected - active
    if absent:
        raise RuntimeError(f'MPS {mode}: warm workers missing from CUDA process roster: {sorted(absent)}')
    return {**marker, **evidence}


def benchmark_process(argv, environment, gpu, mode, directory, metadata):
    handshake = directory / 'warm_handshake'
    handshake.mkdir(mode=0o700)
    checked = metadata['warm_clients'] = []
    errors = []
    read_fd, write_fd = os.pipe()
    environment = dict(environment, UMR_BENCH_WARM_READY_DIR=str(handshake),
                       UMR_BENCH_WARM_NOTIFY_FD=str(write_fd))
    with os.fdopen(read_fd, 'r') as messages, os.fdopen(write_fd, 'w') as notify:
        with subprocess.Popen(argv, env=environment, start_new_session=True, pass_fds=(write_fd,)) as process:
            notify.close()

            def observe():
                try:
                    for line in messages:
                        name = line.strip()
                        if not re.fullmatch(r'[0-9]+-[A-Za-z0-9_-]+\.ready\.json', name):
                            raise ValueError(f'Invalid warm-worker notification {name!r}')
                        ready = handshake / name
                        marker = json.loads(ready.read_text())
                        verified = verify_warm_workers(environment, gpu, mode, marker)
                        checked.append(verified)
                        accepted = ready.with_name(ready.name.replace('.ready.', '.accepted.'))
                        publish_json(accepted, verified)
                except Exception as error:
                    errors.append(error)
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGINT)

            monitor = threading.Thread(target=observe, daemon=True)
            monitor.start()
            try:
                code = process.wait()
            except BaseException:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                raise
            finally:
                monitor.join()
            if errors:
                raise errors[0]
            return code


def valid_trial(trial, count):
    jobs = trial['raw']['jobs']
    if not trial['exact'] or not trial['timing_valid'] or len(jobs) < count:
        return False
    for job in jobs:
        gpu = job.get('gpu', {})
        if not gpu.get('requests') or gpu['requests'] != gpu.get('batches'):
            return False
        if gpu.get('lifetime_max_requests_per_batch') != 1:
            return False
    return True


def paired_results(report, output, clients):
    for count in clients:
        name = f'normal_process_{count}'
        pairs = []
        for cycle in report['cycles']:
            if set(cycle['runs']) != {'off', 'on'}:
                continue
            matched = {}
            for mode, entry in cycle['runs'].items():
                if entry.get('benchmark_code') != 0 or (mode == 'on' and not entry.get('cleaned_up')):
                    continue
                payload = json.loads((output / entry['directory'] / 'run' / 'report.json').read_text())
                if payload['hashes']['unchanged']:
                    matched[mode] = next(row for row in payload['raw_trials'] if row['backend'] == name)
            if len(matched) == 2 and all(valid_trial(run, count) for run in matched.values()):
                pairs.append({
                    'round': cycle['round'],
                    'pure_off_over_on': matched['off']['raw']['pure_batch_seconds'] / matched['on']['raw']['pure_batch_seconds'],
                    'export_off_over_on': matched['off']['raw']['wall_seconds'] / matched['on']['raw']['wall_seconds'],
                })
        stats = {'pairs': pairs}
        if pairs:
            stats.update({f'median_{key}': statistics.median(pair[key] for pair in pairs)
                          for key in ('pure_off_over_on', 'export_off_over_on')})
        report['paired'][name] = stats


def run(args):
    args.out.mkdir(parents=True, exist_ok=False)
    runner = Path(__file__).with_name('measure_parallel_backends.py')
    cases = [{'name': f'normal_process_{size}', 'backend': 'gpu', 'workers': size,
              'executor': 'process', 'batch_size': 1, 'wait_us': 0, 'cubin': str(args.cubin)}
             for size in args.clients]
    report = {'cycles': [], 'paired': {}, 'cases': cases, 'gpu_uuid': args.gpu_uuid,
              'manifest_sha256': sha256(args.manifest), 'binary_sha256': sha256(args.binary),
              'cubin_sha256': sha256(args.cubin)}
    output = args.out
    for index in range(args.rounds):
        offset = index % len(cases)
        cycle = {'round': index + 1, 'runs': {}}
        report['cycles'].append(cycle)
        case_path = output / f'cases-{index + 1}.json'
        publish_json(case_path, cases[offset:] + cases[:offset])
        for mode in (('off', 'on') if index % 2 == 0 else ('on', 'off')):
            if (sha256(args.manifest) != report['manifest_sha256']
                    or sha256(args.binary) != report['binary_sha256']
                    or sha256(args.cubin) != report['cubin_sha256']):
                raise RuntimeError('A frozen benchmark input changed between MPS modes')
            directory = output / f'round-{index + 1}-{mode}'
            directory.mkdir()
            metadata = {'directory': directory.name}
            cycle['runs'][mode] = metadata
            argv = [sys.executable, runner, '--manifest', args.manifest, '--binary', args.binary,
                    '--root', args.root, '--cases', case_path, '--out', directory / 'run',
                    '--rounds', '1', '--timeout', str(args.timeout), '--stop-on-failure']
            try:
                with private_mode(args.gpu_uuid, mode, directory, metadata) as environment:
                    metadata['benchmark_code'] = benchmark_process(
                        argv, environment, args.gpu_uuid, mode, directory, metadata)
                    if metadata['benchmark_code'] == 0 and len(metadata['warm_clients']) != len(cases):
                        raise RuntimeError(f'MPS {mode} did not verify all warm worker sets')
            finally:
                publish_json(output / 'report.json', report)
        paired_results(report, output, args.clients)
        publish_json(output / 'report.json', report)
    return all(len(stats['pairs']) == args.rounds for stats in report['paired'].values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('manifest', 'binary', 'cubin', 'root', 'out'):
        parser.add_argument(f'--{option}', required=True, type=lambda value: Path(value).resolve())
    parser.add_argument('--gpu-uuid', required=True)
    parser.add_argument('--clients', type=int, nargs='+', default=(2, 4, 8))
    parser.add_argument('--rounds', type=int, default=5)
    parser.add_argument('--timeout', type=float, default=600)
    args = parser.parse_args()
    if not re.fullmatch(r'GPU-[0-9a-fA-F-]+', args.gpu_uuid):
        parser.error('Use a GPU UUID from nvidia-smi -L')
    if not 1 <= args.rounds or not 0 < args.timeout or set(args.clients) - {1, 2, 4, 8}:
        parser.error('Specify positive rounds and timeout, and supported clients 1, 2, 4 or 8')
    if len(set(args.clients)) != len(args.clients):
        parser.error('Client counts must be distinct')

    def interrupt(signum, _frame):
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, interrupt)
    if not run(args):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
