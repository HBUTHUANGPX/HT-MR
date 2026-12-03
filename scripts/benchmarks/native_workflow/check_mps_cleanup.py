"""Bounded, real-CUDA MPS failure and parent-only SIGTERM cleanup gates.

Run only while holding the test machine's exclusive hardware lock. No performance
claim is made. The two-frame CPU/GPU comparison is an execution precondition;
full-trajectory equivalence is established by the separate benchmark corpus.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid


def publish(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, indent=2))
    temporary.replace(path)


def load(path):
    return json.loads(path.read_text())


def alive(pid):
    try:
        # Zombie children have stopped executing and will be reaped by their owner.
        state = (Path('/proc') / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()[0]
        return state != 'Z'
    except FileNotFoundError:
        return False


def start_ticks(pid):
    return int((Path('/proc') / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()[19])


def client(config, phase, directory):
    import numpy as np
    from measure_parallel_backends import Driver, benchmark_environment, compare_output, confirm_warm_workers, sha256
    publish(directory / 'client_started.json', {'pid': os.getpid(), 'start_ticks': start_ticks(os.getpid())})
    jobs = load(Path(config['manifest']))['jobs'][:2]
    if len(jobs) != 2 or jobs[0]['id'] == jobs[1]['id']:
        raise ValueError('Need two different existing manifest jobs')
    input_hashes = {item['id']: sha256(item['input_paths']['motion']) for item in jobs}
    if len(set(input_hashes.values())) != 2 or any(input_hashes[item['id']] != item['sha256']['motion'] for item in jobs):
        raise ValueError('Source motions must be distinct and match the frozen manifest')
    drivers, generated = [], []
    token = 'mps_cleanup_' + uuid.uuid4().hex
    evidence = {'client_pid': os.getpid(), 'jobs': [], 'input_hashes': input_hashes}
    try:
        environment = benchmark_environment({'name': 'cleanup', 'backend': 'gpu'})
        for index in range(2):
            drivers.append(Driver(Path(config['binary']), Path(config['root']),
                                  directory / f'driver_{index}.log', 45, environment))
        evidence['driver_pids'] = [driver.process.pid for driver in drivers]

        def exercise(index):
            item, driver = jobs[index], drivers[index]
            basename = f'{token}_{index}.npz'
            paths = {mode: directory / f'{mode}_{index}' / basename for mode in ('cpu', 'gpu', 'bad')}
            reports = {}
            for mode in ('cpu', 'gpu'):
                paths[mode].parent.mkdir()
                argv = ['--config', item['config'], '--slots', item['slots'],
                        '--data', item['input_paths']['motion'], '--max-frames', '2',
                        '--out', str(paths[mode])]
                # Avoid slicing a provenance-bound full-source snapshot. This bounded
                # cleanup gate computes the same two CPU source frames for both paths.
                request = {'backend': mode, 'workers': 1,
                           'jobs': [{'id': item['id'], 'argv': argv}]}
                if mode == 'gpu':
                    request.update(cubin=config['cubin'], batch_size=1, wait_us=0)
                report = driver.submit(request, '__UMR_PARALLEL_DONE__')
                if [entry.get('code') for entry in report.get('jobs', [])] != [0]:
                    raise AssertionError(report)
                reports[mode] = report
                if mode == 'cpu':
                    with np.load(paths['cpu'], allow_pickle=True) as archive:
                        candidate = Path(str(archive['robot_xml'].item()))
                        if candidate.name == basename.removesuffix('.npz') + '.floating_mjcf.xml':
                            generated.append(candidate)
            parity = compare_output(paths['cpu'], paths['gpu'])
            counts = reports['gpu'].get('gpu', {})
            if not parity['exact'] or not all(counts.get(k, 0) > 0 for k in ('requests', 'batches', 'slots')):
                raise AssertionError((parity, counts))
            with np.load(paths['cpu'], allow_pickle=True) as archive:
                arrays = {key: archive[key] for key in archive.files}
            if len(arrays['qpos']) != 2:
                raise AssertionError('Expected exactly two frames')
            # Corrupt only a newly created oracle copy, never a dataset/original golden.
            arrays['qpos'] = arrays['qpos'].copy()
            arrays['qpos'].flat[0] += np.float32(1)
            paths['bad'].parent.mkdir()
            np.savez(paths['bad'], **arrays)
            corrupted = compare_output(paths['bad'], paths['gpu'])
            if corrupted['exact'] or corrupted['fields']['qpos']['exact']:
                raise AssertionError('Intentional qpos mismatch was not detected')
            return {'id': item['id'], 'frames': 2, 'parity': parity, 'gpu': counts,
                    'injected_mismatch': corrupted}

        with ThreadPoolExecutor(max_workers=2) as pool:
            evidence['jobs'] = list(pool.map(exercise, range(2)))
        if any(sha256(item['input_paths']['motion']) != input_hashes[item['id']] for item in jobs):
            raise AssertionError('A source motion changed during the cleanup gate')
        publish(directory / 'client_evidence.json', evidence)
        # Uses the production harness notification and verifies actual MPS membership.
        confirm_warm_workers(1, 'cleanup', drivers, 45)
        if phase == 'failure':
            return 17  # Deliberately reject the corrupted, task-local golden.
        while True:
            time.sleep(.1)  # Parent-only SIGTERM must unwind through benchmark_process.
    finally:
        for driver in drivers:
            driver.close()
        for path in generated:
            path.unlink(missing_ok=True)


def wrapper(config, phase, directory):
    from run_mps_matrix import private_mode, benchmark_process
    metadata = {'phase': phase, 'wrapper_pid': os.getpid()}
    def interrupt(signum, _frame):
        raise SystemExit(128 + signum)
    signal.signal(signal.SIGTERM, interrupt)  # Same contract as run_mps_matrix.main.
    try:
        with private_mode(config['gpu_uuid'], 'on', directory, metadata) as environment:
            publish(directory / 'live_metadata.json', metadata)
            code = benchmark_process(
                [sys.executable, __file__, '--internal-client', phase, '--config', config['config_path'],
                 '--out', str(directory)], environment, config['gpu_uuid'], 'on', directory, metadata)
            metadata['benchmark_code'] = code
            return code
    finally:
        publish(directory / 'metadata.json', metadata)


def check_evidence(phase, code, directory):
    metadata, client_result = load(directory / 'metadata.json'), load(directory / 'client_evidence.json')
    expected = 17 if phase == 'failure' else 128 + signal.SIGTERM
    if code != expected:
        raise AssertionError(f'{phase}: exit {code}, expected {expected}')
    if not metadata.get('cleaned_up') or not metadata.get('server_pids'):
        raise AssertionError(f'{phase}: private MPS cleanup not demonstrated')
    if any(metadata.get('clients_after', {}).values()):
        raise AssertionError('MPS clients survived cleanup')
    if len(metadata.get('warm_clients', [])) != 1:
        raise AssertionError('Missing real MPS warm-client handshake')
    warm = metadata['warm_clients'][0]
    expected_drivers = set(client_result['driver_pids'])
    connected = set().union(*map(set, warm['clients_by_server'].values()))
    if len(expected_drivers) != 2 or not expected_drivers <= connected:
        raise AssertionError('Both drivers were not observed as MPS clients')
    if len(client_result['jobs']) != 2:
        raise AssertionError('Expected two real CUDA jobs')
    for job in client_result['jobs']:
        if (job['frames'] != 2 or not job['parity']['exact'] or len(job['parity']['fields']) != 12
                or not all(job['gpu'].get(k, 0) > 0 for k in ('requests', 'batches', 'slots'))
                or job['injected_mismatch']['exact']):
            raise AssertionError('Missing real work or exact pre-injection parity')
    tracked = [metadata['wrapper_pid'], client_result['client_pid'], *expected_drivers,
               metadata['daemon_pid'], *metadata['server_pids']]
    surviving = [pid for pid in tracked if alive(pid)]
    if surviving:
        raise AssertionError(f'Surviving owned processes: {surviving}')
    if Path(metadata['private_directory']).exists():
        raise AssertionError('Private MPS pipe directory survived successful cleanup')
    return {'accepted': True, 'exit_code': code, 'metadata': metadata,
            'client_evidence': client_result, 'surviving_owned_pids': surviving}


def emergency_cleanup(process, directory):
    """Best-effort owned-process cleanup only; never stop a foreign MPS service."""
    errors = []
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=35)
        except subprocess.TimeoutExpired:
            started = directory / 'client_started.json'
            if started.exists():
                identity = load(started)
                client_pid = identity['pid']
                try:
                    if start_ticks(client_pid) == identity['start_ticks'] and os.getpgid(client_pid) == client_pid:
                        os.killpg(client_pid, signal.SIGKILL)
                except (ProcessLookupError, FileNotFoundError):
                    pass
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
    live = directory / 'live_metadata.json'
    finished = directory / 'metadata.json'
    if live.exists() and not (finished.exists() and load(finished).get('cleaned_up')):
        from run_mps_matrix import control, pids, poll_until
        metadata = load(live)
        private = Path(metadata['private_directory'])
        environment = dict(os.environ, CUDA_MPS_PIPE_DIRECTORY=str(private / 'p'),
                           CUDA_MPS_LOG_DIRECTORY=str(directory / 'mps_logs'))
        try:
            servers = pids(control(environment, 'get_server_list'))
            if any(pids(control(environment, f'get_client_list {server}')) for server in servers):
                raise RuntimeError('Private MPS clients remain; pipe retained for diagnosis')
            control(environment, 'quit')
            poll_until(lambda: not any(alive(pid) for pid in [metadata['daemon_pid'], *servers]),
                       'Owned MPS service did not exit')
        except Exception as error:
            errors.append(repr(error))
    return errors


def run(args):
    from run_mps_matrix import assert_idle
    args.out.mkdir(parents=True, exist_ok=False)
    config = {key: str(getattr(args, key)) for key in ('manifest', 'binary', 'cubin', 'root', 'gpu_uuid')}
    config_path = args.out / 'config.json'
    config['config_path'] = str(config_path)
    publish(config_path, config)
    report = {'scope': 'cleanup correctness only; two distinct two-frame jobs; no timing claim', 'phases': {}}
    publish(args.out / 'report.json', report)
    deadline = time.monotonic() + args.timeout
    for phase in ('failure', 'interrupt'):
        directory = args.out / phase
        directory.mkdir()
        with (directory / 'wrapper.log').open('w') as log:
            process = subprocess.Popen([sys.executable, __file__, '--internal-wrapper', phase,
                                        '--config', str(config_path), '--out', str(directory)],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                sent = False
                while process.poll() is None:
                    if time.monotonic() >= deadline:
                        raise TimeoutError(f'{args.timeout:g}-second execution budget exhausted')
                    if phase == 'interrupt' and not sent and list((directory / 'warm_handshake').glob('*.accepted.json')):
                        process.send_signal(signal.SIGTERM)
                        sent = True
                    time.sleep(.02)
                if phase == 'interrupt' and not sent:
                    raise AssertionError('Wrapper exited before parent-only SIGTERM')
                result = check_evidence(phase, process.returncode, directory)
                assert_idle(config['gpu_uuid'])
            except BaseException as error:
                result = {'accepted': False, 'error': repr(error),
                          'emergency_cleanup_errors': emergency_cleanup(process, directory)}
                report['phases'][phase] = result
                publish(args.out / 'report.json', report)
                raise
            report['phases'][phase] = result
            publish(args.out / 'report.json', report)
    report['accepted'] = True
    publish(args.out / 'report.json', report)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--internal-wrapper', choices=('failure', 'interrupt'))
    parser.add_argument('--internal-client', choices=('failure', 'interrupt'))
    parser.add_argument('--config', type=Path)
    for key in ('manifest', 'binary', 'cubin', 'root'):
        parser.add_argument('--' + key, type=lambda value: Path(value).resolve())
    parser.add_argument('--gpu-uuid')
    parser.add_argument('--out', type=lambda value: Path(value).resolve(), required=True)
    parser.add_argument('--timeout', type=float, default=120)
    args = parser.parse_args()
    def interrupt(signum, _frame):
        raise SystemExit(128 + signum)
    signal.signal(signal.SIGTERM, interrupt)
    for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
        os.environ[key] = '1'
    if args.internal_wrapper or args.internal_client:
        config = load(args.config)
        function, phase = ((wrapper, args.internal_wrapper) if args.internal_wrapper else (client, args.internal_client))
        return function(config, phase, args.out)
    if not all(getattr(args, key) for key in ('manifest', 'binary', 'cubin', 'root', 'gpu_uuid')):
        parser.error('manifest, binary, cubin, root and gpu-uuid are required')
    if args.timeout <= 0:
        parser.error('timeout must be positive')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
