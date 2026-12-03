"""Offline benchmark and strict parity validation for native parallel retargeting."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import queue
import re
import statistics
import subprocess
import threading
import time

import numpy as np


THREAD_LIMITS = (
    'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
    'NUMEXPR_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS', 'BLIS_NUM_THREADS',
)


def single_thread_environment():
    environment = dict(os.environ, **dict.fromkeys(THREAD_LIMITS, '1'))
    for key in ('UMR_BATCH_PROFILE', 'UMR_DEEP_PROFILE', 'HUMANOID_BATCH_PROGRESS'):
        environment.pop(key, None)
    return environment


def sha256(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def artifact_hash(path):
    path = Path(path)
    if path.is_file():
        return sha256(path)
    digest = hashlib.sha256()
    for member in sorted(path.rglob('*')):
        if member.is_file():
            digest.update(str(member.relative_to(path)).encode() + b'\0')
            digest.update(bytes.fromhex(sha256(member)))
    return digest.hexdigest()


def validate_assets(manifest):
    verified = {}
    for name, asset in manifest.get('assets', {}).items():
        path = Path(asset['path'])
        if not path.exists():
            raise FileNotFoundError(path)
        actual = artifact_hash(path)
        if actual != asset['sha256']:
            raise ValueError(f'{name}: asset hash differs from manifest')
        verified[name] = {'path': str(path), 'sha256': actual}
    return verified


def publish_json(path, value):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + '.partial')
    temporary.write_text(json.dumps(value, indent=2) + '\n')
    temporary.replace(path)


def motion_fingerprint(path):
    digest = hashlib.sha256()
    with np.load(path, allow_pickle=False) as motion:
        for key in ('poses', 'trans'):
            array = motion[key]
            digest.update(str(array.shape).encode())
            digest.update(array.dtype.str.encode())
            digest.update(array.tobytes())
    return digest.hexdigest()


def validate_jobs(manifest, minimum):
    jobs = manifest['jobs']
    identifiers = [job['id'] for job in jobs]
    if any(not re.fullmatch(r'[A-Za-z0-9_-]+', identifier) for identifier in identifiers):
        raise ValueError('Job IDs must be nonempty path-safe identifiers')
    if len(set(identifiers)) != len(identifiers):
        raise ValueError('Job IDs collide')
    if len(jobs) < minimum:
        raise ValueError(f'Expected at least {minimum} full trajectories, found {len(jobs)}')
    seen = {}
    file_hashes = {}
    verified = []
    for job in jobs:
        identifier = job['id']
        paths = {**job['input_paths'], **{key: job[key] for key in ('config', 'slots', 'golden')}}
        if 'source_feature_cache' in job:
            paths['source_feature_cache'] = job['source_feature_cache']
        for name, path in paths.items():
            if path not in file_hashes:
                if not Path(path).exists():
                    raise FileNotFoundError(path)
                file_hashes[path] = artifact_hash(path)
            if file_hashes[path] != job['sha256'][name]:
                raise ValueError(f'{identifier}: {name} hash differs from manifest')
        for key, digest in (('bvh', job['sha256']['bvh']),
                            ('motion', motion_fingerprint(paths['motion']))):
            previous = seen.setdefault((key, digest), identifier)
            if previous != identifier:
                raise ValueError(f'Duplicate {key} content in {previous} and {identifier}')
        with np.load(paths['golden'], allow_pickle=True) as golden:
            if job['frames'] != len(golden['qpos']) or len(golden.files) != 12:
                raise ValueError(f'{identifier}: invalid golden frame count or schema')
            xml_name = Path(str(golden['robot_xml'].item())).name
            suffix = '.floating_mjcf.xml'
            if not xml_name.endswith(suffix):
                raise ValueError(f'{identifier}: cannot derive exact robot_xml output basename')
            basename = xml_name.removesuffix(suffix) + '.npz'
        config = json.loads(Path(paths['config']).read_text())
        motion = config['motion']
        if (Path(motion['data']).resolve() != Path(paths['motion']).resolve()
                or any(motion.get(key, value) != value for key, value in
                       {'start': 0, 'end': -1, 'stride': 1, 'max_frames': 0}.items())):
            raise ValueError(f'{identifier}: config must use the whole manifested motion')
        verified.append({**job, 'output_basename': basename})
    if len({job['output_basename'] for job in verified}) != len(verified):
        raise ValueError('Output basenames collide in the shared generated robot XML directory')
    return verified


def compare_output(reference, output):
    with np.load(reference, allow_pickle=True) as expected, np.load(output, allow_pickle=True) as actual:
        fields = {}
        for name in sorted(set(expected.files) | set(actual.files)):
            if name not in expected or name not in actual:
                fields[name] = {'exact': False, 'missing': name not in actual}
                continue
            left, right = expected[name], actual[name]
            same_schema = left.shape == right.shape and left.dtype == right.dtype
            field = {'exact': False, 'dtype': str(left.dtype), 'shape': list(left.shape)}
            if same_schema and left.dtype.hasobject:
                field['exact'] = bool(np.array_equal(left, right))
            elif same_schema:
                left_bytes, right_bytes = left.tobytes(), right.tobytes()
                field['exact'] = left_bytes == right_bytes
                if not field['exact']:
                    differences = np.frombuffer(left_bytes, np.uint8) != np.frombuffer(right_bytes, np.uint8)
                    field['different_elements'] = int(differences.reshape(-1, left.itemsize).any(1).sum())
                    if left.dtype.kind in 'fiu':
                        delta = np.abs(left.astype(np.float64) - right.astype(np.float64))
                        if np.all(np.isfinite(delta)):
                            field['max_abs'] = float(delta.max(initial=0))
            fields[name] = field
        return {'exact': all(field['exact'] for field in fields.values()), 'fields': fields,
                'output_sha256': sha256(output)}


def capture_command(argv, environment=None):
    try:
        completed = subprocess.run(argv, env=environment, text=True, capture_output=True, timeout=20, check=False)
        return {'code': completed.returncode, 'stdout': completed.stdout, 'stderr': completed.stderr}
    except (OSError, subprocess.TimeoutExpired) as err:
        return {'error': str(err)}


def preload_paths(environment):
    return [Path(path) for path in re.split(r'[ :]+', environment.get('LD_PRELOAD', '')) if path]


def benchmark_environment(case):
    overrides = case.get('environment', {})
    allowed = {'LD_PRELOAD', 'LD_LIBRARY_PATH', 'UMR_GPU_REFINE_MODE',
               'UMR_GPU_REFINE_CUBIN', 'UMR_GPU_REFINE_BATCH'}
    if not isinstance(overrides, dict) or any(key not in allowed or not isinstance(value, str)
                                              for key, value in overrides.items()):
        raise ValueError(f'{case["name"]}: unsupported driver environment overrides')
    environment = single_thread_environment()
    for key in tuple(environment):
        if key == 'LD_PRELOAD' or key.startswith(('UMR_GPU_REFINE_', 'UMR_GPU_QDLDL_')):
            environment.pop(key)
    if case.get('backend') != 'fused-v4' and overrides:
        raise ValueError(f'{case["name"]}: environment overrides require explicit fused-v4 backend')
    environment.update(overrides)
    for path in preload_paths(environment):
        if not path.is_absolute() or not path.is_file():
            raise ValueError(f'{case["name"]}: LD_PRELOAD requires an existing absolute path')
    if case.get('backend') == 'fused-v4':
        if (not preload_paths(environment) or environment.get('UMR_GPU_REFINE_MODE') != 'replace'
                or environment.get('UMR_GPU_REFINE_CUBIN') != case.get('cubin')
                or environment.get('UMR_GPU_REFINE_BATCH') != str(case.get('batch_size'))):
            raise ValueError(f'{case["name"]}: fused-v4 CUBIN, replace mode and batch settings must match')
    return environment


def runtime_hashes(binary, environment=None):
    libraries = capture_command(['ldd', str(binary)], environment)
    if environment is not None and libraries.get('code') != 0:
        raise RuntimeError(f'Could not resolve actual runtime dependencies for {binary}: {libraries}')
    paths = {Path(line.split('=>', 1)[-1].strip().split()[0]) for line in
             libraries.get('stdout', '').splitlines() if line.strip()}
    preloads = preload_paths(environment or {})
    paths.update(preloads)
    return {'binary': sha256(binary), 'ldd': libraries,
            'libraries': {str(path): sha256(path) for path in sorted(paths) if path.is_absolute() and path.is_file()},
            'preloads': {str(path): sha256(path) for path in preloads}}


class Driver:
    def __init__(self, binary, root, log_path, timeout, environment=None):
        if environment is None:
            environment = benchmark_environment({'name': 'default', 'backend': 'cpu'})
        self.log = log_path.open('w')
        self.errors = log_path.with_suffix('.stderr.log').open('w')
        self.timeout = timeout
        self.messages = queue.Queue()
        started = time.perf_counter()
        self.process = subprocess.Popen(
            [binary, root], cwd=root, env=environment, text=True, bufsize=1,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.errors,
        )
        self.reader = threading.Thread(target=self.read_messages, daemon=True)
        self.reader.start()
        try:
            self.receive(('__UMR_PARALLEL_READY__', '__UMR_BENCH_READY__'))
            self.preloads = [str(path.resolve()) for path in preload_paths(environment)]
            if self.preloads:
                maps = Path(f'/proc/{self.process.pid}/maps').read_text()
                loaded = {line.split(maxsplit=5)[-1] for line in maps.splitlines() if '/' in line}
                absent = set(self.preloads) - loaded
                if absent:
                    raise RuntimeError(f'Expected preloads are missing in live driver: {sorted(absent)}')
        except Exception:
            self.close()
            raise
        self.ready_seconds = time.perf_counter() - started

    def read_messages(self):
        for line in self.process.stdout:
            self.log.write(line)
            if line.startswith('__UMR_'):
                self.log.flush()
                self.messages.put(line)
        self.messages.put(None)

    def receive(self, prefixes):
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            try:
                line = self.messages.get(timeout=max(deadline - time.monotonic(), 0))
            except queue.Empty:
                break
            if line is None:
                raise RuntimeError(f'Driver terminated before {prefixes}; see {self.log.name}')
            for prefix in prefixes:
                if line.startswith(prefix):
                    return prefix, line.removeprefix(prefix)
        raise TimeoutError(f'Driver timed out waiting for {prefixes}; see {self.log.name}')

    def submit(self, request, prefix):
        start = time.perf_counter()
        self.process.stdin.write(json.dumps(request) + '\n')
        self.process.stdin.flush()
        markers = (prefix, '__UMR_PURE__') if prefix == '__UMR_BENCH_DONE__' else (prefix,)
        marker, payload = self.receive(markers)
        if marker == '__UMR_PURE__':
            pure = float(payload)
            _, payload = self.receive((prefix,))
            parsed = {**json.loads(payload), 'pure_seconds': pure}
        else:
            parsed = json.loads(payload)
        parsed['request_wall_seconds'] = time.perf_counter() - start
        return parsed

    def close(self):
        try:
            self.process.stdin.close()
        except BrokenPipeError:
            pass
        try:
            self.process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.reader.join()
        self.log.close()
        self.errors.close()


def wait_for_markers(markers, futures, timeout, fail_early=False):
    deadline = time.monotonic() + timeout
    while not all(marker.is_file() for marker in markers):
        if (all(future.done() for future in futures) or time.monotonic() >= deadline
                or (fail_early and any(future.done() and not marker.is_file()
                                       for future, marker in zip(futures, markers)))):
            return False
        time.sleep(0.002)
    return True


def run_processes(drivers, requests, options, synchronization):
    synchronization.mkdir()
    timeout = drivers[0].timeout
    started = time.perf_counter()
    pure = 0.0
    results = []
    wave_results = []
    with ThreadPoolExecutor(max_workers=len(drivers)) as pool:
        for first in range(0, len(requests), len(drivers)):
            wave = requests[first:first + len(drivers)]
            go = synchronization / f'{first}.go'
            release = synchronization / f'{first}.release'
            ready = [synchronization / f'{job["id"]}.ready' for job in wave]
            end = [synchronization / f'{job["id"]}.end' for job in wave]

            def run_job(driver, request, ready_path, end_path):
                barrier = {'ready_path': str(ready_path), 'go_path': str(go),
                           'end_path': str(end_path), 'release_path': str(release), 'barrier_timeout_ms': min(300000, max(1, int(timeout * 1000)))}
                sent = {**request, **barrier}
                try:
                    response = driver.submit({**options, 'workers': 1, 'jobs': [sent]},
                                             '__UMR_PARALLEL_DONE__')
                    result = (response.get('jobs') or [{}])[0]
                    result = {'id': request['id'], 'code': 1, **result}
                    if 'error' in response:
                        result['error'] = response['error']
                    for field in ('gpu', 'qp_gpu', 'fused_v4', 'backend_initialization_seconds'):
                        if field in response:
                            result[field] = response[field]
                except (OSError, ValueError, RuntimeError, TimeoutError) as err:
                    result = {'id': request['id'], 'code': 1, 'error': str(err)}
                result['completion_seconds'] = time.perf_counter() - started
                return result

            futures = [pool.submit(run_job, driver, job, r, e)
                       for driver, job, r, e in zip(drivers, wave, ready, end)]
            try:
                all_ready = wait_for_markers(ready, futures, timeout, fail_early=True)
                start_compute = time.perf_counter()
                go.touch(exist_ok=False)
                all_ended = all_ready and wait_for_markers(end, futures, timeout, fail_early=True)
                wave_seconds = time.perf_counter() - start_compute if all_ended else None
            finally:
                go.touch()
                release.touch()
            if wave_seconds is not None:
                pure += wave_seconds
            results.extend(future.result() for future in futures)
            wave_results.append({'jobs': [job['id'] for job in wave], 'all_ready': all_ready,
                                 'all_ended': all_ended, 'pure_seconds': wave_seconds})
    return {'jobs': results, 'wall_seconds': time.perf_counter() - started,
            'pure_batch_seconds': pure if all(wave['all_ended'] for wave in wave_results) else None,
            'waves': wave_results,
            'scheduling': 'persistent processes, prepared waves, 2 ms marker polling'}


def run_case(drivers, case, jobs, directory):
    directory.mkdir()
    requests = []
    outputs = {}
    for job in jobs:
        output = directory / job['id'] / job['output_basename']
        output.parent.mkdir()
        outputs[job['id']] = output
        argv = ['--config', job['config'], '--slots', job['slots'], '--out', str(output)]
        if 'source_feature_cache' in job and not case.get('uncached'):
            argv.extend(('--source-feature-cache', job['source_feature_cache']))
        requests.append({'id': job['id'], 'argv': argv, 'extra': case.get('job_extra', {})})
    controller_only = {'name', 'protocol', 'binary', 'executor', 'uncached', 'job_extra', 'environment'}
    options = {key: value for key, value in case.items() if key not in controller_only}
    if case.get('protocol') == 'unified':
        if len(requests) != 1 or options.get('workers', 1) != 1:
            raise ValueError('The frozen unified driver measures one job on one worker')
        response = drivers[0].submit(requests[0], '__UMR_BENCH_DONE__')
        raw = {'jobs': [response], 'pure_batch_seconds': response.get('pure_seconds'),
               'wall_seconds': response['request_wall_seconds']}
    elif case.get('executor') == 'process':
        raw = run_processes(drivers, requests, options, directory / '.synchronization')
    else:
        raw = drivers[0].submit({**options, 'jobs': requests}, '__UMR_PARALLEL_DONE__')
    if 'error' in raw:
        return {'raw': raw, 'parity': {}, 'exact': False, 'output_set_exact': False,
                'timing_valid': False}
    result_ids = [entry['id'] for entry in raw['jobs']]
    if sorted(result_ids) != sorted(outputs):
        raise ValueError(f'Job result IDs differ from request: {result_ids}')
    expected_paths = set(outputs.values())
    actual_paths = set(directory.rglob('*')) - {path.parent for path in expected_paths}
    synchronization = directory / '.synchronization'
    actual_paths = {path for path in actual_paths if not path.is_relative_to(synchronization)}
    parity = {}
    for job in jobs:
        path = outputs[job['id']]
        parity[job['id']] = (compare_output(job['golden'], path) if path.is_file()
                             else {'exact': False, 'missing_output': True})
    result = {'raw': raw, 'parity': parity, 'output_set_exact': expected_paths == actual_paths}
    result['timing_valid'] = all(isinstance(raw.get(metric), (int, float)) and raw[metric] > 0
                                 for metric in ('pure_batch_seconds', 'wall_seconds'))
    result['exact'] = (result['output_set_exact'] and all(item['exact'] for item in parity.values())
                       and all(item['code'] == 0 for item in raw['jobs']))
    if case.get('backend') == 'gpu':
        counters = ([entry.get('gpu', {}) for entry in raw['jobs']]
                    if case.get('executor') == 'process' else [raw.get('gpu', {})])
        result['gpu_execution_verified'] = all(
            all(usage.get(key, 0) > 0 for key in ('requests', 'batches', 'slots')) for usage in counters
        )
        result['exact'] = result['exact'] and result['gpu_execution_verified']
    if case.get('backend') == 'fused-v4':
        counters = ([entry.get('fused_v4', {}) for entry in raw['jobs']]
                    if case.get('executor') == 'process' else [raw.get('fused_v4', {})])
        result['gpu_execution_verified'] = all(
            usage.get('replace_requests', 0) > 0 and usage.get('replace_requests') == usage.get('requests')
            and usage.get('shadow_requests') == 0 and usage.get('failures') == 0 for usage in counters
        )
        result['exact'] = result['exact'] and result['gpu_execution_verified']
    for boundary, metric in (('export', 'wall_seconds'), ('pure', 'pure_batch_seconds')):
        seconds = raw.get(metric)
        if seconds is not None and seconds > 0:
            result[f'{boundary}_frames_per_second'] = sum(job['frames'] for job in jobs) / seconds
            result[f'{boundary}_trajectories_per_second'] = len(jobs) / seconds
    if all('completion_seconds' in entry for entry in raw['jobs']):
        values = [entry['completion_seconds'] for entry in raw['jobs']]
        result['completion_latency_seconds'] = dict(zip(('p50', 'p95'),
                                                        np.percentile(values, (50, 95)).tolist()))
    return result


def confirm_warm_workers(round_number, case, drivers, timeout):
    handshake = os.environ.get('UMR_BENCH_WARM_READY_DIR')
    if handshake is None:
        return
    directory = Path(handshake)
    ready = directory / f'{round_number}-{case}.ready.json'
    accepted = directory / f'{round_number}-{case}.accepted.json'
    publish_json(ready, {'round': round_number, 'case': case,
                         'driver_pids': [driver.process.pid for driver in drivers]})
    notify_fd = os.environ.get('UMR_BENCH_WARM_NOTIFY_FD')
    if notify_fd is not None:
        os.write(int(notify_fd), (ready.name + '\n').encode())
    deadline = time.monotonic() + timeout
    while not accepted.is_file():
        if time.monotonic() >= deadline:
            raise TimeoutError(f'Warm workers were not accepted: {ready}')
        time.sleep(0.05)


def benchmark(args, jobs, assets, manifest):
    cases = json.loads(args.cases.read_text())
    for case in cases:
        if case.get('backend') == 'gpu' and 'cubin' not in case:
            if args.cubin is None:
                raise ValueError(f'{case["name"]}: --cubin or a case-level cubin is required')
            case['cubin'] = str(args.cubin.resolve())
    names = [case['name'] for case in cases]
    if any(not isinstance(case.get('workers', 1), int) or case.get('workers', 1) < 1 for case in cases):
        raise ValueError('Every case must have a positive integer worker count')
    if not cases or len(set(names)) != len(names) or any(not re.fullmatch(r'[A-Za-z0-9_-]+', name) for name in names):
        raise ValueError('Supply uniquely named cases')
    if args.baseline is not None and args.baseline not in names:
        raise ValueError(f'Unknown baseline case {args.baseline}')
    binaries = {case['name']: Path(case.get('binary', args.binary)).resolve() for case in cases}
    environments = {case['name']: benchmark_environment(case) for case in cases}
    args.out.mkdir(parents=True, exist_ok=False)
    report = {
        'jobs': [job['id'] for job in jobs],
        'cases': cases,
        'initialization': {},
        'raw_trials': [],
        'summary': {},
        'paired_baseline': args.baseline,
        'hardware': {argv[0]: capture_command(argv) for argv in
                     (['lscpu', '-e'], ['nvidia-smi', '-q'], ['uname', '-a'],
                      ['pgrep', '-af', '^nvidia-cuda-mps-(control|server)'])},
        'hashes': {'manifest': sha256(manifest), 'cases': sha256(args.cases), 'assets_before': assets,
                   'drivers': {name: runtime_hashes(binaries[name], environments[name]) for name in names},
                   'cubins': {case['cubin']: sha256(case['cubin']) for case in cases if 'cubin' in case}},
        'protocol': {'rounds': args.rounds, 'order': 'rotating, one active case at a time',
                     'cache': 'system page cache not cleared; manifest validation reads inputs before timing', 'blas_threads': 1,
                     'warmup': 'one complete wave per case and round, covering each active worker; all jobs in warmup-only mode',
                     'operator_boundary': 'requires separate diagnostic timings',
                     'pure_boundary': 'driver solve batch through final filter completion',
                     'export_boundary': 'C_cached: opening prepared snapshots through result publication; source feature construction excluded'},
    }
    report['hardware']['cuda_environment'] = {
        key: os.environ[key] for key in ('CUDA_VISIBLE_DEVICES', 'CUDA_MPS_PIPE_DIRECTORY',
                                        'CUDA_MPS_LOG_DIRECTORY', 'CUDA_MPS_ACTIVE_THREAD_PERCENTAGE')
        if key in os.environ
    }
    if hasattr(os, 'sched_getaffinity'):
        report['hardware']['cpu_affinity'] = sorted(os.sched_getaffinity(0))
    for index in range(max(1, args.rounds)):
        offset = index % len(cases)
        for case in cases[offset:] + cases[:offset]:
            name = case['name']
            active = []
            try:
                count = min(case.get('workers', 1), len(jobs)) if case.get('executor') == 'process' else 1
                for worker in range(count):
                    log = args.out / f'round-{index + 1}-{name}-{worker}.log'
                    active.append(Driver(binaries[name], args.root, log, args.timeout, environments[name]))
                warmup_jobs = jobs[:case.get('workers', 1)] if args.rounds else jobs
                warmup = run_case(active, case, warmup_jobs, args.out / f'warmup-{index + 1}-{name}')
                initialization = {
                    'round': index + 1, 'warmup': warmup,
                    'process_to_ready_seconds': [driver.ready_seconds for driver in active],
                    'driver_pids': [driver.process.pid for driver in active],
                    'observed_preloads': [driver.preloads for driver in active],
                }
                report['initialization'].setdefault(name, []).append(initialization)
                publish_json(args.out / 'report.json', report)
                if args.stop_on_failure and not warmup['exact']:
                    raise RuntimeError(f'{name}: warmup parity failed; see {args.out / "report.json"}')
                if args.rounds:
                    confirm_warm_workers(index + 1, name, active, args.timeout)
                    trial = run_case(active, case, jobs, args.out / f'round-{index + 1}-{name}')
                    report['raw_trials'].append({'round': index + 1, 'backend': name, **trial})
                    publish_json(args.out / 'report.json', report)
                    if args.stop_on_failure and not (trial['exact'] and trial['timing_valid']):
                        raise RuntimeError(f'{name}: trial rejected; see {args.out / "report.json"}')
            finally:
                for driver in active:
                    driver.close()
    baseline_trials = {
        trial['round']: trial for trial in report['raw_trials']
        if trial['backend'] == args.baseline and trial['exact'] and trial['timing_valid']
    }
    for name in names:
        trials = [trial for trial in report['raw_trials'] if trial['backend'] == name]
        stats = {'exact_trials': sum(trial['exact'] for trial in trials), 'trials': len(trials)}
        eligible = [trial for trial in trials if trial['round'] in baseline_trials
                    and trial['exact'] and trial['timing_valid']]
        for metric in ('pure_batch_seconds', 'wall_seconds'):
            values = [trial['raw'][metric] for trial in trials if trial['raw'].get(metric) is not None]
            if values:
                median = statistics.median(values)
                stats[metric] = {'median': median, 'minimum': min(values), 'maximum': max(values),
                                 'median_absolute_deviation': statistics.median(abs(v - median) for v in values)}
            if eligible:
                ratios = [baseline_trials[trial['round']]['raw'][metric] / trial['raw'][metric]
                          for trial in eligible]
                stats[f'paired_speedup_{metric}'] = {'median': statistics.median(ratios), 'samples': ratios}
        report['summary'][name] = stats
    report['hashes']['drivers_after'] = {name: runtime_hashes(binaries[name], environments[name]) for name in names}
    report['hashes']['cubins_after'] = {path: sha256(path) for path in report['hashes']['cubins']}
    before = report['hashes']['drivers']
    after = report['hashes']['drivers_after']
    report['hashes']['unchanged'] = (
        all(before[path][key] == after[path][key] for path in before for key in ('binary', 'libraries', 'preloads'))
        and report['hashes']['cubins'] == report['hashes']['cubins_after']
    )
    if sha256(manifest) != report['hashes']['manifest']:
        report['hashes']['unchanged'] = False
    validate_jobs({'jobs': jobs}, minimum=len(jobs))
    report['hashes']['assets_after'] = validate_assets(json.loads(manifest.read_text()))
    if report['hashes']['assets_after'] != assets:
        report['hashes']['unchanged'] = False
    publish_json(args.out / 'report.json', report)
    return report['hashes']['unchanged'] and all(trial['exact'] and trial['timing_valid'] for trial in report['raw_trials']) and all(
        entry['warmup']['exact'] for entries in report['initialization'].values() for entry in entries)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', required=True, type=Path)
    parser.add_argument('--only', action='append', default=[], metavar='CLIP')
    parser.add_argument('--validate-only', action='store_true')
    parser.add_argument('--stop-on-failure', action='store_true')
    parser.add_argument('--binary', type=Path)
    parser.add_argument('--cubin', type=Path, help='Default CUDA image for GPU cases')
    parser.add_argument('--baseline', help='Case name for strict paired speed ratios')
    parser.add_argument('--root', type=Path)
    parser.add_argument('--cases', type=Path, help='JSON list of case name, workers, backend and driver options')
    parser.add_argument('--out', type=Path)
    parser.add_argument('--rounds', type=int, default=5, help='Use zero for warmup-only correctness checks')
    parser.add_argument('--timeout', type=float, default=300, help='Per phase and request timeout in seconds')
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    if args.only:
        requested = set(args.only)
        manifest['jobs'] = [job for job in manifest['jobs'] if job['id'] in requested]
        if len(manifest['jobs']) != len(requested):
            parser.error('One or more requested jobs are missing')
    jobs = validate_jobs(manifest, minimum=len(set(args.only)) if args.only else 8)
    assets = validate_assets(manifest)
    if args.validate_only:
        print(json.dumps({'jobs': len(jobs), 'frames': sum(job['frames'] for job in jobs)}))
        return
    if not all((args.binary, args.root, args.cases, args.out)) or args.rounds < 0 or args.timeout <= 0:
        parser.error('Benchmarking requires binary, root, cases, out and nonnegative rounds and a positive timeout')
    for name in ('binary', 'root', 'cases', 'out'):
        setattr(args, name, getattr(args, name).resolve())
    if not benchmark(args, jobs, assets, args.manifest):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
