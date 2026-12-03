"""Measure the native batch CLI from source motion to atomically exported results."""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import statistics
import subprocess
import time

from measure_parallel_backends import (
    artifact_hash, benchmark_environment, compare_output, publish_json, runtime_hashes, sha256,
    validate_jobs,
)


def run_owned(command, output, timeout):
    def interrupted(signum, _frame):
        raise InterruptedError(f'Production benchmark interrupted by signal {signum}')

    original_term = signal.signal(signal.SIGTERM, interrupted)
    process = None
    try:
        process = subprocess.Popen(command, env=benchmark_environment({'name': 'production'}), stdout=output,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        return process.wait(timeout=timeout), None
    except BaseException as error:
        if process is None:
            raise
        # Own the session: never leave feeders/solvers running after a failed trial.
        # A failed measurement is discarded; terminate all owned workers before
        # reaping the leader, so neither late writes nor PID reuse cross trials.
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()
        if isinstance(error, subprocess.TimeoutExpired):
            return 124, str(error)
        raise
    finally:
        signal.signal(signal.SIGTERM, original_term)



def audit_source_batches(observed, expected_motions, requested_batch, maximum_batch, device='cuda:0', base_batch=32):
    """Qualify the executed source batches, including ordinary short final blocks."""
    result = {'exact': False, 'errors': [], 'motions': {}}
    errors = result['errors']
    expected = {str(Path(path).resolve()): frames for path, frames in expected_motions.items()}
    if (not expected or len(expected) != len(expected_motions)
            or type(requested_batch) is not int or requested_batch < 1
            or type(maximum_batch) is not int or maximum_batch < requested_batch
            or type(base_batch) is not int or base_batch < 1
            or any(type(frames) is not int or frames < 1 for frames in expected.values())):
        errors.append('Invalid expected source-batch protocol')
        return result
    entries = observed.get('source_batch_audit')
    if not isinstance(entries, list) or len(entries) != len(expected):
        errors.append('Missing or unexpected source batch audit entries')
        return result
    prefix = '[SurfaceRetarget][SMPLXBatch] '
    seen = set()
    for entry in entries:
        try:
            if not isinstance(entry, dict) or entry.get('error'):
                raise ValueError('Malformed entry or source log read failure')
            motion = entry.get('motion')
            if not isinstance(motion, str) or not motion:
                raise ValueError('Missing motion identity')
            motion = str(Path(motion).resolve())
            if motion not in expected or motion in seen:
                raise ValueError('Unexpected or duplicate source motion')
            seen.add(motion)
            lines = entry.get('lines')
            if not isinstance(lines, list) or len(lines) != 2:
                raise ValueError('Expected exactly one source begin/end pair and no OOM')
            events = []
            for line in lines:
                if not isinstance(line, str) or not line.startswith(prefix):
                    raise ValueError('Malformed source audit line')
                fields = line[len(prefix):].split()
                if not fields:
                    raise ValueError('Empty source audit event')
                event, values = fields[0], {}
                for item in fields[1:]:
                    key, value = item.split('=', 1)
                    if not key or key in values:
                        raise ValueError('Duplicate or invalid source audit key')
                    if key != 'device':
                        if not re.fullmatch(r'[0-9]+', value):
                            raise ValueError('Non-integer source batch value')
                        value = int(value)
                    values[key] = value
                events.append((event, values))
            if [event for event, _ in events] != ['begin', 'end']:
                raise ValueError('Invalid source audit event order or OOM')
            begin, end = [values for _, values in events]
            frames = expected[motion]
            effective = min(requested_batch, frames)
            count = (frames + effective - 1) // effective
            tail = frames % effective or effective
            expected_begin = dict(device=device, frames=frames, requested=requested_batch,
                                  max=maximum_batch, base=base_batch,
                                  effective_initial=effective, cached_limit=0,
                                  probe_used=0, probe_maximum=0, probe_tested_limit=0,
                                  probe_limit_oom=0)
            expected_end = dict(batch_count=count, min=tail, max=effective,
                                final=effective, oom_count=0)
            exact = begin == expected_begin and end == expected_end
            result['motions'][motion] = {'exact': exact, 'begin': begin, 'end': end,
                                         'expected_begin': expected_begin, 'expected_end': expected_end}
            if not exact:
                errors.append(f'{motion}: executed source batch differs from frozen protocol')
        except (ValueError, TypeError, KeyError) as error:
            errors.append(str(error))
    if seen != set(expected):
        errors.append('Source motion coverage differs')
    result['exact'] = not errors
    return result


def backend_observed(case, observed):
    usage = observed.get('gpu_normal_jacobian', {})
    if case['backend'] == 'cpu':
        return not usage
    streams = case.get('streams', 1)
    per_requests = usage.get('per_stream_requests', [])
    per_batches = usage.get('per_stream_batches', [])
    return (usage.get('requests', 0) > 0
            and len(per_requests) == len(per_batches) == streams
            and sum(per_requests) == usage['requests']
            and sum(per_batches) == usage.get('batches')
            and sum(count > 0 for count in per_requests) >= min(streams, 2))


def trial(args, case, directory, jobs, base):
    directory.mkdir()
    source_workers = source_worker_count(case, base)
    batch = {**base, 'batch': dict(base['batch'], cpu_executor=case['executor'],
                                  workers=case['workers'], normal_jacobian_backend=case['backend']),
             'retarget': dict(base.get('retarget', {}), source_feature_workers_per_gpu=source_workers)}
    if case['backend'] == 'gpu':
        batch['batch'].update(normal_jacobian_backend='gpu',
                              normal_jacobian_cubin=str(case.get('cubin', args.cubin)),
                              gpu_batch_size=case['batch_size'], gpu_batch_wait_us=case['wait_us'],
                              gpu_streams=case.get('streams', 1))
    config = directory / 'batch.json'
    publish_json(config, batch)
    result_root = directory / 'output'
    command = [args.native, 'batch', '--root', args.root, '--config', args.work / 'robot_config.json',
               '--batch-config', config, '--motion-inventory', args.work / 'motion_inventory.json',
               '--output-root', result_root]
    with (directory / 'run.log').open('w') as output:
        start = time.perf_counter()
        try:
            code, failure = run_owned(command, output, args.timeout)
        except BaseException as error:
            publish_json(directory / 'interrupted.json', {
                'exact': False, 'timing_valid': False, 'error': repr(error),
                'seconds': time.perf_counter() - start})
            raise
        elapsed = time.perf_counter() - start
    outputs = {job['id']: result_root / job['production_output'] for job in jobs}
    output_set_exact = set(result_root.rglob('*.npz')) == set(outputs.values())
    parity = {job['id']: compare_output(job['golden'], outputs[job['id']])
              if outputs[job['id']].is_file() else {'exact': False, 'missing_output': True}
              for job in jobs}
    summary = result_root / 'unitree_g1' / 'batch_summary.json'
    observed = json.loads(summary.read_text()) if summary.is_file() else {}
    gpu_observed = backend_observed(case, observed)
    source_devices = observed.get('retarget_gpus', [])
    source_executor = base['batch'].get('source_executor', 'process')
    source_executor_observed = observed.get('source_executor') == source_executor
    source_workers_observed = (
        isinstance(source_devices, list) and len(source_devices) > 0
        and observed.get('source_feature_workers_per_gpu') == source_workers
        and observed.get('source_feature_feeders') == source_workers * len(source_devices))
    results_valid = (len(observed.get('results', [])) == len(jobs)
                     and all(item.get('status') == 'ok' for item in observed['results'])
                     and observed.get('cpu_executor') == case['executor']
                     and observed.get('workers') == case['workers']
                     and observed.get('reference_source_cache') is True)
    source_batch_audit = audit_source_batches(
        observed, {job['source_motion']: job['frames'] for job in jobs},
        args.source_batch_size, args.source_batch_max, base_batch=args.source_base_batch)
    exact = (code == 0 and output_set_exact
             and source_batch_audit['exact']
             and gpu_observed
             and results_valid and source_workers_observed and source_executor_observed
             and all(item['exact'] for item in parity.values()))
    return {'seconds': elapsed, 'code': code, 'failure': failure, 'exact': exact, 'parity': parity,
            'output_set_exact': output_set_exact, 'gpu_observed': gpu_observed,
            'source_workers_per_gpu': source_workers, 'source_workers_observed': source_workers_observed,
            'source_executor': source_executor, 'source_executor_observed': source_executor_observed,
            'source_batch_audit': source_batch_audit,
            'production_summary': observed,
            'frames_per_second': sum(job['frames'] for job in jobs) / elapsed}


def source_worker_count(case, base):
    count = case.get('source_workers', base.get('retarget', {}).get('source_feature_workers_per_gpu', 2))
    if type(count) is not int or count < 1:
        raise ValueError(f'Invalid source worker count: {count!r}')
    return count


def run(args):
    data = json.loads((args.work / 'golden_manifest.json').read_text())
    jobs = data['jobs']
    if len(jobs) != 8 or sha256(data['source_manifest']) != data['source_manifest_sha256']:
        raise ValueError('Invalid or changed G1 source workload')
    for job in jobs:
        if sha256(job['golden']) != job['sha256']:
            raise ValueError(f'{job["id"]}: production golden hash differs')
    source = json.loads(Path(data['source_manifest']).read_text())
    validate_jobs(source, 8)
    for job in source['jobs']:
        if sha256(job['input_paths']['motion']) != job['sha256']['motion']:
            raise ValueError(f'{job["id"]}: raw motion hash differs')
    base = json.loads((args.work / 'batch_base.json').read_text())
    source_by_id = {job['id']: job for job in source['jobs']}
    for job in jobs:
        job['source_motion'] = source_by_id[job['id']]['input_paths']['motion']
    robot_config = json.loads((args.work / 'robot_config.json').read_text())
    source_config = dict(robot_config.get('retarget', {}))
    args.source_base_batch = base.get('solver', {}).get('batch_size', robot_config.get('solver', {}).get('batch_size', 32))
    source_config.update(base.get('retarget', {}))
    args.source_batch_size = source_config.get('smplx_batch_size')
    args.source_batch_max = source_config.get('smplx_batch_size_max')
    if (type(args.source_batch_size) is not int or args.source_batch_size < 1
            or type(args.source_batch_max) is not int or args.source_batch_max < args.source_batch_size):
        raise ValueError('Production comparison requires an explicit unchanged source batch size')
    cases = json.loads(args.cases.read_text())
    names = [case['name'] for case in cases]
    if len(names) != len(set(names)) or args.baseline not in names or any(
            not re.fullmatch(r'[A-Za-z0-9_-]+', name) for name in names):
        raise ValueError('Select unique production cases and an existing baseline')
    for case in cases:
        case['source_workers'] = source_worker_count(case, base)
        if (case['backend'] not in ('cpu', 'gpu')
                or case['executor'] not in ('process', 'thread')
                or type(case['workers']) is not int or case['workers'] < 1
                or (case['backend'] == 'gpu' and case['executor'] != 'thread')):
            raise ValueError(f'Invalid production case: {case}')
        if case['backend'] == 'gpu' and (
                type(case.get('streams', 1)) is not int or not 1 <= case.get('streams', 1) <= 64
                or type(case.get('batch_size')) is not int or case['batch_size'] < 1
                or type(case.get('wait_us')) is not int or not 0 <= case['wait_us'] <= 1000000):
            raise ValueError(f'Invalid GPU options: {case}')
    if any(case['backend'] == 'gpu' and not case.get('cubin', args.cubin) for case in cases):
        raise ValueError('Missing production GPU cubin')
    artifacts = {args.cases, args.work / 'golden_manifest.json',
                 args.work / 'robot_config.json', args.work / 'motion_inventory.json',
                 args.work / 'batch_base.json', Path(data['source_manifest'])}
    for job in source['jobs']:
        artifacts.update(Path(path) for path in job['input_paths'].values())
        artifacts.update(Path(job[key]) for key in ('config', 'slots', 'golden'))
    artifacts.update(Path(job['golden']) for job in jobs)
    for name, asset in source.get('assets', {}).items():
        path = Path(asset['path'])
        if artifact_hash(path) != asset['sha256']:
            raise ValueError(f'Frozen asset changed: {name}')
        artifacts.add(path)
    if 'oracle' in source:
        oracle = source['oracle']
        if sha256(oracle['path']) != oracle['sha256']:
            raise ValueError('Original Python oracle changed')
        artifacts.add(Path(oracle['path']))
    artifacts.update(Path(case.get('cubin', args.cubin)) for case in cases if case['backend'] == 'gpu')
    inputs_before = {str(path): artifact_hash(path) for path in sorted(artifacts)}
    args.out.mkdir(parents=True, exist_ok=False)
    report = {'cases': cases, 'baseline': args.baseline, 'rounds': args.rounds, 'warmup': {},
              'trials': [], 'native_before': runtime_hashes(args.native, benchmark_environment({'name': 'production'})), 'source': data,
              'inputs_before': inputs_before,
              'source_batch_protocol': {'requested': args.source_batch_size, 'maximum': args.source_batch_max, 'base': args.source_base_batch,
                                        'device': 'cuda:0', 'oom_allowed': False},
              'source_parallelism': {case['name']: case['source_workers'] for case in cases},
              'boundary': 'C_raw: native batch process start through result publication and process exit'}
    for case in cases:
        name = case['name']
        record = trial(args, case, args.out / f'warmup-{name}', jobs, base)
        report['warmup'][name] = record
        publish_json(args.out / 'report.json', report)
        if not record['exact']:
            raise RuntimeError(f'{name} failed raw production warmup parity; see {args.out / "report.json"}')
    for index in range(args.rounds):
        offset = index % len(cases)
        for case in cases[offset:] + cases[:offset]:
            name = case['name']
            record = trial(args, case, args.out / f'round-{index + 1}-{name}', jobs, base)
            report['trials'].append({'case': name, 'round': index + 1, **record})
            publish_json(args.out / 'report.json', report)
            if not record['exact']:
                raise RuntimeError(f'{name} failed raw production trial parity; see {args.out / "report.json"}')
    report['native_after'] = runtime_hashes(args.native, benchmark_environment({'name': 'production'}))
    report['inputs_after'] = {str(path): artifact_hash(path) for path in sorted(artifacts)}
    report['unchanged'] = (report['inputs_before'] == report['inputs_after']
                          and all(report['native_before'][key] == report['native_after'][key]
                                  for key in ('binary', 'libraries')))
    baseline = {row['round']: row['seconds'] for row in report['trials'] if row['case'] == args.baseline}
    report['summary'] = {}
    for name in names:
        samples = [row['seconds'] for row in report['trials'] if row['case'] == name]
        ratios = [baseline[row['round']] / row['seconds'] for row in report['trials'] if row['case'] == name]
        if not samples:
            continue
        report['summary'][name] = {'samples': samples, 'median_seconds': statistics.median(samples),
                                   'paired_ratios': ratios, 'median_paired_ratio': statistics.median(ratios)}
    publish_json(args.out / 'report.json', report)
    if not report['unchanged']:
        raise RuntimeError('Production binary or linked libraries changed during testing')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('work', 'native', 'root', 'cases', 'out'):
        parser.add_argument(f'--{option}', required=True, type=lambda value: Path(value).resolve())
    parser.add_argument('--cubin', type=lambda value: Path(value).resolve())
    parser.add_argument('--baseline', default='process_1')
    parser.add_argument('--rounds', type=int, default=5, help='Zero runs full-workload correctness warmup only')
    parser.add_argument('--timeout', type=float, default=900)
    args = parser.parse_args()
    if args.rounds < 0 or args.timeout <= 0:
        parser.error('Nonnegative rounds and positive timeout required')
    run(args)


if __name__ == '__main__':
    main()
