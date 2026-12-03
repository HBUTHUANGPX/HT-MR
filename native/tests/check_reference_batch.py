"""Exercise exact-source capture through the production batch CLI on two short clips.

Set batch.reference_source_cache=true, retarget.decoupled_source_preprocess=true,
and batch.retarget_gpus to a feeder device. The producer preserves the clip's
SMPL-X device setting. Select batch.cpu_executor=process or thread. GPU normal
batching additionally needs cpu_executor=thread, normal_jacobian_backend=gpu
and normal_jacobian_cubin. The regular source-cache format setting selects
npz or npy. Reference mode recomputes existing exports by default. Explicit
skip_existing=true reuses compatible paths without verifying source provenance. This fixture requires a CUDA SMPL-X config and prebuilt slots.
"""
import argparse
import json
import os
import signal
import time
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from smplx_batch_log import parse_batch_log

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/benchmarks/native_workflow'))
from measure_parallel_backends import compare_output, publish_json, single_thread_environment


def descendant_snapshot(root):
    """Observe only the production process tree, excluding unrelated GPU jobs."""
    parents = {}
    for stat in Path('/proc').glob('[0-9]*/stat'):
        try:
            fields = stat.read_text().rsplit(')', 1)[1].split()
            parents[int(stat.parent.name)] = int(fields[1])
        except (OSError, ValueError, IndexError):
            continue
    found = {root}
    while True:
        added = {pid for pid, parent in parents.items() if parent in found} - found
        if not added:
            return found
        found.update(added)


def execute(command, directory, log_path, env, observe_cuda=False):
    evidence = {'scope': 'production parent and observed descendants only',
                'limitation': 'GPU process membership proves contexts, not kernel execution',
                'samples': [], 'observed_descendants': [], 'observed_cuda_pids': []}
    with log_path.open('w') as log:
        child = subprocess.Popen(command, cwd=directory, env=env, stdout=log,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        evidence['parent_pid'] = child.pid
        start = time.monotonic()
        descendants, cuda_pids = set(), set()
        try:
            while child.poll() is None:
                if time.monotonic() - start > 600:
                    raise TimeoutError(f'Command timeout: {log_path}')
                if observe_cuda:
                    tree = descendant_snapshot(child.pid)
                    descendants.update(tree - {child.pid})
                    query = subprocess.run(['nvidia-smi', '--query-compute-apps=pid',
                                            '--format=csv,noheader,nounits'],
                                           text=True, capture_output=True, timeout=10)
                    if query.returncode:
                        raise RuntimeError(f'GPU PID query failed: {query.stderr}')
                    gpu = {int(line.strip()) for line in query.stdout.splitlines()
                           if line.strip().isdigit()}
                    scoped_gpu = gpu & tree
                    cuda_pids.update(scoped_gpu)
                    evidence['samples'].append({'elapsed_seconds': time.monotonic() - start,
                                                'tree_pids': sorted(tree),
                                                'cuda_pids': sorted(scoped_gpu)})
                time.sleep(.05)
        except BaseException:
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait()
            raise
    if child.returncode:
        raise RuntimeError(f'{command[0]} failed: {log_path.read_text()[-2500:]}')
    evidence['observed_descendants'] = sorted(descendants)
    evidence['observed_cuda_pids'] = sorted(cuda_pids)
    return evidence


def check(args):
    args.work.mkdir(parents=True)
    inputs = args.work / 'inputs'
    inputs.mkdir()
    env = single_thread_environment()
    oracle_env = dict(env, CUDA_VISIBLE_DEVICES=args.gpu)
    source_poses = []
    for index, path in enumerate(args.motions):
        with np.load(path, allow_pickle=False) as motion:
            pose = motion['poses'][:args.frames]
            if len(pose) != args.frames:
                raise ValueError(f'Short motion: {path}')
            source_poses.append(pose)
        shutil.copyfile(path, inputs / f'clip_{index}.npz')
    if np.array_equal(*source_poses):
        raise ValueError('The two motion prefixes must be distinct')

    oracle = args.root / 'scripts/retarget_smpl_to_humanoid_surface_vector.py'
    golden = args.work / 'golden'
    golden.mkdir()
    report = {}
    cases = [('process', 'process', 'npz', 'process'), ('thread', 'thread', 'npy', 'process')]
    if args.source_threads:
        cases += [('source_thread_process', 'process', 'npz', 'thread'),
                  ('source_thread_thread', 'thread', 'npy', 'thread')]
    if args.cubin:
        cases.append(('gpu', 'thread', 'npy', 'process'))
        if args.source_threads:
            cases.append(('source_thread_gpu', 'thread', 'npy', 'thread'))
    for name, executor, cache_format, source_executor in cases:
        directory = args.work / name
        directory.mkdir()
        cache = directory / 'cache'
        out = directory / 'out'
        configs = directory / 'configs'
        settings = {'batch': {'cpu_executor': executor, 'source_executor': source_executor, 'reference_source_cache': True,
                              'workers': 2, 'retarget_cpu_threads': 1, 'retarget_gpus': args.gpu,
                              'motion_folder': str(inputs), 'temp_config_root': str(configs),
                              'output_root': str(out), 'progress_bars': False},
                    'correspondence': {'slots': str(args.slots)},
                    'motion': {'max_frames': args.frames, 'start': 0, 'stride': 1, 'end': -1},
                    'retarget': {'decoupled_source_preprocess': True,
                                 'source_feature_cache_format': cache_format,
                                 'source_feature_cache_root': str(cache),
                                 'source_feature_workers_per_gpu': 2 if source_executor == 'thread' else 1}}
        if name.endswith('gpu'):
            settings['batch'].update(normal_jacobian_backend='gpu', normal_jacobian_cubin=str(args.cubin))
        batch_file = directory / 'batch.json'
        publish_json(batch_file, settings)
        # Start thread mode with compatible process exports already on disk.
        # Both jobs must actually execute under the newly requested mode.
        if name == 'thread':
            shutil.copytree(args.work / 'process' / 'out', out)
        process_evidence = execute(
            [args.binary, 'batch', '--root', args.root, '--config', args.config,
             '--batch-config', batch_file], args.root, directory / 'batch.log', oracle_env,
            args.cuda_process_evidence)
        if args.cuda_process_evidence:
            publish_json(directory / 'cuda_process_evidence.json', process_evidence)
            if source_executor == 'thread':
                if process_evidence['observed_cuda_pids'] != [process_evidence['parent_pid']]:
                    raise AssertionError(f'Parent-only CUDA process gate failed: {process_evidence}')
                if executor == 'thread' and process_evidence['observed_descendants']:
                    raise AssertionError(f'Unexpected native child processes: {process_evidence}')
        summary_path, = out.glob('*/batch_summary.json')
        summary = json.loads(summary_path.read_text())
        if (summary['cpu_executor'] != executor or summary['source_executor'] != source_executor or not summary['reference_source_cache']
                or len(summary['results']) != 2 or not all(
                    job['status'] == 'ok' and job['cache_bytes'] > 0 for job in summary['results'])):
            raise AssertionError(summary)
        if any(cache.iterdir()):
            raise AssertionError(f'Cache cleanup failed: {cache}')
        if name.endswith('gpu') and not all(summary['gpu_normal_jacobian'][k] > 0
                                      for k in ('requests', 'batches', 'slots')):
            raise AssertionError(summary)
        fields = {}
        for job in summary['results']:
            output = Path(job['out'])
            reference = golden / output.name
            config = configs / summary['robot'] / (output.stem + '.json')
            if not reference.exists():
                execute([args.python, oracle, '--config', config, '--slots', args.slots,
                         '--out', reference], args.root, golden / (output.stem + '.log'), oracle_env)
            with np.load(reference, allow_pickle=True) as arrays:
                if len(arrays['qpos']) != args.frames or len(arrays.files) != 12:
                    raise AssertionError(f'Unexpected golden shape/schema: {reference}')
            fields[output.name] = compare_output(reference, output)
        source_logs = list(configs.rglob('*.source.log'))
        if len(source_logs) != 2 or not all('device=cuda' in log.read_text() for log in source_logs):
            raise AssertionError(f'CUDA SMPL-X source execution missing in {configs}')
        batch_diagnostics = {str(path): parse_batch_log(path.read_text()) for path in source_logs}
        if args.require_batch_logs and (not all(batch_diagnostics.values()) or any(
                call['oom'] or call['end']['oom_count']
                for calls in batch_diagnostics.values() for call in calls)):
            raise AssertionError(f'Missing source batch diagnostics or OOM fallback: {batch_diagnostics}')
        if args.require_batch_logs:
            audit = summary.get('source_batch_audit', [])
            expected_motions = {str(path.resolve()) for path in inputs.glob('*.npz')}
            if (len(audit) != len(expected_motions)
                    or {row.get('motion') for row in audit} != expected_motions
                    or any(row.get('error') for row in audit)):
                raise AssertionError(f'Invalid retained source audit: {audit}')
            retained = [parse_batch_log('\n'.join(row['lines'])) for row in audit]
            canonical = lambda calls: json.dumps(calls, sort_keys=True)
            if sorted(map(canonical, retained)) != sorted(map(canonical, batch_diagnostics.values())):
                raise AssertionError('Summary source audit differs from original per-job logs')
        report[name] = {'source_batch_diagnostics': batch_diagnostics, 'parity': fields, 'summary': summary, 'source_logs': list(map(str, source_logs)),
                        'cuda_process_evidence': process_evidence if args.cuda_process_evidence else None,
                        'source_batch_logs': {str(path): [line for line in path.read_text().splitlines()
                                                       if 'batch_size=' in line or 'OOM' in line]
                                              for path in source_logs}}
        publish_json(args.work / 'report.json', report)
        if not all(result['exact'] for result in fields.values()):
            raise AssertionError(f'{name} differs from original Python: {args.work / "report.json"}')
        print(f'{name} exact for both clips', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('binary', 'root', 'config', 'slots', 'work'):
        parser.add_argument('--' + key, type=lambda x: Path(x).resolve(), required=True)
    parser.add_argument('--python', type=lambda path: Path(path).absolute(), required=True)
    parser.add_argument('--motions', type=lambda x: Path(x).resolve(), nargs=2, required=True)
    parser.add_argument('--cubin', type=lambda x: Path(x).resolve())
    parser.add_argument('--require-batch-logs', action='store_true', help='Require structured native source batch logs with no runtime OOM fallback')
    parser.add_argument('--cuda-process-evidence', action='store_true', help='Sample production descendants and GPU PID membership (diagnostic, not timing)')
    parser.add_argument('--source-threads', action='store_true', help='Also validate parent-process CUDA source feeders')
    parser.add_argument('--frames', type=int, default=4)
    parser.add_argument('--gpu', default='0')
    options = parser.parse_args()
    if options.frames <= 0:
        parser.error('--frames must be positive')
    check(options)
