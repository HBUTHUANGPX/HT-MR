"""Offline matched native frame profiling, with timing overhead measured explicitly.

Runs the same coarse-timer native executable in two persistent processes, only
one request active at a time. The detailed process enables UMR_BATCH_PROFILE;
clean disables it. Preparation/save and verification are outside the pure timer.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import shutil
import statistics
import subprocess
import threading
import time

import numpy as np


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def exact(reference, candidate):
    with np.load(reference, allow_pickle=True) as r, np.load(candidate, allow_pickle=True) as n:
        assert set(r.files) == set(n.files), 'Output fields changed'
        assert len(r.files) == 12, 'Expected the complete 12-field G1 result'
        for key in r.files:
            x, y = r[key], n[key]
            assert x.dtype == y.dtype and x.shape == y.shape, key
            equal = np.array_equal(x, y) if x.dtype.hasobject else x.tobytes() == y.tobytes()
            assert equal, f'Output mismatch: {key}'
        return {'exact': True, 'fields': len(r.files), 'frames': len(r['qpos'])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('root', 'config', 'slots', 'native', 'out', 'golden'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--deep', action='store_true', help='Enable nested diagnostics in detailed worker only')
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    solver = config['solver']
    mode = solver['trajectory_warm_start_mode']
    assert mode in ('sequential', 'bidirectional'), mode
    with np.load(args.golden, allow_pickle=True) as golden:
        frames = len(golden['qpos'])
        assert frames > 0 and len(golden.files) == 12
    directions = 2 if mode == 'bidirectional' else 1
    iterations = max(1, int(solver['iters']))
    initial = int(solver['pose_init_iters'])
    first_iterations = max(1, initial) if initial > 0 else iterations
    frame_calls = directions * frames
    qp_calls = directions * (first_iterations + (frames - 1) * iterations)
    args.out.mkdir(parents=True, exist_ok=False)
    result = args.out / 'result.npz'
    cli = ['--config', str(args.config), '--slots', str(args.slots), '--out', str(result)]
    base_env = dict(os.environ)
    for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
                'NUMEXPR_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS', 'BLIS_NUM_THREADS'):
        base_env[key] = '1'
    base_env.pop('HUMANOID_BATCH_PROGRESS', None)
    base_env.pop('UMR_BATCH_PROFILE', None)
    base_env.pop('UMR_DEEP_PROFILE', None)
    report = {
        'protocol': {
            'frames': frames, 'direction_mode': mode, 'expected_frame_calls': frame_calls,
            'expected_qp_calls': qp_calls, 'iterations': iterations,
            'first_frame_iterations_per_direction': first_iterations,
            'pairs': 3, 'threads': 1, 'active_workers': 1,
            'deep_profile': args.deep,
            'warmup': 'one complete request per persistent process, excluded from trials',
            'pure_boundary': 'same coarse timer for both: trajectory solve, selection, filter and finite check; excludes preparation/read/save/render',
            'initialization': 'process-to-ready plus first request through pure-end marker; includes preparation and full warmup, excludes save and offline compilation',
            'sampling': 'none; detailed has coarse phase timers, clean has only the pure timer',
            'output_validation': 'all 12 fields exact to supplied golden and own warmup; same result.npz export basename; no path normalization',
        },
        'paths': {key: str(value) for key, value in vars(args).items()},
        'hashes': {key: sha(getattr(args, key)) for key in ('native', 'config', 'slots', 'golden')},
        'harness_sha256': sha(__file__), 'initialization': {}, 'trials': [],
    }

    def verify_profile(profile):
        assert profile['status'] == 'ok', profile
        stages = profile['stages']
        for entry in stages.values():
            assert entry['calls'] >= 0
            assert math.isfinite(entry['seconds']) and entry['seconds'] >= 0
        assert stages['solve_frames']['calls'] == frame_calls
        assert stages['trajectory_frame_input']['calls'] == frame_calls
        assert stages['qp_step_total']['calls'] == qp_calls
        assert stages['trajectory_solve_and_selection']['calls'] == 1
        for name, entry in stages.items():
            if name.startswith('frame_'):
                expected = frame_calls if name in ('frame_setup', 'frame_final_fk') else qp_calls
                assert entry['calls'] == expected, (name, entry['calls'], expected)
        assert stages['frame_setup']['calls'] == frame_calls
        assert stages['frame_final_fk']['calls'] == frame_calls
        assert stages['frame_surface_rows']['calls'] == qp_calls

    class Worker:
        def __init__(self, name):
            self.name = name
            self.lines = queue.Queue()
            self.log = (args.out / f'{name}.log').open('w')
            env = dict(base_env)
            if name == 'detailed':
                env['UMR_BATCH_PROFILE'] = '1'
                if args.deep:
                    env['UMR_DEEP_PROFILE'] = '1'
            started = time.perf_counter()
            self.proc = subprocess.Popen(
                [str(args.native), str(args.root)], cwd=args.root, env=env,
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1)

            def read():
                for line in self.proc.stdout:
                    self.log.write(line)
                    self.log.flush()
                    if line.startswith('__UMR_'):
                        self.lines.put(line.strip())
                self.lines.put(None)

            self.thread = threading.Thread(target=read, daemon=True)
            self.thread.start()
            while True:
                line = self.lines.get()
                if line is None:
                    raise RuntimeError(f'{name} startup failed; inspect log')
                if line == '__UMR_BENCH_READY__':
                    break
            self.startup = time.perf_counter() - started

        def run(self, identity):
            pure = pure_end_wall = profile = None
            started = time.perf_counter()
            self.proc.stdin.write(json.dumps({'id': identity, 'argv': cli}) + '\n')
            self.proc.stdin.flush()
            while True:
                line = self.lines.get()
                if line is None:
                    raise RuntimeError(f'{self.name} exited; inspect log')
                if line.startswith('__UMR_PURE__'):
                    assert pure is None, 'Repeated pure marker'
                    pure = float(line.removeprefix('__UMR_PURE__'))
                    pure_end_wall = time.perf_counter() - started
                elif line.startswith('__UMR_STAGE_PROFILE__'):
                    assert profile is None, 'Repeated profile marker'
                    profile = json.loads(line.removeprefix('__UMR_STAGE_PROFILE__'))
                elif line.startswith('__UMR_BENCH_DONE__'):
                    data = json.loads(line.removeprefix('__UMR_BENCH_DONE__'))
                    break
            data['request_wall_seconds'] = time.perf_counter() - started
            assert data['code'] == 0, data
            assert pure is not None and math.isfinite(pure) and pure > 0
            assert (profile is not None) == (self.name == 'detailed')
            if profile is not None:
                verify_profile(profile)
                data['profile'] = profile
            data.update(pure_seconds=pure, prepare_and_pure_wall_seconds=pure_end_wall,
                        mean_output_frame_ms=pure / frames * 1000)
            data['golden_parity'] = exact(args.golden, result)
            own_golden = args.out / f'{self.name}_warmup.npz'
            if identity == 'warmup':
                shutil.copyfile(result, own_golden)
            data['repeat_parity'] = exact(own_golden, result)
            print(json.dumps({'mode': self.name, 'trial': identity, **data}), flush=True)
            return data

        def close(self):
            if self.proc.poll() is None:
                self.proc.stdin.close()
                try:
                    self.proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    self.proc.terminate()
                    self.proc.wait(timeout=15)
            self.thread.join(timeout=5)
            self.log.close()

    def publish():
        summary = {}
        for name in ('clean', 'detailed'):
            values = [trial[name]['pure_seconds'] for trial in report['trials'] if name in trial]
            if values:
                median = statistics.median(values)
                summary[name] = {'samples_seconds': values, 'median_seconds': median,
                                 'min_seconds': min(values), 'max_seconds': max(values),
                                 'median_output_frame_ms': median / frames * 1000}
        if len(summary) == 2:
            summary['detailed_overhead_ratio_of_medians'] = (
                summary['detailed']['median_seconds'] / summary['clean']['median_seconds'] - 1)
            summary['paired_overhead_ratios'] = [
                trial['detailed']['pure_seconds'] / trial['clean']['pure_seconds'] - 1
                for trial in report['trials'] if 'clean' in trial and 'detailed' in trial]
        report['summary'] = summary
        (args.out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')

    workers = {}
    try:
        for name in ('clean', 'detailed'):
            worker = workers[name] = Worker(name)
            warmup = worker.run('warmup')
            report['initialization'][name] = {
                'process_to_ready_seconds': worker.startup,
                'first_request': warmup,
                'total_seconds': worker.startup + warmup['prepare_and_pure_wall_seconds'],
            }
            publish()
        for pair in range(3):
            order = ['clean', 'detailed'] if pair % 2 == 0 else ['detailed', 'clean']
            trial = {'pair': pair + 1, 'order': order}
            report['trials'].append(trial)
            for name in order:
                trial[name] = workers[name].run(f'pair_{pair + 1}')
                publish()
        report['complete'] = True
        report['postrun_hashes'] = {key: sha(getattr(args, key))
                                   for key in ('native', 'config', 'slots', 'golden')}
        assert report['hashes'] == report['postrun_hashes'], 'Input or binary changed during benchmark'
        publish()
    finally:
        for worker in workers.values():
            worker.close()


if __name__ == '__main__':
    main()
