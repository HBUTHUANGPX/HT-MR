"""Four-frame failure -> A -> A persistent native pipeline-worker regression.

This is a correctness/protocol probe, not a full-motion or speed benchmark.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import queue
import re
import signal
import subprocess
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/benchmarks/native_workflow'))
from measure_parallel_backends import benchmark_environment, compare_output, publish_json, sha256
from measure_production_parallel import audit_source_batches


def check_fresh_profiles(profiles):
    if len(profiles) != 3 or any(not isinstance(profile, dict) for profile in profiles):
        return False
    bad, first, second = profiles
    if bad.get('status') != 'failed' or bad.get('stages') != {}:
        return False
    if first.get('status') != 'ok' or second.get('status') != 'ok':
        return False
    counts = [{key: value.get('calls') for key, value in profile.get('stages', {}).items()}
              for profile in (first, second)]
    return (counts[0] == counts[1] and all(counts[0].get(key) == 1 for key in
            ('source_motion_with_D2H', 'trajectory_solve_and_selection', 'result_write')))


class Worker:
    def __init__(self, native, root, log, timeout):
        self.log = log.open('w')
        self.timeout = timeout
        environment = benchmark_environment({'name': 'pipeline-recovery'})
        environment['UMR_BATCH_PROFILE'] = '1'
        self.process = subprocess.Popen([str(native), 'pipeline-worker', '--root', str(root)],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, bufsize=1,
                                        start_new_session=True, env=environment)
        self.lines = queue.Queue()
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def _read(self):
        try:
            for line in self.process.stdout:
                self.log.write(line)
                self.log.flush()
                self.lines.put(line.rstrip('\n'))
        finally:
            self.lines.put(None)

    def request(self, identity, argv):
        self.process.stdin.write(json.dumps({'id': identity, 'argv': argv}) + '\n')
        self.process.stdin.flush()
        deadline = time.monotonic() + self.timeout
        lines, profiles = [], []
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f'pipeline-worker task {identity} timed out')
            try:
                line = self.lines.get(timeout=remaining)
            except queue.Empty as error:
                raise TimeoutError(f'pipeline-worker task {identity} timed out') from error
            if line is None:
                raise RuntimeError(f'pipeline-worker exited before reply for {identity}')
            if line.startswith('__UMR_WORKER_DONE__'):
                reply = json.loads(line[len('__UMR_WORKER_DONE__'):])
                if reply.get('id') != identity:
                    raise RuntimeError(f'Unexpected task reply: {reply!r}')
                return {'id': identity, 'reply': reply, 'lines': lines, 'profiles': profiles}
            if line.startswith('__UMR_STAGE_PROFILE__'):
                profiles.append(json.loads(line[len('__UMR_STAGE_PROFILE__'):]))
            else:
                lines.append(line)

    def close(self):
        try:
            self.process.stdin.close()
            code = self.process.wait(timeout=10)
        except (BrokenPipeError, subprocess.TimeoutExpired):
            self.kill()
            raise RuntimeError('pipeline-worker failed graceful shutdown')
        finally:
            self.reader.join(timeout=10)
            self.log.close()
        return code

    def kill(self):
        if self.process.poll() is None:
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.process.wait()
        self.reader.join(timeout=10)
        if not self.log.closed:
            self.log.close()


def merge(left, right):
    result = copy.deepcopy(left)
    for key, value in right.items():
        result[key] = merge(result[key], value) if isinstance(value, dict) and isinstance(result.get(key), dict) else copy.deepcopy(value)
    return result


def run(args):
    data = json.loads((args.work / 'golden_manifest.json').read_text())
    if sha256(data['source_manifest']) != data['source_manifest_sha256']:
        raise ValueError('Source manifest changed')
    source = json.loads(Path(data['source_manifest']).read_text())
    identity = data['jobs'][0]['id']
    job = next(item for item in source['jobs'] if item['id'] == identity)
    motion = Path(job['input_paths']['motion'])
    slots = Path(job['slots'])
    if sha256(motion) != job['sha256']['motion'] or sha256(slots) != job['sha256']['slots']:
        raise ValueError('Frozen source motion or slots changed')
    robot = json.loads((args.work / 'robot_config.json').read_text())
    base = json.loads((args.work / 'batch_base.json').read_text())
    config = merge(robot, {key: value for key, value in base.items() if key not in ('batch', 'motion')})
    requested = config.get('retarget', {}).get('smplx_batch_size')
    maximum = config.get('retarget', {}).get('smplx_batch_size_max')
    base_batch = config.get('solver', {}).get('batch_size', 32)
    if requested != 120 or maximum != 120:
        raise ValueError('Probe requires unchanged original source batch120')
    args.out.mkdir(parents=True, exist_ok=False)
    config_path = args.out / 'robot_config.json'
    publish_json(config_path, config)
    basename = Path(data['jobs'][0]['production_output']).name
    outputs = [args.out / name / basename for name in ('first', 'repeat')]
    for output in outputs:
        output.parent.mkdir()
    report = {'accepted': False, 'scope': 'four-frame failure -> A -> A recovery; not full trajectory',
              'frames': 4, 'source': str(motion), 'slots': str(slots), 'requests': []}
    worker = None
    old_handlers = {}
    def interrupt(signum, _frame):
        raise InterruptedError(f'Interrupted by signal {signum}')
    for sig in (signal.SIGINT, signal.SIGTERM):
        old_handlers[sig] = signal.signal(sig, interrupt)
    try:
        worker = Worker(args.native, args.root, args.out / 'worker.log', args.timeout)
        report['pid'] = worker.process.pid
        report['requests'].append(worker.request(1, ['--invalid-pipeline-recovery-flag']))
        for task, output in zip((2, 3), outputs):
            argv = ['--config', str(config_path), '--data', str(motion), '--slots', str(slots),
                    '--seq-key', motion.stem, '--seq-index', '0', '--start', '0', '--end', '-1',
                    '--stride', '1', '--max-frames', '4', '--out', str(output)]
            report['requests'].append(worker.request(task, argv))
        report['shutdown_code'] = worker.close()
        codes = [item['reply'].get('code') for item in report['requests']]
        report['codes_exact'] = codes[0] != 0 and codes[1:] == [0, 0]
        profiles = [item['profiles'][0] if len(item['profiles']) == 1 else None for item in report['requests']]
        report['profiles_fresh'] = check_fresh_profiles(profiles)
        execution = []
        for request in report['requests']:
            values = [re.fullmatch(r'\[PipelineWorker\] pid=([0-9]+) thread=(\S+) task=([0-9]+) start', line)
                      for line in request['lines'] if line.startswith('[PipelineWorker] ')]
            execution.append(bool(len(values) == 1 and values[0]
                                  and int(values[0][1]) == worker.process.pid
                                  and int(values[0][3]) == request['id']))
        report['persistent_pid_exact'] = all(execution)
        report['source_batch_audits'] = [audit_source_batches(
            {'source_batch_audit': [{'motion': str(motion), 'lines': [line for line in request['lines']
                                      if line.startswith('[SurfaceRetarget][SMPLXBatch] ')]}]},
            {str(motion): 4}, requested, maximum, device=args.source_device, base_batch=base_batch)
            for request in report['requests'][1:]]
        report['parity'] = compare_output(outputs[0], outputs[1])
        report['output_files_exact'] = all(set(output.parent.iterdir()) == {output} for output in outputs)
        import numpy as np
        with np.load(outputs[0], allow_pickle=True) as output:
            report['four_frames_exact'] = len(output['qpos']) == 4 and output['frame_ids'].tolist() == [0, 1, 2, 3]
        report['accepted'] = (report['codes_exact'] and report['profiles_fresh']
                              and report['persistent_pid_exact'] and report['shutdown_code'] == 0
                              and all(item['exact'] for item in report['source_batch_audits'])
                              and report['parity']['exact'] and len(report['parity']['fields']) == 12
                              and report['output_files_exact'] and report['four_frames_exact'])
    except BaseException as error:
        report['error'] = repr(error)
        raise
    finally:
        if worker:
            worker.kill()
            report['final_process_code'] = worker.process.returncode
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        publish_json(args.out / 'report.json', report)
    if not report['accepted']:
        raise RuntimeError(f'Pipeline recovery gate failed; see {args.out / "report.json"}')
    print(json.dumps({'accepted': True, 'report': str(args.out / 'report.json')}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('native', 'root', 'work', 'out'):
        parser.add_argument('--' + key, required=True, type=lambda value: Path(value).resolve())
    parser.add_argument('--timeout', type=float, default=180)
    parser.add_argument('--source-device', default='cuda:0')
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error('Timeout must be positive')
    run(args)


if __name__ == '__main__':
    main()
