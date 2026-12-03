"""Offline parent-only SIGINT gate for the opt-in threaded source executor."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def check(args):
    args.work.mkdir(parents=True, exist_ok=False)
    settings = json.loads(args.batch.read_text())
    settings['batch'].update(source_executor='thread', cpu_executor=args.consumer,
                             workers=1, max_inflight_tasks=1,
                             output_root=str(args.work / 'output'),
                             temp_config_root=str(args.work / 'configs'))
    settings['retarget'].update(source_feature_workers_per_gpu=1,
                                source_feature_cache_root=str(args.work / 'cache'))
    settings['motion']['max_frames'] = 0
    settings['batch'].pop('normal_jacobian_backend', None)
    settings['batch'].pop('normal_jacobian_cubin', None)
    batch = args.work / 'batch.json'
    batch.write_text(json.dumps(settings, indent=2))
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
               MKL_NUM_THREADS='1', VECLIB_MAXIMUM_THREADS='1', BLIS_NUM_THREADS='1',
               CUDA_VISIBLE_DEVICES='0')
    with (args.work / 'run.log').open('w') as log:
        process = subprocess.Popen([args.binary, 'batch', '--root', args.root,
                                    '--config', args.config, '--batch-config', batch],
                                   env=env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + 180
            # Consumer log creation proves the first full source was admitted.
            while not list((args.work / 'configs').rglob('*.worker.log')):
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Did not reach first consumer')
                time.sleep(.01)
            os.kill(process.pid, signal.SIGINT)
            code = process.wait(timeout=120)
            rows = subprocess.check_output(['ps', '-eo', 'pid,pgid,stat'], text=True)
            active = [line.strip() for line in rows.splitlines()[1:]
                      if int(line.split()[1]) == process.pid and not line.split()[2].startswith('Z')]
            cache = list((args.work / 'cache').glob('*'))
            outputs = list((args.work / 'output').rglob('*.npz'))
            summaries = list((args.work / 'output').rglob('batch_summary.json'))
            workers = list((args.work / 'configs').rglob('*.worker.log'))
            report = dict(consumer=args.consumer, exit_code=code, active_children=active,
                          cache_files=list(map(str, cache)), outputs=list(map(str, outputs)),
                          summaries=list(map(str, summaries)), started_consumers=len(workers))
            (args.work / 'report.json').write_text(json.dumps(report, indent=2))
            if code != -signal.SIGINT or active or cache or summaries or len(workers) != 1:
                raise AssertionError(report)
            if args.consumer == 'thread' and outputs:
                raise AssertionError(report)
            print(json.dumps(report), flush=True)
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('binary', 'root', 'config', 'batch', 'work'):
        parser.add_argument('--' + key, type=lambda p: Path(p).resolve(), required=True)
    parser.add_argument('--consumer', choices=('process', 'thread'), required=True)
    check(parser.parse_args())
