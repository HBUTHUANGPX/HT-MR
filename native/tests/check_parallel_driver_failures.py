"""Run bounded two-frame failure/recovery checks against the CUDA parallel driver."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
from uuid import uuid4

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/benchmarks/native_workflow'))
from measure_parallel_backends import Driver, compare_output


def check(condition, detail):
    if not condition:
        raise AssertionError(detail)


def run(args, work):
    token = 'parallel_driver_regression_' + uuid4().hex
    basename = token + '.npz'
    driver = Driver(args.binary, args.root, work / 'driver.log', args.timeout)
    generated_xml = None

    def job(name):
        directory = work / name
        directory.mkdir(exist_ok=True)
        return {'id': name, 'argv': ['--config', str(args.config), '--slots', str(args.slots),
                                     '--max-frames', '2', '--out', str(directory / basename)]}

    def submit(jobs, **options):
        return driver.submit({'jobs': jobs, 'workers': len(jobs), **options},
                             '__UMR_PARALLEL_DONE__')

    def verify(report, codes):
        check([r['code'] for r in report.get('jobs', [])] == codes, report)

    try:
        check('error' in submit([{'id': 'missing-argv'}]), 'malformed job accepted')
        invalid = [{'id': name, 'argv': ['--invalid-argument']} for name in ('bad1', 'bad2')]
        verify(submit(invalid), [1, 1])

        prepare = job('prepare')
        prepare['argv'].append('--prepare-source-cache-only')
        mixed = submit([prepare, job('reference')])
        verify(mixed, [1, 0])
        check('prepare-only' in mixed['jobs'][0].get('error', ''), mixed)
        reference = work / 'reference' / basename
        with np.load(reference, allow_pickle=True) as archive:
            check(len(archive['qpos']) == 2, 'expected two frames')
            candidate = Path(str(archive['robot_xml'].item()))
            if candidate.name == token + '.floating_mjcf.xml':
                generated_xml = candidate

        gpu = {'backend': 'gpu', 'cubin': str(args.cubin)}
        for name in ('gpu_before', 'gpu_after'):
            if name == 'gpu_after':
                bad = submit([job('missing_cubin')], backend='gpu', cubin=str(work / 'missing.cubin'))
                check('error' in bad, bad)
            result = submit([job(name)], **gpu)
            verify(result, [0])
            check(all(result.get('gpu', {}).get(key, 0) > 0 for key in
                      ('requests', 'batches', 'slots')), result)
            difference = compare_output(reference, work / name / basename)
            check(difference['exact'], difference)
            print(name, result['gpu'], flush=True)

        for streams in (0, 65):
            rejected = submit([job(f'invalid_streams_{streams}')], **gpu, streams=streams)
            check('error' in rejected, rejected)
        def slice_job(prefix, start):
            entry = job(f'{prefix}_{start}')
            entry['argv'].extend(['--start', str(start)])
            return entry

        starts = (0, 2, 4, 6)
        references = [slice_job('slice_reference', start) for start in starts]
        verify(submit(references, backend='cpu'), [0] * len(references))
        expected_work = None
        for streams in (1, 2, 4):
            entries = [slice_job(f'streams_{streams}', start) for start in starts]
            result = submit(entries, **gpu, streams=streams, batch_size=2, wait_us=0)
            verify(result, [0] * len(entries))
            counts = result.get('gpu', {})
            work_done = (counts.get('requests', 0), counts.get('slots', 0))
            check(all(work_done) and 0 < counts.get('batches', 0) <= work_done[0], result)
            for field, total in [('per_stream_batches', 'batches'), ('per_stream_requests', 'requests')]:
                lanes = counts.get(field, [])
                check(len(lanes) == streams and sum(lanes) == counts[total], counts)
                check(sum(value > 0 for value in lanes) >= min(streams, 2), counts)
            if expected_work is None:
                expected_work = work_done
            check(work_done == expected_work, ('lost or duplicate GPU work', result))
            for cpu, entry, start in zip(references, entries, starts):
                expected = work / cpu['id'] / basename
                with np.load(expected, allow_pickle=True) as archive:
                    check(archive['frame_ids'].tolist() == [start, start + 1], 'unexpected slice')
                difference = compare_output(expected, work / entry['id'] / basename)
                check(difference['exact'], difference)
            print('streams', streams, counts, flush=True)

        for phase in ('go', 'release'):
            with TemporaryDirectory(dir=work) as location:
                markers = {name: Path(location) / name for name in ('ready', 'go', 'end', 'release')}
                entry = job('timeout_' + phase)
                entry.update({key + '_path': str(path) for key, path in markers.items()})
                entry['barrier_timeout_ms'] = 500
                with ThreadPoolExecutor(max_workers=1) as pool:
                    future = pool.submit(submit, [entry])
                    if phase == 'release':
                        deadline = time.monotonic() + args.timeout
                        while not markers['ready'].exists() and not future.done() and time.monotonic() < deadline:
                            time.sleep(.005)
                        check(markers['ready'].exists(), 'ready marker missing')
                        markers['go'].touch()
                    result = future.result(timeout=args.timeout)
                verify(result, [1])
                check('timed out' in result['jobs'][0]['error'], result)
                check(markers['end'].exists() == (phase == 'release'), markers)
                check(not (work / entry['id'] / basename).exists(), 'published after timeout')
        recovered = submit([job('after_timeout')])
        verify(recovered, [0])
        check(compare_output(reference, work / 'after_timeout' / basename)['exact'], recovered)
    finally:
        driver.close()
        if generated_xml is not None:
            generated_xml.unlink(missing_ok=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('binary', 'root', 'config', 'slots', 'cubin'):
        parser.add_argument('--' + key, required=True, type=lambda path: Path(path).resolve())
    parser.add_argument('--timeout', type=float, default=90)
    options = parser.parse_args()
    with TemporaryDirectory() as temp:
        run(options, Path(temp))
    print('Parallel driver failure and recovery checks passed.')
