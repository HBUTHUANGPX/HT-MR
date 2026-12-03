"""Verify exact full-source cache capture and replay against the warm native driver."""
import argparse
import io
import zipfile
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from uuid import uuid4

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/benchmarks/native_workflow'))
from measure_parallel_backends import compare_output, single_thread_environment


def run_request(binary, root, job):
    process = subprocess.run([binary, root], cwd=root, env=single_thread_environment(),
                             input=json.dumps(job) + '\n', text=True, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, timeout=120, check=True)
    replies = [line.removeprefix('__UMR_BENCH_DONE__') for line in process.stdout.splitlines()
               if line.startswith('__UMR_BENCH_DONE__')]
    if len(replies) != 1:
        raise RuntimeError(process.stdout)
    return json.loads(replies[0])


def verify(args, work):
    basename = 'reference_cache_regression_' + uuid4().hex
    xml = None
    config = json.loads(args.config.read_text())
    source = Path(config['motion']['data'])
    if not source.is_absolute():
        source = args.config.parent / source
    motion = work / source.name
    shutil.copyfile(source, motion)

    def request(name, extra, data_path=motion):
        directory = work / name
        directory.mkdir(exist_ok=True)
        out = directory / (basename + '.npz')
        job = {'id': name, 'argv': ['--config', str(args.config), '--slots', str(args.slots),
                                    '--data', str(data_path), '--max-frames', '2', '--out', str(out)], 'extra': extra}
        return run_request(args.binary, args.root, job), out

    try:
        report, golden = request('reference', {})
        if report['code']:
            raise RuntimeError(report)
        with np.load(golden, allow_pickle=True) as archive:
            candidate = Path(str(archive['robot_xml'].item()))
            if candidate.name == basename + '.floating_mjcf.xml':
                xml = candidate
        for suffix in ('npz', 'npycache'):
            cache = work / ('source.' + suffix)
            capture = {'reference_source_cache_output': str(cache), 'native_batch_source': True}
            report, output = request('capture_' + suffix, capture)
            if report['code'] or output.exists() or not cache.exists():
                raise RuntimeError(report)
            duplicate, _ = request('repeat_' + suffix, capture)
            if duplicate['code'] == 0 or 'already exists' not in duplicate['error']:
                raise RuntimeError(duplicate)
            read = {'native_batch_source': True, 'source_feature_cache': str(cache)}
            replay, output = request('replay_' + suffix, read)
            if replay['code']:
                raise RuntimeError(replay)
            exact = compare_output(golden, output)
            if not exact['exact']:
                raise AssertionError(exact)
            incompatible, unexpected = request('different_ground_' + suffix, {**read, 'mat_height': 123.})
            if 'reference_source_options' not in incompatible.get('error', '') or unexpected.exists():
                raise AssertionError(incompatible)
            if suffix == 'npycache':
                with np.load(motion, allow_pickle=False) as source_arrays:
                    changed = {key: source_arrays[key] for key in source_arrays.files}
                changed['poses'].flat[0] += .125
                np.savez(motion, **changed)
                stale, unexpected = request('changed_motion', read)
                if 'reference_source_sha256' not in stale.get('error', '') or unexpected.exists():
                    raise AssertionError(stale)
                shutil.copyfile(source, motion)
                members = json.loads((cache / 'manifest.json').read_text())['arrays']
                path = cache / members['reference_world_normals']
                values = np.load(path, allow_pickle=False)
                values.flat[0] += 1
                np.save(path, values)
                rejection, output = request('incompatible', read)
                if ('reference_world_normals' not in rejection.get('error', '') or output.exists()):
                    raise AssertionError(rejection)
                directory_manifest = cache / 'manifest.json'
                incomplete = json.loads(directory_manifest.read_text())
                del incomplete['arrays']['reference_cache_schema']
                directory_manifest.write_text(json.dumps(incomplete))
                rejected, unexpected = request('missing_marker', read)
                if 'missing reference_cache_schema' not in rejected.get('error', '') or unexpected.exists():
                    raise AssertionError(rejected)
        full, output = request('batch_full', {'native_batch_source': True, 'reference_full_source': True})
        if full['code'] or not compare_output(golden, output)['exact']:
            raise AssertionError(full)
        if args.model:
            # A private model copy avoids mutating shared weights. Changing pose
            # correctives leaves the zero-pose template and its binding intact.
            model = work / args.model.name
            shutil.copyfile(args.model, model)
            model_cache = work / 'model.npycache'
            model_options = {'smplx_model_dir': str(model)}
            captured, _ = request('model_capture', {
                **model_options, 'reference_source_cache_output': str(model_cache),
            })
            if captured['code']:
                raise AssertionError(captured)
            read = {**model_options, 'smplx_device': 'cpu', 'source_feature_cache': str(model_cache)}
            replay, replayed = request('device_independent_model_replay', read)
            if replay['code'] or not compare_output(golden, replayed)['exact']:
                raise AssertionError(replay)
            edited_model = work / 'edited_model.npz'
            with zipfile.ZipFile(model) as original, zipfile.ZipFile(edited_model, 'w') as edited:
                for entry in original.infolist():
                    payload = original.read(entry)
                    if entry.filename == 'posedirs.npy':
                        values = np.load(io.BytesIO(payload), allow_pickle=False)
                        values.flat[0] += .125
                        buffer = io.BytesIO()
                        np.save(buffer, values, allow_pickle=False)
                        payload = buffer.getvalue()
                    edited.writestr(entry, payload)
            edited_model.replace(model)
            stale, unexpected = request('changed_smplx_model', read)
            if 'reference_assets_sha256' not in stale.get('error', '') or unexpected.exists():
                raise AssertionError(stale)
        flat = work / 'flat_motion'
        flat.mkdir()
        with np.load(motion, allow_pickle=False) as member:
            for name in ('poses', 'trans', 'betas'):
                np.save(flat / (name + '.npy'), member[name])
        directory_cache = work / 'flat.npycache'
        # The directory name is its selected sequence key.
        options = {'seq_key': flat.name, 'reference_source_cache_output': str(directory_cache)}
        captured, _ = request('flat_capture', options, flat)
        if captured['code']:
            raise AssertionError(captured)
        options = {'seq_key': flat.name, 'source_feature_cache': str(directory_cache)}
        replay, _ = request('flat_replay', options, flat)
        if replay['code']:
            raise AssertionError(replay)
        trans = np.load(flat / 'trans.npy')
        trans.flat[0] += .125
        np.save(flat / 'trans.npy', trans)
        stale, unexpected = request('flat_stale', options, flat)
        if 'reference_source_sha256' not in stale.get('error', '') or unexpected.exists():
            raise AssertionError(stale)
    finally:
        if xml:
            xml.unlink(missing_ok=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('binary', 'root', 'config', 'slots'):
        parser.add_argument('--' + key, required=True, type=lambda path: Path(path).resolve())
    parser.add_argument('--model', type=lambda path: Path(path).resolve(),
                        help='Optional SMPL-X NPZ model for stale-weight and cross-device replay checks')
    with TemporaryDirectory() as tmp:
        verify(parser.parse_args(), Path(tmp))
    print('Exact reference source cache capture/replay checks passed.')
