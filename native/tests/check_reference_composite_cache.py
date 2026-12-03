"""Verify exact-source caching with a private same-path edit to a racket trajectory."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from uuid import uuid4

import numpy as np

from check_reference_source_cache import run_request


def check(args, work):
    config = json.loads(args.config.read_text())
    racket = config['solver']['body_segment']['composite_racket']
    if not racket.get('enabled'):
        raise ValueError('Expected an enabled composite racket fixture')
    for key in ('source_tpose_npz', 'tpose_npz', 'trajectory_npz'):
        original = Path(racket[key])
        if not original.is_absolute():
            local = args.config.parent / original
            original = local if local.exists() else args.root / original
        private = work / (key + '.npz')
        shutil.copyfile(original, private)
        racket[key] = str(private)
    cfg = work / 'config.json'
    cfg.write_text(json.dumps(config))
    cache = work / 'source.npycache'
    token = 'racket_cache_regression_' + uuid4().hex
    xml = None

    def request(name, extra):
        out = work / name / (token + '.npz')
        out.parent.mkdir()
        argv = ['--config', str(cfg), '--slots', str(args.slots),
                '--max-frames', '2', '--out', str(out)]
        return run_request(args.binary, args.root, {'id': name, 'argv': argv, 'extra': extra}), out

    try:
        captured, _ = request('capture', {'reference_source_cache_output': str(cache)})
        if captured['code']:
            raise AssertionError(captured)
        members = json.loads((cache / 'manifest.json').read_text())['arrays']
        hashes = json.loads(str(np.load(cache / members['reference_assets_sha256']).item()))
        for key in ('source_tpose_npz', 'tpose_npz', 'trajectory_npz'):
            path = Path(racket[key])
            assert hashes[str(path)] == hashlib.sha256(path.read_bytes()).hexdigest(), path

        read = {'source_feature_cache': str(cache)}
        replay, out = request('replay', read)
        if replay['code']:
            raise AssertionError(replay)
        with np.load(out, allow_pickle=True) as output:
            candidate = Path(str(output['robot_xml'].item()))
            if candidate.name == token + '.floating_mjcf.xml':
                xml = candidate
        trajectory = Path(racket['trajectory_npz'])
        with np.load(trajectory, allow_pickle=True) as archive:
            changed = {key: archive[key] for key in archive.files}
        transforms = changed['mesh_world_transforms']
        transforms[:, 0, 3] += .125
        np.savez(trajectory, **changed)
        rejected, out = request('changed_trajectory', read)
        if 'reference_assets_sha256' not in rejected.get('error', '') or out.exists():
            raise AssertionError(rejected)
    finally:
        if xml is not None:
            xml.unlink(missing_ok=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('binary', 'root', 'config', 'slots'):
        parser.add_argument('--' + name, type=lambda value: Path(value).resolve(), required=True)
    with TemporaryDirectory() as temp:
        check(parser.parse_args(), Path(temp).resolve())
    print('Composite cache asset hashes and stale trajectory rejection passed.')
