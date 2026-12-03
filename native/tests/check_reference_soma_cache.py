"""Check strict SOMA cache provenance using a native warm retarget driver."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

import numpy as np


def request(args, work, name, extra, env, motion=None):
    output = work / name / 'soma_reference.npz'
    output.parent.mkdir()
    argv = ['--config', str(args.config), '--slots', str(args.slots),
            '--max-frames', '2', '--out', str(output)]
    if motion is not None:
        argv.extend(('--data', str(motion), '--seq-key', motion.stem))
    job = {'id': name, 'argv': argv, 'extra': extra}
    completed = subprocess.run(
        [args.binary, args.root], cwd=args.root, env=env, input=json.dumps(job) + '\n',
        text=True, capture_output=True, timeout=120, check=True,
    )
    prefix = '__UMR_BENCH_DONE__'
    messages = [line[len(prefix):] for line in completed.stdout.splitlines()
                if line.startswith(prefix)]
    if len(messages) != 1:
        raise AssertionError(completed.stdout + completed.stderr)
    return json.loads(messages[0]), output


def check(args, work):
    assets = work / 'assets'
    assets.mkdir()
    rig = assets / 'SOMA_neutral.npz'
    shutil.copyfile(args.assets / rig.name, rig)
    env = dict(os.environ, UMR_SOMA_ASSETS_PATH=str(assets))
    cache = work / 'soma.npycache'
    capture = {'reference_source_cache_output': str(cache)}
    captured, _ = request(args, work, 'capture', capture, env)
    if captured['code']:
        raise AssertionError(captured)
    read = {'source_feature_cache': str(cache)}
    replayed, output = request(args, work, 'replay', read, env)
    if replayed['code'] or not output.is_file():
        raise AssertionError(replayed)

    # Add a harmless member so geometry/labels remain the same while file bytes change.
    with np.load(rig, allow_pickle=True) as archive:
        arrays = {key: archive[key] for key in archive.files}
    np.savez(rig, **arrays, reference_sha256_test=np.array([1]))
    stale, output = request(args, work, 'changed_rig', read, env)
    if 'reference_assets_sha256' not in stale.get('error', '') or output.exists():
        raise AssertionError(stale)

    if args.identity_motion is not None:
        unsupported = work / 'identity.npycache'
        failure, output = request(
            args, work, 'identity', {'reference_source_cache_output': str(unsupported)},
            env, args.identity_motion,
        )
        if ('does not support SOMA MHR identity sources' not in failure.get('error', '')
                or output.exists() or unsupported.exists()):
            raise AssertionError(failure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('binary', 'root', 'config', 'slots', 'assets'):
        parser.add_argument('--' + name, type=lambda path: Path(path).resolve(), required=True)
    parser.add_argument('--identity-motion', type=lambda path: Path(path).resolve(),
                        help='Optional BONES-SEED BVH with a resolvable identity sidecar')
    with TemporaryDirectory() as directory:
        check(parser.parse_args(), Path(directory))
    print('SOMA reference cache provenance checks passed.')
