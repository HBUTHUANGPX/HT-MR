"""Prepare full LAFAN1 G1 workloads and uninstrumented frozen Python references.

Place the selected upstream BVHs in WORK/raw before running. Converted motions
and golden results stay in WORK. The previously benchmarked dance input is reused.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

import numpy as np

from measure_parallel_backends import (
    artifact_hash, compare_output, publish_json, sha256, single_thread_environment, validate_jobs,
)
from prepare_full_reference_cache import build_cache


def progress(message):
    """Keep producing durable manifests if an attached terminal disappears."""
    try:
        print(message, flush=True)
    except BrokenPipeError:
        sink = os.open(os.devnull, os.O_WRONLY)
        try:
            os.dup2(sink, sys.stdout.fileno())
        finally:
            os.close(sink)


CLIPS = {
    'dance1_subject2': 3945,
    'push1_subject2': 3066,
    'fallAndGetUp3_subject1': 3066,
    'multipleActions1_subject4': 4587,
    'ground1_subject1': 4742,
    'walk4_subject1': 4918,
    'run1_subject2': 7135,
    'jumps1_subject2': 7334,
}


def verify_golden(path, frames):
    with np.load(path, allow_pickle=True) as arrays:
        if len(arrays['qpos']) != frames or len(arrays.files) != 12:
            raise ValueError(f'{path}: unexpected output schema or frame count')


def prepare_reference_snapshot(args, job, work, environment):
    clip = job['id']
    destination = args.source_caches / f'{clip}.npycache'
    receipt = work / 'logs' / f'{clip}.snapshot.json'
    if destination.is_dir() and receipt.is_file():
        saved = json.loads(receipt.read_text())
        if saved['inputs'] != job['sha256'] or saved['sha256'] != artifact_hash(destination):
            raise ValueError(f'{clip}: previous snapshot differs from its frozen inputs')
        return destination, saved
    destination.parent.mkdir(parents=True, exist_ok=True)
    # Per-clip scratch is reclaimed after the exact snapshot and provenance are published.
    with TemporaryDirectory(dir=destination.parent, prefix=f'.{clip}-') as temporary:
        staging = Path(temporary)
        audit = staging / 'audit.npz'
        frozen_output = staging / Path(job['golden']).name
        common = [args.converter, 'retarget', '--root', args.root, '--config', job['config'],
                  '--slots', job['slots'], '--out', frozen_output]
        with (work / 'logs' / f'{clip}.audit.log').open('w') as log:
            subprocess.run(common, env=dict(environment, UMR_SOURCE_FEATURE_AUDIT=str(audit)),
                           check=True, cwd=args.root, stdout=log, stderr=subprocess.STDOUT)
        result = compare_output(job['golden'], frozen_output)
        if not result['exact']:
            raise ValueError(f'{clip}: frozen full-source result differs from original Python')
        metadata_cache = staging / 'metadata.npycache'
        command = [args.converter, 'prepare-source-cache', '--root', args.root, '--config', job['config'],
                   '--slots', job['slots'], '--source-feature-cache', metadata_cache]
        with (work / 'logs' / f'{clip}.cache.log').open('w') as log:
            subprocess.run(command, check=True, env=environment, cwd=args.root, stdout=log,
                           stderr=subprocess.STDOUT)
        rebuilt = staging / 'reference.npycache'
        build_cache(audit, metadata_cache, rebuilt, job['frames'])
        snapshot_hash = artifact_hash(rebuilt)
        if destination.exists():
            if artifact_hash(destination) != snapshot_hash:
                raise ValueError(f'{clip}: previous immutable snapshot differs from replay')
        else:
            rebuilt.rename(destination)
        saved = {'sha256': snapshot_hash, 'audit_sha256': sha256(audit),
                 'metadata_cache_sha256': artifact_hash(metadata_cache),
                 'frozen_result_sha256': sha256(frozen_output),
                 'frozen_result_matches_original_python': True,
                 'intermediate_audits_retained': False, 'inputs': dict(job['sha256'])}
        publish_json(receipt, saved)
    return destination, saved


def prepare(args):
    work = args.work.resolve()
    for name in ('raw', 'motions', 'configs', 'golden', 'logs'):
        (work / name).mkdir(parents=True, exist_ok=True)
    reference = args.root / 'scripts/retarget_smpl_to_humanoid_surface_vector.py'
    protocol = json.loads(args.config.read_text())
    source_model = Path(protocol['smplx_model_dir']) / 'SMPLX_NEUTRAL.npz'
    assets = {
        'converter': args.converter, 'baseline_config': args.config, 'slots': args.slots,
        'robot_xml': Path(protocol['robot']['xml']), 'source_model': source_model,
        'conversion_model': args.conversion_model / 'smplx' / 'SMPLX_NEUTRAL.npz',
        'shared_binding': Path(protocol['correspondence']['shared_smplx_template']['surface_binding']),
    }
    environment = single_thread_environment()
    manifest = {
        'dataset': 'https://github.com/ubisoft/ubisoft-laforge-animation-dataset',
        'upstream_lfs_sha256': 'ea918082b500a5d158e9d3aa39039df04cd42e25f5c02fe8f7e88e8e9365a977',
        'oracle': {'path': str(reference), 'sha256': sha256(reference), 'python': str(args.python)},
        'artifact_root': str(work),
        'parity_rule': 'Identical field sets, dtypes, shapes, ordinary array bytes and object values. Match the golden output basename so robot_xml is identical.',
        'assets': {key: {'path': str(path), 'sha256': sha256(path)} for key, path in assets.items()},
        'jobs': [],
    }

    clips = CLIPS
    expected_bvhs = {}
    if args.clip_list:
        downloaded = json.loads(args.clip_list.read_text())
        if downloaded['archive_sha256'] != manifest['upstream_lfs_sha256']:
            raise ValueError('Downloaded clips describe a different upstream archive')
        clips = {entry['id']: entry['frames'] for entry in downloaded['clips']}
        expected_bvhs = {entry['id']: entry['bvh_sha256'] for entry in downloaded['clips']}
        if len(clips) != len(downloaded['clips']) or any(not re.fullmatch(r'[A-Za-z0-9_-]+', clip)
                                                        for clip in clips):
            raise ValueError('Unsafe or duplicate downloaded clip IDs')
    if 'dance1_subject2' in clips and not all((args.dance_bvh, args.dance_motion, args.dance_golden)):
        raise ValueError('The original dance sample requires its pinned input and golden paths')
    if args.full_snapshots:
        if args.source_caches is None:
            raise ValueError('--full-snapshots requires --source-caches')
        manifest['source_cache_protocol'] = (
            'Frozen native full-source audit, exact against the original Python result. '
            'Transient audit and ordinary metadata cache are retired after snapshot publication.'
        )

    def prepare_clip(clip, count):
        dance = clip == 'dance1_subject2'
        raw = args.dance_bvh if dance else work / 'raw' / f'{clip}.bvh'
        declared = re.search(rb'^Frames:\s*(\d+)', raw.read_bytes(), re.MULTILINE)
        if not declared or int(declared[1]) != count:
            raise ValueError(f'{raw}: expected {count} upstream frames')
        if clip in expected_bvhs and sha256(raw) != expected_bvhs[clip]:
            raise ValueError(f'{raw}: downloaded BVH hash changed')
        motion = args.dance_motion if dance else work / 'motions' / f'{clip}.npz'
        if not motion.exists():
            argv = [args.converter, 'convert-lafan', '--bvh-file', raw, '--model-path',
                    args.conversion_model, '--model-type', 'smplx', '--out', motion]
            with (work / 'logs' / f'{clip}.convert.log').open('w') as log:
                subprocess.run(argv, check=True, env=environment, stdout=log, stderr=subprocess.STDOUT)
        with np.load(motion, allow_pickle=False) as arrays:
            if len(arrays['poses']) != count or len(arrays['trans']) != count:
                raise ValueError(f'{motion}: frame count differs from upstream BVH')
        config = args.config if dance else work / 'configs' / f'{clip}.json'
        if not dance:
            publish_json(config, {**protocol, 'motion': {**protocol['motion'],
                                                        'data': str(motion), 'seq_key': motion.stem}})
        golden = args.dance_golden if dance else work / 'golden' / f'{clip}.npz'
        if not golden.exists():
            with TemporaryDirectory(dir=golden.parent) as temporary:
                staged = Path(temporary) / golden.name
                argv = [args.python, reference, '--config', config, '--slots', args.slots, '--out', staged]
                with (work / 'logs' / f'{clip}.python.log').open('w') as log:
                    subprocess.run(argv, check=True, env=environment, cwd=args.root, stdout=log,
                                   stderr=subprocess.STDOUT)
                verify_golden(staged, count)
                staged.replace(golden)
        verify_golden(golden, count)
        job = {
            'id': clip, 'robot': 'unitree_g1', 'input_paths': {'bvh': str(raw), 'motion': str(motion)},
            'config': str(config), 'slots': str(args.slots), 'frames': count,
            'golden': str(golden), 'sha256': {name: sha256(path) for name, path in
                {'bvh': raw, 'motion': motion, 'config': config, 'slots': args.slots, 'golden': golden}.items()},
        }
        if args.full_snapshots:
            cache, receipt = prepare_reference_snapshot(args, job, work, environment)
            job.update(source_feature_cache=str(cache), source_snapshot=receipt)
            job['sha256']['source_feature_cache'] = receipt['sha256']
        elif args.source_caches:
            cache = (args.dance_source_cache if dance and args.dance_source_cache
                     else args.source_caches / f'{clip}.npycache')
            timing_log = work / 'logs' / f'{clip}.cache.log'
            if not cache.is_dir():
                cache.parent.mkdir(parents=True, exist_ok=True)
                command = [args.converter, 'prepare-source-cache', '--root', args.root,
                           '--config', config, '--slots', args.slots, '--source-feature-cache', cache]
                start = time.perf_counter()
                with timing_log.open('w') as log:
                    subprocess.run(command, check=True, env=environment, cwd=args.root,
                                   stdout=log, stderr=subprocess.STDOUT)
                    log.write(f'real {time.perf_counter() - start:.6f}\n')
            metadata = json.loads((cache / 'manifest.json').read_text())
            frames = np.load(cache / metadata['arrays']['frame_ids'], mmap_mode='r')
            if len(frames) != count:
                raise ValueError(f'{cache}: source cache frame count differs from the full motion')
            job['source_feature_cache'] = str(cache)
            job['sha256']['source_feature_cache'] = artifact_hash(cache)
            if timing_log.is_file():
                match = re.search(r'^real ([0-9.]+)$', timing_log.read_text(), re.MULTILINE)
                if match:
                    job['source_preparation_seconds'] = float(match[1])
        return job

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(prepare_clip, clip, count): clip for clip, count in clips.items()}
        for future in as_completed(futures):
            clip = futures[future]
            try:
                manifest['jobs'].append(future.result())
            except Exception as err:
                manifest.setdefault('failures', {})[clip] = str(err)
            manifest['jobs'].sort(key=lambda job: tuple(clips).index(job['id']))
            publish_json(work / 'manifest.json', manifest)
            progress(f'{clip}: {manifest.get("failures", {}).get(clip, "ready")}')
    if manifest.get('failures'):
        raise SystemExit(1)
    if args.base_manifest:
        base = json.loads(args.base_manifest.read_text())
        for key in ('oracle', 'assets', 'upstream_lfs_sha256'):
            if base[key] != manifest[key]:
                raise ValueError(f'Extended workload {key} differs from the original workload')
        combined = {**base, 'extension': str(work / 'manifest.json'),
                    'jobs': base['jobs'] + manifest['jobs']}
        validate_jobs(combined, minimum=len(combined['jobs']))
        publish_json(work / 'combined_manifest.json', combined)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('work', 'root', 'python', 'converter', 'conversion-model', 'config', 'slots'):
        parser.add_argument(f'--{option}', required=True, type=Path)
    for option in ('dance-bvh', 'dance-motion', 'dance-golden'):
        parser.add_argument(f'--{option}', type=Path)
    parser.add_argument('--clip-list', type=Path, help='Downloaded clip index instead of the original eight')
    parser.add_argument('--base-manifest', type=Path, help='Append prepared clips to an existing workload')
    parser.add_argument('--full-snapshots', action='store_true', help='Prepare and validate exact full-source cache snapshots')
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--source-caches', type=Path, help='Prepare or reuse immutable NPY source caches')
    parser.add_argument('--dance-source-cache', type=Path, help='Reuse an existing dance cache')
    prepare(parser.parse_args())
