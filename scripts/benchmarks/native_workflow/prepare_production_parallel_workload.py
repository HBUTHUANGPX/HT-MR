"""Prepare a native batch inventory and matching-basename original Python goldens."""
import argparse
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np

from measure_parallel_backends import compare_output, publish_json, sha256, single_thread_environment


def shared_config(jobs, original_root):
    """Accept only differences overridden by both native batch and the golden CLI."""
    baseline = None
    signature = None
    slots = Path(jobs[0]['slots']).resolve()
    slots_hash = sha256(slots)
    for job in jobs:
        source = Path(job['input_paths']['motion']).resolve()
        config_path = Path(job['config'])
        if sha256(config_path) != job['sha256']['config']:
            raise ValueError(f'{job["id"]}: config differs from the frozen manifest')
        if Path(job['slots']).resolve() != slots or job['sha256']['slots'] != slots_hash:
            raise ValueError(f'{job["id"]}: batch requires the same frozen slots')
        config = json.loads(config_path.read_text())
        # Asset paths that batch materializes into each clip config must still
        # resolve against the originating config after robot_config.json moves.
        def normalize(section, key):
            raw = section.get(key)
            if not raw or Path(raw).is_absolute():
                return
            relative = config_path.parent / raw
            use_relative = relative.exists() or raw.startswith('.')
            section[key] = str((relative if use_relative else original_root / raw).resolve())

        normalize(config, 'smplx_model_dir')
        normalize(config, 'soma_usd_path')
        normalize(config['robot'], 'xml')
        correspondence = config.get('correspondence', {})
        normalize(correspondence, 'slots')
        normalize(correspondence.get('train', {}), 'out_dir')
        dataset = correspondence.get('dataset', {})
        normalize(dataset, 'out')
        for model in dataset.get('smpl_models', []):
            normalize(model, 'dir')
        if baseline is None:
            baseline = deepcopy(config)
        motion = config['motion']
        if (Path(motion['data']).resolve() != source or
                motion.get('seq_key') not in (None, '', source.stem) or
                motion.get('seq_index', 0) != 0):
            raise ValueError(f'{job["id"]}: production clip selection differs from the frozen config')
        if any(motion.get(key, default) != default for key, default in
               {'start': 0, 'end': -1, 'stride': 1, 'max_frames': 0}.items()):
            raise ValueError(f'{job["id"]}: expected the whole motion')
        for key in ('data', 'seq_key'):
            motion.pop(key, None)
        # Both workflows supply the destination on the CLI, using the same basename.
        config.get('retarget', {}).pop('out', None)
        current = json.dumps(config, sort_keys=True, separators=(',', ':'))
        if signature is not None and current != signature:
            raise ValueError(f'{job["id"]}: per-clip configuration differs from the shared production config')
        signature = current
    return baseline


def prepare(args):
    source_manifest = args.manifest.resolve(strict=True)
    snapshot = json.loads(source_manifest.read_text())
    jobs = snapshot['jobs']
    if len(jobs) != 8 or {job['robot'] for job in jobs} != {'unitree_g1'}:
        raise ValueError('Expected the eight-motion G1 workload')
    work = args.work.resolve()
    for name in ('golden', 'logs'):
        (work / name).mkdir(parents=True, exist_ok=True)
    baseline = shared_config(jobs, Path(snapshot['oracle']['path']).resolve().parent.parent)
    settings = baseline['motion']
    shared_template = baseline['correspondence']['smpl_name']
    slots = jobs[0]['slots']
    motion_directory = Path(snapshot['artifact_root']) / 'raw'
    if not motion_directory.is_dir():
        raise ValueError(f'Missing inventory folder {motion_directory}')
    motions = [Path(job['input_paths']['motion']).resolve() for job in jobs]
    if any(motion.is_relative_to(motion_directory) for motion in motions):
        raise ValueError('The production inventory folder must not contain the selected motion files')
    if len({motion.stem for motion in motions}) != len(motions):
        raise ValueError('Production output basenames collide')
    baseline['correspondence']['slots'] = slots
    publish_json(work / 'robot_config.json', baseline)
    inventory = {'templates': {shared_template: {'example_motion': str(motions[0])}},
                 'motion_templates': [{'motion': str(motion), 'template': shared_template} for motion in motions]}
    publish_json(work / 'motion_inventory.json', inventory)
    batch_settings = {
        'motion_folder': str(motion_directory), 'patterns': ['*.npz'], 'workers': 1,
        'correspondence_workers': 1, 'retarget_cpu_threads': 1, 'retarget_gpus': '0',
        'reference_source_cache': True, 'skip_existing': False, 'progress_bars': False,
        'cpu_executor': 'process',
    }
    batch = {'batch': batch_settings,
             'motion': {key: settings[key] for key in ('start', 'end', 'stride', 'max_frames')},
             'retarget': {'decoupled_source_preprocess': True, 'source_feature_cache_format': 'npy',
                          'stream_chunk_frames': baseline['retarget']['stream_chunk_frames']}}
    publish_json(work / 'batch_base.json', batch)
    original = Path(snapshot['oracle']['path'])
    if sha256(original) != snapshot['oracle']['sha256']:
        raise ValueError('Original Python source changed')
    original_root = original.parent.parent
    environment = single_thread_environment()

    def prepare_job(job):
        config = Path(job['config'])
        source = Path(job['input_paths']['motion'])
        output = work / 'golden' / f'{source.stem}_{job["robot"]}.npz'
        if not output.is_file():
            with TemporaryDirectory(dir=output.parent) as temporary:
                staged = Path(temporary) / output.name
                command = [snapshot['oracle']['python'], original, '--config', config,
                           '--slots', job['slots'], '--out', staged]
                with (work / 'logs' / f'{job["id"]}.log').open('w') as log:
                    subprocess.run(command, cwd=original_root, env=environment, stdout=log,
                                   stderr=subprocess.STDOUT, check=True)
                verify_goldens(job, staged)
                staged.replace(output)
        verify_goldens(job, output)
        return {'id': job['id'], 'frames': job['frames'], 'golden': str(output), 'sha256': sha256(output),
                'production_output': f'{job["robot"]}/{output.name}'}

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        prepared = list(pool.map(prepare_job, jobs))
    publish_json(work / 'golden_manifest.json', {'jobs': prepared, 'source_manifest': str(source_manifest),
                                                 'source_manifest_sha256': sha256(source_manifest)})
    print(json.dumps({'jobs': len(prepared), 'frames': sum(job['frames'] for job in prepared)}))


def verify_goldens(job, staged):
    comparison = compare_output(job['golden'], staged)
    if any(not result['exact'] for name, result in comparison['fields'].items() if name != 'robot_xml'):
        raise ValueError(f'{staged}: the matching-basename frozen run changed frozen motion fields')
    with np.load(job['golden'], allow_pickle=True) as cached, np.load(staged, allow_pickle=True) as production:
        old_xml = Path(str(cached['robot_xml'].item()))
        new_xml = Path(str(production['robot_xml'].item()))
        if new_xml.name != staged.with_suffix('.floating_mjcf.xml').name:
            raise ValueError(f'{staged}: expected matching-basename XML metadata')
        if sha256(old_xml) != sha256(new_xml):
            raise ValueError(f'{staged}: robot XML asset content changed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', required=True, type=Path)
    parser.add_argument('--work', required=True, type=Path)
    parser.add_argument('--workers', type=int, default=2)
    args = parser.parse_args()
    prepare(args)


if __name__ == '__main__':
    main()
