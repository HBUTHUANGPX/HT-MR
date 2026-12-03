"""Build offline solver snapshots from an independently validated full-source audit."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from measure_parallel_backends import artifact_hash, compare_output, publish_json, sha256


METADATA = ('version', 'source_data', 'source_sequence_key', 'template_name', 'slots_path')
REQUIRED = (
    'source_slots', 'source_slot_normals', 'joints_scaled', 'frame_ids', 'smpl_scale', 'ground_z',
    'source_slot_part_ids', 'selected_slot_ids', 'ground', 'raw_ground', 'ground_weights',
    'self_contact_pair_ids', 'self_contact_distances', 'self_contact_weights', 'self_contact_counts',
    'normal_targets',
)


def build_cache(audit_path, metadata_path, destination, frames):
    with np.load(audit_path, allow_pickle=False) as audit:
        missing = set(REQUIRED) - set(audit.files)
        if missing:
            raise ValueError(f'{audit_path}: missing resolved arrays {sorted(missing)}')
        if len(audit['frame_ids']) != frames or len(audit['normal_targets']) != frames:
            raise ValueError(f'{audit_path}: incomplete frame set')
        metadata = json.loads((metadata_path / 'manifest.json').read_text())['arrays']
        destination.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=destination.parent) as temporary:
            staged = Path(temporary) / 'cache'
            staged.mkdir()
            members = {}
            for index, key in enumerate(dict.fromkeys((*audit.files, *METADATA))):
                name = f'{index:08d}.npy'
                members[key] = name
                if key in audit:
                    values = audit[key]
                else:
                    values = np.load(metadata_path / metadata[key], allow_pickle=False)
                np.save(staged / name, values, allow_pickle=False)
            publish_json(staged / 'manifest.json', {'version': 1, 'arrays': members})
            staged.rename(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', required=True, type=Path)
    parser.add_argument('--out-manifest', required=True, type=Path)
    parser.add_argument('--work', required=True, type=Path)
    parser.add_argument('--only', action='append', default=[])
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    available = []
    for entry in manifest['jobs']:
        clip = entry['id']
        if args.only and clip not in args.only:
            continue
        job = deepcopy(entry)
        work = args.work.resolve()
        audit = work / 'full_source_audit' / f'{clip}.npz'
        normal_cache = Path(job['source_feature_cache'])
        destination = work / 'full_source_caches' / f'{clip}.npycache'
        basename = 'result.npz' if clip == 'dance1_subject2' else f'{clip}.npz'
        frozen_result = work / 'full_source_results' / clip / basename
        parity = compare_output(job['golden'], frozen_result)
        if not parity['exact']:
            fields = [name for name, result in parity['fields'].items() if not result['exact']]
            raise ValueError(f'{clip}: frozen audit execution differs from golden fields {fields}')
        if not destination.exists():
            build_cache(audit, normal_cache, destination, job['frames'])
        job.update(source_feature_cache=str(destination), source_snapshot={
            'audit_path': str(audit), 'audit_sha256': sha256(audit),
            'frozen_result': str(frozen_result), 'frozen_result_sha256': sha256(frozen_result),
            'metadata_cache': str(normal_cache), 'metadata_cache_sha256': job['sha256']['source_feature_cache'],
            'frozen_result_matches_original_python': parity['exact'],
        })
        job['source_snapshot']['legacy_cache_preparation_seconds'] = job.pop('source_preparation_seconds', None)
        job['sha256']['source_feature_cache'] = artifact_hash(destination)
        available.append(job)
        print(f'{clip}: full-source snapshot ready', flush=True)
    manifest['jobs'] = available
    manifest['source_cache_protocol'] = (
        'Resolved arrays captured before the solver in frozen native original full-source mode. '
        'Batch-prepared cache supplies missing nonnumeric metadata and version only. '
        'C begins with prepared snapshots. Frozen audit execution must match all original Python output fields.'
    )
    publish_json(args.out_manifest, manifest)


if __name__ == '__main__':
    main()
