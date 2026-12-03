#!/usr/bin/env python3
"""Offline integration gate: use an existing batch fixture, no source computation in dry run."""
import argparse
import json
import os
import pathlib
import subprocess
import tempfile

p = argparse.ArgumentParser()
p.add_argument('executable')
p.add_argument('root')
p.add_argument('config')
p.add_argument('batch_config')
a = p.parse_args()
base = json.loads(pathlib.Path(a.batch_config).read_text())
with tempfile.TemporaryDirectory(prefix='umr-independent-check-') as tmp:
    tmp = pathlib.Path(tmp)
    assignments = []
    for mode in ('process', 'thread'):
        cfg = json.loads(json.dumps(base))
        batch = cfg.setdefault('batch', {})
        batch.update(execution_architecture='independent', cpu_executor=mode, workers=3, skip_existing=False)
        for key in ('source_executor', 'reference_source_cache', 'normal_jacobian_backend', 'max_inflight_tasks', 'cache_budget_bytes', 'cache_reservation_bytes'):
            batch.pop(key, None)
        retarget = cfg.setdefault('retarget', {})
        for key in ('decoupled_source_preprocess', 'source_feature_cache_format', 'source_feature_workers_per_gpu', 'source_feature_cache_root'):
            retarget.pop(key, None)
        config = tmp / (mode + '.json')
        config.write_text(json.dumps(cfg))
        out = tmp / mode
        command = [a.executable, 'batch', '--root', a.root, '--config', a.config, '--batch-config', str(config), '--output-root', str(out), '--dry-run']
        inventory = pathlib.Path(a.batch_config).resolve().parent / 'motion_inventory.json'
        if inventory.is_file():
            command += ['--motion-inventory', str(inventory)]
        result = subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        assert result.returncode == 0, result.stdout
        summaries = list(out.rglob('batch_summary.json'))
        assert len(summaries) == 1, summaries
        summary = json.loads(summaries[0].read_text())
        manifest = json.loads((summaries[0].parent / 'pipeline_assignments.json').read_text())
        assert summary['execution_architecture'] == 'independent'
        assert summary['source_feature_feeders'] == 0
        assert summary['decoupled_source_preprocess'] is False
        owned = [w['task_ids'] for w in manifest['workers']]
        assignments.append(owned)
        flat = [i for group in owned for i in group]
        assert len(flat) == len(set(flat)) == summary['pending_task_count']
        assert len(summary['results']) == len(flat)
        assert all(r['status'] == 'dry_run' for r in summary['results'])
        if owned:
            assert max(map(len, owned)) - min(map(len, owned)) <= 1
        for r in summary['results']:
            assert r['task_id'] in owned[r['worker_id']]
        for key, value in (('decoupled_source_preprocess', True),
                           ('source_feature_cache', '/must/not/be/read.npz'),
                           ('reference_source_cache_output', '/must/not/be/written.npz'),
                           ('prepare_source_cache_only', True),
                           ('smplx_device', 'cuda:1')):
            bad_base = json.loads(pathlib.Path(a.config).read_text())
            bad_base.setdefault('retarget', {})[key] = value
            # Keep the base file's relative paths valid; batch overrides must not
            # mask the inherited invalid setting under test.
            good_override = json.loads(json.dumps(cfg))
            good_override['retarget'].pop(key, None)
            config.write_text(json.dumps(good_override))
            with tempfile.NamedTemporaryFile(mode='w', suffix='.json', dir=pathlib.Path(a.config).parent) as inherited:
                json.dump(bad_base, inherited)
                inherited.flush()
                bad_command = list(command)
                bad_command[bad_command.index('--config') + 1] = inherited.name
                invalid = subprocess.run(bad_command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
                assert invalid.returncode != 0 and 'independent' in invalid.stdout.lower(), (key, invalid.stdout)
        config.write_text(json.dumps(cfg))
        for extra in (['--workers', '-1'], ['--workers', '0'], ['--source-feature-cache-format', 'npy']):
            invalid = subprocess.run(command + extra, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            assert invalid.returncode != 0, (extra, invalid.stdout)
    assert assignments[0] == assignments[1]
print('independent pipeline dry-run ownership/configuration checks passed')
