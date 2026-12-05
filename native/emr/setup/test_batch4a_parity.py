#!/usr/bin/env python3
"""Finite, test-only setup oracle. prepare; run --backend python/native; compare.

Reference and native use identical flags and independent copies of the same config
snapshot. No production config or asset is modified. Numerical comparison is
strict by default (absolute tolerance 1e-6); ordered pair lists are exact.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import runpy
import shlex
import shutil
import subprocess
import sys
import time

BASE = Path('/home/ubuntu/HPX_LOCO_2')
DEFAULT_WORK = BASE / 'htmr-full-closure/batch4a-setup-parity'
DEFAULT_REFERENCE = BASE / 'htmr-reference-emr'
ORACLE_PYTHON = BASE / 'htmr-oracle-env/bin/python'
DEFAULT_NATIVE = BASE / 'htmr-full-closure/mixed-acceptance/build/native/emr/emr-native'
CASES = {
    'spheres': ('fit_collision_spheres', ['--robot', 'unitree_g1', '--name', 'batch4a', '--write-config', '--set-default'], 'unitree_g1.yml'),
    'floor': ('fit_floor_points', ['--robot', 'unitree_g1'], 'unitree_g1_floor_points.yml'),
    'capsules': ('fit_collision_capsules', ['--robot', 'unitree_g1', '--pair-samples', '8', '--split-axes', '0'], 'unitree_g1_capsules.yml'),
    'build': ('build_hoi_robot', ['--robot', 'unitree_g1_sharpa_wave', '--write-config'], 'unitree_g1_sharpa_wave.yml'),
}


def save(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + '\n')


def load(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def tree_hashes(root):
    return {p.relative_to(root).as_posix(): digest(p) for p in sorted(root.rglob('*')) if p.is_file()}


def prepare(args):
    work = args.work.resolve()
    if work.exists() and any(work.iterdir()):
        raise SystemExit('Workspace must be empty; use a new --work to preserve evidence.')
    reference = args.reference.resolve()
    prior = BASE / 'htmr-full-closure/batch3b-vis-parity/environment.json'
    env = load(prior) if prior.exists() else {}
    assets = Path(args.assets or env.get('EMR_ASSETS_DIR', reference / 'assets')).resolve()
    if not assets.is_dir():
        raise SystemExit(f'Assets missing: {assets}')
    source = reference / 'extreme_motion_retargeting/configs'
    if not source.is_dir():
        raise SystemExit(f'Reference configs missing: {source}')
    env.update(EMR_ASSETS_DIR=str(assets), OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    env['PYTHONPATH'] = os.pathsep.join([str(reference), env.get('PYTHONPATH', '')])
    manifest = {'reference': str(reference), 'assets': str(assets), 'python': args.python,
                'native': str(args.native.resolve()), 'source_configs': str(source),
                'source_hashes': tree_hashes(source), 'environment': env, 'cases': {},
                'scope': {'configured_controls': ['G1 default sphere fit; named config write and set-default',
                                     'G1 default floor support fit',
                                     'G1 capsules: pair-samples=8, split-axes=0',
                                     'G1 SHARPA default hand/palm fit with config write'],
                          'not_exercised_controls': ['H2', 'other CLI overrides', 'default capsule 2000-pose / three-axis search',
                                         'CLI error paths', 'build without write-config']}}
    for case, (script, flags, output) in CASES.items():
        manifest['cases'][case] = {'script': script, 'flags': flags, 'output': output,
                                   'script_sha256': digest(reference / 'scripts/setup' / (script + '.py'))}
        for backend in ('python', 'native'):
            root = work / backend / case
            shutil.copytree(source, root / 'configs', symlinks=False)
            save(root / 'baseline.json', tree_hashes(root / 'configs'))
    save(work / 'manifest.json', manifest)
    save(work / 'environment.json', env)
    print(f'Prepared {work}', flush=True)


def snapshot(args):
    """Copy completed Python evidence and reset native inputs in a NEW workspace.

    The reference inputs must still match the original manifest. Inherited Python
    run.json retains its original cwd/command; provenance explicitly labels reuse.
    Nothing in the source workspace is modified and no subprocess is launched.
    """
    source_work, work = args.from_work.resolve(), args.work.resolve()
    if work == source_work or source_work in work.parents or work in source_work.parents:
        raise SystemExit('Snapshot workspaces must be independent sibling directories.')
    if work.exists() and any(work.iterdir()):
        raise SystemExit('Snapshot destination must be empty; original evidence is never reset.')
    manifest = load(source_work / 'manifest.json')
    source = Path(manifest['source_configs'])
    if tree_hashes(source) != manifest['source_hashes']:
        raise SystemExit('Reference config sources changed since prepare; cannot reuse the oracle.')
    for case, spec in manifest['cases'].items():
        script = Path(manifest['reference']) / 'scripts/setup' / (spec['script'] + '.py')
        if digest(script) != spec['script_sha256']:
            raise SystemExit('Reference script changed since prepare: ' + case)
        root = source_work / 'python' / case
        record = load(root / 'run.json')
        if record['status'] != 'completed':
            raise SystemExit('Python oracle is not complete: ' + case)
        if tree_hashes(root / 'configs') != record['config_hashes_after']:
            raise SystemExit('Python config evidence changed after run: ' + case)
        if not (root / 'configs/robots/collision' / spec['output']).is_file():
            raise SystemExit('Python output missing: ' + case)
        if load(root / 'baseline.json') != manifest['source_hashes']:
            raise SystemExit('Python baseline differs from source snapshot: ' + case)
    work.mkdir(parents=True, exist_ok=True)
    for case in manifest['cases']:
        old = source_work / 'python' / case
        new = work / 'python' / case
        new.mkdir(parents=True)
        shutil.copytree(old / 'configs', new / 'configs', symlinks=False)
        for name in ('baseline.json', 'run.json', 'run.log', 'command.txt'):
            shutil.copy2(old / name, new / name)
        save(new / 'inherited-evidence.json', {
            'source_workspace': str(source_work), 'source_case': str(old),
            'run_json_sha256': digest(old / 'run.json'),
            'note': 'Reused completed Python oracle; no new Python execution.'})
        native = work / 'native' / case
        shutil.copytree(source, native / 'configs', symlinks=False)
        save(native / 'baseline.json', tree_hashes(native / 'configs'))
    manifest['snapshot'] = {'source_workspace': str(source_work),
                            'source_manifest_sha256': digest(source_work / 'manifest.json'),
                            'python_evidence': 'inherited', 'native_evidence': 'not_run'}
    if args.native:
        manifest['native'] = str(args.native.resolve())
    save(work / 'manifest.json', manifest)
    save(work / 'environment.json', manifest['environment'])
    print(f'Prepared independent snapshot {work}; native was not run.', flush=True)


def oracle(args):
    # Patch before importing robot modules: paths.CONFIG_DIR has no env override
    # in the Python reference. This invokes the real unmodified CLI with runpy.
    from extreme_motion_retargeting import paths
    paths.CONFIG_DIR = Path(os.environ['EMR_CONFIG_DIR'])
    paths.REPO_ROOT = Path.cwd()
    sys.argv = [str(args.script), *args.flags]
    runpy.run_path(str(args.script), run_name='__main__')


def run(args):
    manifest = load(args.work / 'manifest.json')
    if tree_hashes(Path(manifest['source_configs'])) != manifest['source_hashes']:
        raise SystemExit('Reference config sources changed since prepare; prepare a fresh workspace.')
    for case in args.cases or CASES:
        spec = manifest['cases'][case]
        if digest(Path(manifest['reference']) / 'scripts/setup' / (spec['script'] + '.py')) != spec['script_sha256']:
            raise SystemExit('Reference script changed since prepare: ' + case)
        root = (args.work / args.backend / case).resolve()
        result_path = root / 'run.json'
        if result_path.exists():
            old = load(result_path)
            baseline = load(root / 'baseline.json')
            if not args.retry_failed or old['status'] == 'completed' or tree_hashes(root / 'configs') != baseline:
                raise SystemExit(f'Refusing to overwrite run evidence or mutated configs: {result_path}')
            archive = root / ('failed-attempt-' + str(time.time_ns()))
            archive.mkdir()
            for name in ('run.json', 'run.log', 'command.txt'):
                if (root / name).exists():
                    shutil.move(str(root / name), archive / name)
        env = os.environ.copy()
        env.update(manifest['environment'])
        env.update(EMR_CONFIG_DIR=str(root / 'configs'), EMR_CACHE_DIR=str(root / 'cache'),
                   EMR_OUTPUTS_DIR=str(root / 'outputs'), EMR_DATA_DIR=str(root / 'data'), PYTHONUNBUFFERED='1')
        flags = list(spec['flags'])
        # Same relative path in each isolated working directory, under config root.
        if case != 'build':
            flags += ['--out', 'configs/robots/collision/' + spec['output']]
        if args.backend == 'python':
            cmd = [manifest['python'], str(Path(__file__).resolve()), '_oracle',
                   str(Path(manifest['reference']) / 'scripts/setup' / (spec['script'] + '.py')), *flags]
        else:
            cmd = [str(args.native or manifest['native']), 'setup', spec['script'].replace('_', '-'), *flags]
        command = shlex.join(cmd)
        print(f'cd {shlex.quote(str(root))} && {command}\n  log: {root / "run.log"}', flush=True)
        (root / 'command.txt').write_text(command + '\n')
        started = time.time()
        record = {'driver_sha256': digest(Path(__file__)),
                  'executable_sha256': digest(Path(cmd[0])) if Path(cmd[0]).is_file() else None,
                  'command': cmd, 'shell_command': command, 'cwd': str(root),
                  'environment': {k: env[k] for k in manifest['environment'] | dict.fromkeys(['EMR_CONFIG_DIR', 'EMR_CACHE_DIR', 'EMR_OUTPUTS_DIR', 'EMR_DATA_DIR'])},
                  'timeout_seconds': args.timeout, 'status': 'running'}
        save(result_path, record)
        with (root / 'run.log').open('w') as log:
            try:
                p = subprocess.run(cmd, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=args.timeout)
                record.update(returncode=p.returncode, status='completed' if p.returncode == 0 else 'failed')
            except subprocess.TimeoutExpired:
                record.update(returncode=None, status='timeout')
            except OSError as exc:
                record.update(returncode=None, status='failed', error=str(exc))
        record['elapsed_seconds'] = time.time() - started
        artifact = root / 'configs/robots/collision' / spec['output']
        if record['status'] == 'completed':
            if not artifact.is_file():
                record.update(status='failed', error='CLI returned zero without expected output')
            else:
                import yaml
                payload = yaml.safe_load(artifact.read_text())
                record['output_sha256'] = digest(artifact)
                record['output_keys'] = list(payload)
                meta = payload.get('meta', {})
                record['summary'] = {k: meta[k] for k in ('num_spheres', 'num_hand_spheres', 'num_points', 'num_capsules', 'self_collision') if k in meta}
                record['summary']['link_reports'] = meta.get('links', meta.get('hand_links', {}))
        record['config_hashes_after'] = tree_hashes(root / 'configs')
        baseline = load(root / 'baseline.json')
        after = record['config_hashes_after']
        record['changed_config_paths'] = [p for p in sorted(baseline.keys() | after.keys()) if baseline.get(p) != after.get(p)]
        save(result_path, record)
        print(f'{args.backend}/{case}: {record["status"]} ({record["elapsed_seconds"]:.2f}s)', flush=True)
    return int(any(load(args.work / args.backend / c / 'run.json')['status'] != 'completed' for c in args.cases or CASES))


def compare_value(a, b, path, result, atol):
    if isinstance(a, dict) and isinstance(b, dict):
        result.setdefault('structured_keys', []).append({'path': path, 'python': list(a), 'native': list(b), 'same_keys': a.keys() == b.keys()})
        if a.keys() != b.keys():
            result['mismatches'].append({'path': path, 'kind': 'keys', 'python_only': sorted(a.keys() - b.keys()), 'native_only': sorted(b.keys() - a.keys())})
        for key in a:
            if key not in b:
                continue
            compare_value(a[key], b[key], f'{path}/{key}', result, atol)
    elif isinstance(a, list) and isinstance(b, list):
        if ('pair' in path.split('/')[-1] or 'dropped_overlap' in path) and all(isinstance(x, list) for x in a + b):
            result['pair_lists'].append({'path': path, 'python_count': len(a), 'native_count': len(b), 'exact': a == b,
                                         'python_only': [x for x in a if x not in b], 'native_only': [x for x in b if x not in a]})
        if len(a) != len(b):
            result['mismatches'].append({'path': path, 'kind': 'length', 'python': len(a), 'native': len(b)})
        for i, (x, y) in enumerate(zip(a, b)):
            compare_value(x, y, f'{path}/{i}', result, atol)
    elif isinstance(a, (int, float)) and not isinstance(a, bool) and isinstance(b, (int, float)) and not isinstance(b, bool):
        error = abs(a - b)
        group = 'coverage' if '/coverage/' in path else 'inflation' if 'inflation' in path else 'other'
        stat = result['numeric_errors'].setdefault(group, {'compared': 0, 'max_absolute_error': 0., 'worst_path': None})
        stat['compared'] += 1
        if error > stat['max_absolute_error']:
            stat.update(max_absolute_error=error, worst_path=path)
        # Integer counts and indices are exact; floats use only declared atol.
        if not math.isfinite(error) or error > (0 if isinstance(a, int) and isinstance(b, int) else atol):
            result['mismatches'].append({'path': path, 'kind': 'numeric', 'python': a, 'native': b, 'absolute_error': error if math.isfinite(error) else None})
    elif type(a) is not type(b) or a != b:
        result['mismatches'].append({'path': path, 'kind': 'value', 'python': a, 'native': b})


def compare(args):
    import yaml
    manifest = load(args.work / 'manifest.json')
    report = {'absolute_tolerance': args.atol, 'scope': manifest['scope'], 'cases': {}, 'passed': True}
    for case, spec in manifest['cases'].items():
        result = {'runs': {}, 'mismatches': [], 'pair_lists': [], 'numeric_errors': {}, 'status': 'untested'}
        report['cases'][case] = result
        roots = [args.work / backend / case for backend in ('python', 'native')]
        for root in roots:
            runfile = root / 'run.json'
            record = load(runfile) if runfile.exists() else {}
            result['runs'][root.parent.name] = record.get('status', 'not_run')
            if record.get('status') == 'completed':
                robot_name = 'unitree_g1_sharpa_wave' if case == 'build' else 'unitree_g1'
                expected_writes = {'robots/collision/' + spec['output']}
                if case in ('spheres', 'build'):
                    expected_writes.add('robots/' + robot_name + '.json')
                actual_hashes = tree_hashes(root / 'configs')
                baseline = load(root / 'baseline.json')
                changed = [p for p in sorted(baseline.keys() | actual_hashes.keys()) if baseline.get(p) != actual_hashes.get(p)]
                control = {'changed_paths': changed, 'only_expected_writes': not (set(changed) - expected_writes),
                           'recorded_hashes_match_actual': record['config_hashes_after'] == actual_hashes}
                if case in ('spheres', 'build'):
                    cfg = load(root / 'configs/robots' / (robot_name + '.json'))
                    selected = 'batch4a' if case == 'spheres' else 'fitted'
                    entry = cfg.get('collision_spheres', {}).get(selected, {})
                    control['default_set_written'] = cfg.get('default_spheres') == selected
                    control['sphere_source_written'] = entry.get('source') == 'config:robots/collision/' + spec['output']
                    control['pair_list_written'] = isinstance(entry.get('self_collision', {}).get('pairs'), list)
                result.setdefault('backend_controls', {})[root.parent.name] = control
                if not all(v for k, v in control.items() if k != 'changed_paths'):
                    result['mismatches'].append({'kind': 'backend_control_failed', 'backend': root.parent.name, 'controls': control})
                artifact = root / 'configs/robots/collision' / spec['output']
                if artifact.is_file():
                    try:
                        payload = yaml.safe_load(artifact.read_text())
                        meta = payload.get('meta', {})
                        result.setdefault('artifacts', {})[root.parent.name] = {
                            'path': str(artifact), 'sha256': digest(artifact), 'keys': list(payload),
                            'counts': {k: meta[k] for k in ('num_spheres', 'num_hand_spheres', 'num_points', 'num_capsules') if k in meta},
                            'link_reports': meta.get('links', meta.get('hand_links', {}))}
                    except (ValueError, AttributeError, yaml.YAMLError) as exc:
                        result['mismatches'].append({'kind': 'invalid_output', 'path': str(artifact), 'error': str(exc)})
            if result['runs'][root.parent.name] != 'completed':
                result['mismatches'].append({'kind': 'run_not_completed', 'path': str(runfile)})
        if result['mismatches']:
            report['passed'] = False
            continue
        result['status'] = 'tested'
        relative = Path('configs/robots/collision') / spec['output']
        for root in roots:
            if not (root / relative).is_file():
                result['mismatches'].append({'kind': 'missing_output', 'path': str(root / relative)})
        if not result['mismatches']:
            try:
                a, b = [yaml.safe_load((root / relative).read_text()) for root in roots]
                compare_value(a, b, '/output', result, args.atol)
            except (ValueError, yaml.YAMLError) as exc:
                result['mismatches'].append({'kind': 'invalid_output', 'error': str(exc)})
        robot = 'unitree_g1_sharpa_wave' if case == 'build' else 'unitree_g1'
        config_rel = Path('configs/robots') / (robot + '.json')
        a, b = [load(root / config_rel) for root in roots]
        compare_value(a, b, '/config', result, args.atol)
        changes = [load(root / 'run.json')['changed_config_paths'] for root in roots]
        result['config_changes'] = dict(zip(('python', 'native'), changes))
        if changes[0] != changes[1]:
            result['mismatches'].append({'kind': 'changed_config_paths', 'python': changes[0], 'native': changes[1]})
        expected = {'robots/collision/' + spec['output']}
        if case in ('spheres', 'build'):
            expected.add('robots/' + robot + '.json')
            selected = 'batch4a' if case == 'spheres' else 'fitted'
            for backend, cfg in zip(('python', 'native'), (a, b)):
                if cfg.get('default_spheres') != selected or selected not in cfg.get('collision_spheres', {}):
                    result['mismatches'].append({'kind': 'config_write_control', 'backend': backend, 'expected_default': selected})
        for backend, changed in zip(('python', 'native'), changes):
            unexpected = sorted(set(changed) - expected)
            if unexpected:
                result['mismatches'].append({'kind': 'unexpected_config_writes', 'backend': backend, 'paths': unexpected})
        result['passed'] = not result['mismatches']
        report['passed'] &= result['passed']
    source = Path(manifest['source_configs'])
    report['source_configs_unchanged'] = tree_hashes(source) == manifest['source_hashes']
    report['passed'] &= report['source_configs_unchanged']
    save(args.work / 'comparison.json', report)
    print(json.dumps({'passed': report['passed'], 'report': str(args.work / 'comparison.json'),
                      'cases': {k: {'status': v['status'], 'mismatches': len(v['mismatches'])} for k, v in report['cases'].items()}}, indent=2))
    return 0 if report['passed'] else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='action', required=True)
    p = sub.add_parser('prepare')
    p.add_argument('--work', type=Path, default=DEFAULT_WORK)
    p.add_argument('--reference', type=Path, default=DEFAULT_REFERENCE)
    p.add_argument('--assets', type=Path)
    p.add_argument('--python', default=str(ORACLE_PYTHON) if ORACLE_PYTHON.exists() else sys.executable)
    p.add_argument('--native', type=Path, default=DEFAULT_NATIVE)
    p = sub.add_parser('snapshot', help='reuse completed Python evidence in a NEW workspace; fresh native configs')
    p.add_argument('--from-work', type=Path, default=DEFAULT_WORK)
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--native', type=Path)
    p = sub.add_parser('run')
    p.add_argument('--work', type=Path, default=DEFAULT_WORK)
    p.add_argument('--backend', choices=['python', 'native'], required=True)
    p.add_argument('--native', type=Path)
    p.add_argument('--cases', nargs='+', choices=list(CASES))
    p.add_argument('--timeout', type=float, default=240)
    p.add_argument('--retry-failed', action='store_true', help='archive failed evidence and retry only if configs still match baseline')
    p = sub.add_parser('compare')
    p.add_argument('--work', type=Path, default=DEFAULT_WORK)
    p.add_argument('--atol', type=float, default=1e-6)
    p = sub.add_parser('_oracle')
    p.add_argument('script', type=Path)
    p.add_argument('flags', nargs=argparse.REMAINDER)
    args = ap.parse_args()
    if args.action == 'run' and (not math.isfinite(args.timeout) or args.timeout <= 0):
        ap.error('--timeout must be finite and positive')
    if args.action == 'compare' and (not math.isfinite(args.atol) or args.atol < 0):
        ap.error('--atol must be finite and nonnegative')
    return {'prepare': prepare, 'snapshot': snapshot, 'run': run, 'compare': compare, '_oracle': oracle}[args.action](args) or 0


if __name__ == '__main__':
    raise SystemExit(main())
