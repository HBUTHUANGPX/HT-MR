#!/usr/bin/env python3
"""Native setup CLI contracts, using only the Python standard library.

Parser checks need no assets. Full checks copy configs, never link them, and use
read-only real G1 assets. All subprocesses are bounded; wrong diagnostics fail.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile

COMMANDS = ('fit-collision-spheres', 'fit-floor-points',
            'fit-collision-capsules', 'build-hoi-robot')


def inventory(root):
    result = {}
    for p in sorted(root.rglob('*')):
        rel = str(p.relative_to(root))
        if p.is_symlink():
            result[rel] = ('symlink', os.readlink(p))
        elif p.is_file():
            result[rel] = ('file', hashlib.sha256(p.read_bytes()).hexdigest())
        elif p.is_dir():
            result[rel] = ('directory',)
    return result


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def invoke(command, cwd, env, expected=0, diagnostic=None, timeout=20):
    print('+ ' + shlex.join([str(x) for x in command]), flush=True)
    result = subprocess.run(command, cwd=cwd, env=env, text=True,
                            capture_output=True, timeout=timeout)
    require(result.returncode == expected,
            f'expected exit {expected}, got {result.returncode}\n{result.stdout}\n{result.stderr}')
    if diagnostic:
        require(diagnostic in result.stderr,
                f'missing diagnostic {diagnostic!r}\n{result.stderr}')
    return result


def parser_checks(binary, root, env):
    # The absent config root ensures a model-load failure cannot masquerade as a
    # parser rejection. Assert the specific missing-value diagnostic as well.
    failures = []
    for command in COMMANDS:
        options = ['--robot']
        if command != 'build-hoi-robot':
            options += ['--out']
        if command == 'fit-collision-spheres':
            options += ['--name']
        for option in options:
            for next_flag in ('--help', '-h', '--write-config'):
                before = inventory(root)
                try:
                    invoke([binary, 'setup', command, option, next_flag, '--help'],
                           root, env, expected=2, diagnostic=f'missing value for {option}')
                except AssertionError as error:
                    failures.append(f'{command} {option} {next_flag}: {error}')
                require(inventory(root) == before, f'{command}: parser failure mutated workspace')
        # Guard against incorrectly rejecting a negative numeric value.
        numeric = '--tol' if command == 'fit-floor-points' else '--tree-distance'
        if command == 'fit-collision-capsules':
            numeric = '--pair-tree-distance'
        invoke([binary, 'setup', command, numeric, '-1', '--help'], root, env)
    require(not failures, '\n'.join(failures))


def isolation_checks(args, root, env):
    source = args.config_root.resolve()
    assets = args.assets_root.resolve()
    require(source.is_dir(), f'config root missing: {source}')
    require(assets.is_dir(), f'configured assets root missing: {assets}')
    original = inventory(source)
    configs = root / 'configs'
    shutil.copytree(source, configs, symlinks=False)
    cfg_path = configs / 'robots/unitree_g1.json'
    require(cfg_path.is_file(), 'configured root has no G1 config')
    original_config = json.loads(cfg_path.read_text())
    outside = root / 'outside'
    outside.mkdir()
    sentinel = outside / 'sentinel.yml'
    sentinel.write_bytes(b'preserve outside sentinel\n')
    (configs / 'escape').symlink_to(outside, target_is_directory=True)
    env.update(EMR_CONFIG_DIR=str(configs), EMR_ASSETS_DIR=str(assets))
    base = [args.native, 'setup', 'fit-collision-spheres', '--robot', 'unitree_g1']
    for out in (str(outside / 'new/file.yml'),
                'configs/../outside/new/file.yml', 'configs/escape/sentinel.yml'):
        before = inventory(root)
        invoke(base + ['--write-config', '--set-default', '--out', out], root, env,
               expected=2, diagnostic='--write-config needs --out under the package config root')
        require(inventory(root) == before, 'outside-root rejection mutated workspace')
    # Real fitting, but no floor support sampling and small sphere budgets.
    bounded = ['--no-floor-points', '--body-max-spheres', '1', '--foot-max-spheres', '1']
    before_configs = inventory(configs)
    out = outside / 'allowed.yml'
    invoke(base + bounded + ['--set-default', '--name', 'isolation', '--out', str(out)], root, env)
    require(out.is_file() and out.stat().st_size > 0, 'no-write run produced no output')
    require(inventory(configs) == before_configs, '--set-default alone changed configs')
    out = configs / 'robots/collision/isolation.yml'
    invoke(base + bounded + ['--write-config', '--name', 'isolation', '--out', str(out)], root, env)
    after = json.loads(cfg_path.read_text())
    require(after.get('default_spheres') == original_config.get('default_spheres'),
            '--write-config changed default without --set-default')
    entry = after['collision_spheres']['isolation']
    require(entry['source'] == 'config:robots/collision/isolation.yml', 'wrong config source')
    require(isinstance(entry['self_collision']['pairs'], list), 'missing generated pair list')
    after['collision_spheres'].pop('isolation')
    expected = json.loads(json.dumps(original_config))
    expected['collision_spheres'].pop('isolation', None)
    require(after == expected, 'write-config changed unrelated fields')
    after_configs = inventory(configs)
    changed = {p for p in before_configs.keys() | after_configs.keys()
               if before_configs.get(p) != after_configs.get(p)}
    require(changed == {'robots/unitree_g1.json', 'robots/collision/isolation.yml'},
            f'unexpected config mutations: {sorted(changed)}')
    if args.pair_helper:
        before = inventory(root)
        invoke([args.pair_helper, str(cfg_path)], root, env)
        require(inventory(root) == before, 'pair helper changed files')
    require(inventory(source) == original, 'original config root changed')
    require(sentinel.read_bytes() == b'preserve outside sentinel\n', 'outside sentinel changed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native', type=Path, required=True)
    parser.add_argument('--parser-only', action='store_true')
    parser.add_argument('--config-root', type=Path)
    parser.add_argument('--assets-root', type=Path)
    parser.add_argument('--pair-helper', type=Path)
    args = parser.parse_args()
    args.native = args.native.resolve()
    if args.pair_helper:
        args.pair_helper = args.pair_helper.resolve()
    if not args.parser_only and (not args.config_root or not args.assets_root):
        parser.error('full isolation needs --config-root and --assets-root')
    with tempfile.TemporaryDirectory(prefix='emr-setup-cli-') as temporary:
        root = Path(temporary)
        env = os.environ.copy()
        env.update(EMR_CONFIG_DIR=str(root / 'absent-configs'),
                   EMR_CACHE_DIR=str(root / 'cache'), EMR_OUTPUTS_DIR=str(root / 'outputs'),
                   EMR_DATA_DIR=str(root / 'data'), OMP_NUM_THREADS='1',
                   OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
        if args.parser_only:
            parser_checks(args.native, root, env)
        else:
            isolation_checks(args, root, env)
    print('Setup CLI contracts passed.', flush=True)


if __name__ == '__main__':
    main()
