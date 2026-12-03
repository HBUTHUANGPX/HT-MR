#!/usr/bin/env python3
"""Stage pinned Clarabel with an isolated QDLDL RHS-copy-elision candidate."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import tarfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--clarabel-source', type=Path, required=True)
    parser.add_argument('--clarabel-archive', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    source, out = args.clarabel_source.resolve(), args.out.resolve()
    runtime = Path(__file__).resolve().parents[1]
    if out.exists():
        raise SystemExit(f'refusing to overwrite {out}')
    expected = re.search(
        r'name = "clarabel"\nversion = "0.11.1"\nsource = [^\n]+\nchecksum = "([a-f0-9]+)"',
        (runtime / 'Cargo.lock').read_text()).group(1)
    if hashlib.sha256(args.clarabel_archive.read_bytes()).hexdigest() != expected:
        raise SystemExit('archive differs from pinned Cargo.lock checksum')
    verified = {}
    with tarfile.open(args.clarabel_archive) as archive:
        for member in archive.getmembers():
            if not member.isfile():
                continue
            name = str(Path(member.name).relative_to('clarabel-0.11.1'))
            content = archive.extractfile(member).read()
            if (source / name).read_bytes() != content:
                raise SystemExit(f'upstream file differs: {name}')
            verified[name] = hashlib.sha256(content).hexdigest()
    shutil.copytree(source, out / 'clarabel')
    (out / 'runtime/src').mkdir(parents=True)
    for name in ['Cargo.toml', 'Cargo.lock', 'src/lib.rs']:
        shutil.copy2(runtime / name, out / 'runtime' / name)
    with (out / 'runtime/Cargo.toml').open('a') as handle:
        handle.write('\n[patch.crates-io]\nclarabel = { path = "../clarabel" }\n')

    def replace(name, before, after):
        path = out / 'clarabel' / name
        content = path.read_text()
        if content.count(before) != 1:
            raise SystemExit(f'patch anchor mismatch: {name}')
        path.write_text(content.replace(before, after))

    name = 'src/qdldl/qdldl.rs'
    content = (out / 'clarabel' / name).read_text()
    start = content.index('    pub fn solve(&mut self, b: &mut [T]) {')
    end = content.index('\n    /// Update a subset', start)
    original = content[start:end]
    candidate = original.replace(
        'pub fn solve(&mut self, b: &mut [T])',
        'pub(crate) fn solve_into(&mut self, x: &mut [T], b: &[T])')
    candidate = candidate.replace('assert_eq!(b.len(), self.D.len());',
                                  'assert_eq!(b.len(), self.D.len());\n        assert_eq!(x.len(), b.len());')
    candidate = candidate.replace('ipermute(b, tmp, &self.perm);',
                                  'ipermute(x, tmp, &self.perm);')
    candidate = candidate.replace('unpermuted soln in b', 'unpermuted soln in x')
    replace(name, original, original + '\n    // Same arithmetic; bypass the adapter RHS copy.\n' + candidate)
    replace('src/solver/core/kktsolvers/direct/quasidef/ldlsolvers/qdldl.rs',
            '        x.copy_from(b);\n        self.factors.solve(x);',
            '        self.factors.solve_into(x, b);')
    with (out / 'clarabel' / name).open('a') as handle:
        handle.write((Path(__file__).parent / 'qdldl_copy_elision_test.rs').read_text())
    replace('Cargo.toml', '[features]\n', '[features]\numr-copy-test = []\n')
    (out / 'replay/src').mkdir(parents=True)
    (out / 'replay/Cargo.toml').write_text(
        '[package]\nname = "umr-qdldl-copy-replay"\nversion = "0.1.0"\nedition = "2021"\n'
        '[dependencies]\nclarabel = { path = "../clarabel", features = ["umr-copy-test"] }\n')
    shutil.copy2(out / 'runtime/Cargo.lock', out / 'replay/Cargo.lock')
    (out / 'replay/src/main.rs').write_text(
        'fn main() { clarabel::qdldl::umr_copy_elision_tests::copy_elision_matches_in_place_bits(); '
        'println!("PASS: 9 repeated QDLDL solves matched in-place reference bits"); }\n')
    changed = [name, 'src/solver/core/kktsolvers/direct/quasidef/ldlsolvers/qdldl.rs', 'Cargo.toml']
    (out / 'provenance.json').write_text(json.dumps({
        'upstream_package_checksum': expected,
        'upstream_file_checksums_verified': len(verified),
        'patch_script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'test_sha256': hashlib.sha256((Path(__file__).parent / 'qdldl_copy_elision_test.rs').read_bytes()).hexdigest(),
        'changed_source_sha256': {name: hashlib.sha256((out / 'clarabel' / name).read_bytes()).hexdigest() for name in changed},
    }, indent=2) + '\n')
    print(out / 'runtime/Cargo.toml')


if __name__ == '__main__':
    main()
