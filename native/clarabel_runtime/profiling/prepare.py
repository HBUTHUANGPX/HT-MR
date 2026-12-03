#!/usr/bin/env python3
"""Prepare an isolated offline diagnostic runtime; never mutate cargo registry sources."""
import argparse, hashlib, json, shutil, re, tarfile
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--clarabel-source', type=Path, required=True)
p.add_argument('--out', type=Path, required=True)
p.add_argument('--clarabel-archive', type=Path, required=True)
a=p.parse_args()
source=a.clarabel_source.resolve(); out=a.out.resolve()
if out.exists(): raise SystemExit(f'refusing to overwrite {out}')
runtime=Path(__file__).resolve().parents[1]
lock=(runtime/'Cargo.lock').read_text()
expected=re.search(r'name = "clarabel"\nversion = "0.11.1"\nsource = [^\n]+\nchecksum = "([a-f0-9]+)"',lock).group(1)
if hashlib.sha256(a.clarabel_archive.read_bytes()).hexdigest()!=expected:
    raise SystemExit('Clarabel archive does not match pinned Cargo.lock checksum')
checks={'package':expected, 'files':{}}
with tarfile.open(a.clarabel_archive) as archive:
    for member in archive.getmembers():
        if not member.isfile(): continue
        name=str(Path(member.name).relative_to('clarabel-0.11.1'))
        original=archive.extractfile(member).read()
        if (source/name).read_bytes()!=original: raise SystemExit(f'upstream mismatch: {name}')
        checks['files'][name]=hashlib.sha256(original).hexdigest()
if 'version = "0.11.1"' not in (source/'Cargo.toml').read_text():
    raise SystemExit('expected Clarabel 0.11.1')
runtime=Path(__file__).resolve().parents[1]
shutil.copytree(source,out/'clarabel')
(out/'runtime/src').mkdir(parents=True)
for name in ['Cargo.toml','Cargo.lock','src/lib.rs']:
    shutil.copy2(runtime/name,out/'runtime'/name)
with (out/'runtime/Cargo.toml').open('a') as f:
    f.write('\n[patch.crates-io]\nclarabel = { path = "../clarabel" }\n')
shutil.copy2(runtime/'profiling/deep_profile.rs',out/'clarabel/src/deep_profile.rs')
def replace(path, before, after, count=1):
    file=out/'clarabel'/path; text=file.read_text()
    if text.count(before)!=count: raise SystemExit(f'patch anchor mismatch {path}: {before!r}')
    file.write_text(text.replace(before,after))
replace('src/lib.rs','pub mod timers;', 'pub mod timers;\npub mod deep_profile;')
replace('src/timers/timers.rs','$timer.start_as_current($key);', 'let umr_deep_guard = $crate::deep_profile::Guard::new($key);\n        $timer.start_as_current($key);')
replace('src/timers/timers.rs','$timer.stop_current();', '$timer.stop_current();\n        drop(umr_deep_guard);')
f='src/solver/core/kktsolvers/direct/quasidef/directldlkktsolver.rs'
replace(f,'        self.ldlsolver.solve(&self.KKT, &mut self.x, &mut self.b);', '        let _umr_direct = crate::deep_profile::Guard::new("direct kkt solve");\n        { let _umr_back = crate::deep_profile::Guard::new("initial backsolve");\n        self.ldlsolver.solve(&self.KKT, &mut self.x, &mut self.b); }')
replace(f,'    fn regularize_and_refactor(&mut self, settings: &CoreSettings<T>) -> bool {', '    fn regularize_and_refactor(&mut self, settings: &CoreSettings<T>) -> bool {\n        let _umr_regularize = crate::deep_profile::Guard::new("regularize and refactor");')
replace(f,'        let is_success = self.ldlsolver.refactor(KKT);', '        let is_success = { let _umr_factor = crate::deep_profile::Guard::new("numeric factorization");\n            self.ldlsolver.refactor(KKT) };')
replace(f,'    fn iterative_refinement(&mut self, settings: &CoreSettings<T>) -> bool {', '    fn iterative_refinement(&mut self, settings: &CoreSettings<T>) -> bool {\n        let _umr_refine = crate::deep_profile::Guard::new("iterative refinement");')
replace(f,'            self.ldlsolver.solve(KKT, dx, e);', '            { let _umr_refine_back = crate::deep_profile::Guard::new("refinement backsolve");\n            self.ldlsolver.solve(KKT, dx, e); }')
(out/'provenance.json').write_text(json.dumps({'upstream_package_checksum':checks.get('package'),'upstream_file_checksums_verified':len(checks['files']), 'patch_script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'profiler_sha256':hashlib.sha256((runtime/'profiling/deep_profile.rs').read_bytes()).hexdigest()},indent=2)+'\n')
print(out/'runtime/Cargo.toml')
