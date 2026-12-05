#!/usr/bin/env python3
"""Validation-only Step2A CLI oracle runner; no production code imported from HT-MR.

prepare; run python; run native --binary PATH; compare; verify-native --binary PATH; self-test.
Both sides receive byte-for-byte identical argv, cwd, and configured environment.
Only the launcher differs. A shared scratch output is snapshotted after each run.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import shlex
import subprocess
import sys
import time
import numpy as np

ROOT = Path('/home/ubuntu/HPX_LOCO_2')
BASE = ROOT / 'htmr-full-closure/batch2a-eval-parity'
REF = ROOT / 'htmr-reference-emr'
PYTHON = ROOT / 'htmr-oracle-env/bin/python'
TOL = 1e-4


def write_json(p, value):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(value, indent=2, allow_nan=True) + '\n')


def environment():
    return {
        'PYTHONPATH': str(ROOT / 'htmr-full-closure/batch1a-cli-parity/python-startup') + ':' + str(REF),
        'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1',
        'JAX_PLATFORMS': 'cpu',
        'EMR_CONFIG_DIR': str(ROOT / 'HT-MR/configs/emr'),
        'EMR_ASSETS_DIR': str(ROOT / 'htmr-full-closure/batch1a-cli-parity/assets'),
        'EMR_BODY_MODELS_DIR': str(ROOT / 'htmr-regression/umr_assets'),
        'EMR_GRAB_DIR': '/tmp/hoi-grab-input-oracle',
        'EMR_MANO_DIR': '/tmp/hoi-grab-input-oracle/mano',
        'EMR_DATA_DIR': str(BASE / 'fixtures/data'),
        'EMR_OUTPUTS_DIR': str(BASE / 'work'),
        'EMR_CACHE_DIR': str(BASE / 'work/cache'),
    }


def cases():
    hand = BASE / 'fixtures/hand'
    loco = BASE / 'fixtures/locomotion'
    out = BASE / 'work'
    runs = sum((['--run', f'{label}={hand}:{method}'] for label, method in
                [('frax', 'contact_frax'), ('surface', 'contact_surface'), ('mesh', 'interaction_mesh')]), [])
    subset = ['--subset', f'fixture={BASE}/fixtures/subset.json']
    return {
        'locomotion': ('scripts/eval/locomotion.py', ['eval', 'locomotion'],
                       ['--run', f'dance={loco}', '--clips', 'dance16', '--out', str(out / 'locomotion')]),
        'locomotion-reference': ('scripts/eval/locomotion.py', ['eval', 'locomotion'],
            ['--run', f'dance={loco}', '--reference-dir', str(BASE/'fixtures/data/reference-alt'),
             '--body-models', str(ROOT/'htmr-regression/umr_assets'), '--title', 'Alternate reference evaluation',
             '--out', str(out/'locomotion-reference')]),
        'locomotion-multi-shared': ('scripts/eval/locomotion.py', ['eval', 'locomotion'],
            ['--run', f'legacy={loco}', '--run', f'shared={BASE}/fixtures/locomotion-shared',
             '--clips', 'dance16', '--out', str(out/'locomotion-multi-shared')]),
        'compare': ('scripts/eval/compare_dexterous_runs.py', ['eval', 'compare-dexterous'],
                    runs + subset + ['--out', str(out / 'compare')]),
        'objective': ('scripts/eval/compare_dexterous_runs.py', ['eval', 'compare-dexterous'],
                      runs + subset + ['--objective', '0', '--out', str(out / 'objective')]),
        **{f'certified-{mode}': ('scripts/tools/check_certified_geometry.py', ['tools', 'check-certified-geometry'],
            ['--mode', mode, '--clips', 's1/fixture', '--hand-template', 'subject',
             '--run-dir', str(hand), '--methods', 'contact_frax', 'contact_surface', '--pen-fill', 'cavity',
             '--out', str(out / f'certified-{mode}')]) for mode in ['exact', 'certified']},
        'certified-compare': ('scripts/tools/check_certified_geometry.py', ['tools', 'check-certified-geometry'],
            ['--compare', str(out / 'certified-exact'), str(out / 'certified-certified'), '--run-dir', str(hand)]),
    }


def prepare():
    provenance = []
    def record(p, note):
        provenance.append({'source': str(p), 'sha256': hashlib.sha256(p.read_bytes()).hexdigest(), 'operation': note})
    data = BASE / 'fixtures/data'
    loco = BASE / 'fixtures/locomotion'
    hand = BASE / 'fixtures/hand'
    for p in [data, loco, hand]:
        p.mkdir(parents=True, exist_ok=True)
    source = ROOT / 'HT-MR/sample_data/lafan1_smplx/dance1_subject2.npz'
    with np.load(source, allow_pickle=False) as z:
        d = {k: z[k] for k in z.files}
    T = len(d['trans'])
    alt = data / 'reference-alt'
    alt.mkdir(parents=True, exist_ok=True)
    np.savez(alt/'dance16.npz', **{k: v[16:32] if v.ndim and v.shape[0] == T else v for k,v in d.items()})
    d = {k: v[:16] if v.ndim and v.shape[0] == T else v for k, v in d.items()}
    np.savez(data / 'dance16.npz', **d)
    record(source, 'First 16 frames of existing LAFAN1 SMPL-X dance source; static parameters unchanged.')
    result = ROOT / 'htmr-regression/emr-recorded/activity-context-cli/dance1_subject2.npz'
    with np.load(result, allow_pickle=False) as z:
        d = {k: z[k] for k in z.files}
    for k in ['q', 'root_pos', 'root_quat_wxyz', 'dof_pos']:
        d[k] = d[k][:16]
    meta = json.loads(str(d['meta_json']))
    meta['human_meta'].update(source='dance16.npz', source_root='data', frames=[0, 16, 1])
    # Retain measured solver timing verbatim: it is input data, not a fresh eval duration.
    d['meta_json'] = np.array(json.dumps(meta, sort_keys=True))
    np.savez(loco / 'dance16.npz', **d)
    sys.path.insert(0, str(REF))
    from extreme_motion_retargeting.tasks.locomotion.result import LocomotionResult
    shared = LocomotionResult.load(loco/'dance16.npz').to_retarget_result()
    shared.save(BASE/'fixtures/locomotion-shared/dance16.npz')
    record(source, 'Reference override fixture uses frames 16:32 under reference-alt/dance16.npz; deliberately distinct motion to detect ignored --reference-dir.')
    record(result, 'Shared fixture is official LocomotionResult.to_retarget_result().save conversion of the 16-frame legacy fixture.')
    record(result, 'First 16 output poses, source metadata redirected to matching short source; no pose/metric edits.')
    for suffix in ['npz', 'json']:
        p = ROOT / f'htmr-full-closure/batch1b-cli-parity/python/grab_to_robot_hand/grab_runs_sharpa/s1_fixture.{suffix}'
        shutil.copy2(p, hand / p.name)
        record(p, 'Unmodified right-hand Sharpa run; left-hand output intentionally not mixed into right-hand objective.')
    write_json(BASE / 'fixtures/subset.json', ['s1_fixture'])
    write_json(BASE / 'provenance.json', {'files': provenance, 'limitations': [
        'GRAB fixture has four subsampled frames and zero active contact anchors; no real-contact coverage claimed.',
        'Existing batch1a GRAB locomotion metadata is unsupported by original eval; replaced by genuine SMPL-X source/result.',
        'Original compare objective and feasible-box checks hardcode Sharpa; Dex5 runs are not compatible.',
        'Subset contains the sole clip; its complement is empty and is checked as such.',
    ]})
    write_json(BASE / 'environment.json', environment())
    (BASE / 'environment.sh').write_text(''.join(f'export {k}={shlex.quote(v)}\n' for k,v in environment().items()))
    write_json(BASE / 'cases.json', {k: {'script': s, 'native_prefix': n, 'argv': a} for k,(s,n,a) in cases().items()})
    print('Prepared', BASE)


def run(side, selected, binary, timeout):
    env = {**os.environ, **environment()}
    dest = BASE / side
    dest.mkdir(parents=True, exist_ok=True)
    failures = []
    cache = BASE / 'work/cache'
    if cache.exists(): shutil.rmtree(cache)
    if selected != list(cases()) and (dest / 'cache').exists():
        shutil.copytree(dest / 'cache', cache)
    for name in selected:
        script, prefix, argv = cases()[name]
        # A failed or interrupted run must not expose a previous successful snapshot.
        (dest/f'{name}.command.json').unlink(missing_ok=True)
        if (dest/name).is_dir(): shutil.rmtree(dest/name)
        for ext in ['.json','.md']:
            (dest/(name+ext)).unlink(missing_ok=True)
        # Remove only this case's products to prevent the reference's resume logic hiding execution.
        if name != 'certified-compare':
            target = BASE / 'work' / name
            if target.is_dir(): shutil.rmtree(target)
            for ext in ['.json', '.md']:
                target.with_suffix(ext).unlink(missing_ok=True)
        else:
            for dep in ['certified-exact', 'certified-certified']:
                src = dest / dep
                if not src.is_dir(): raise RuntimeError(f'Run {dep} on {side} first')
                target = BASE / 'work' / dep
                if target.exists(): shutil.rmtree(target)
                shutil.copytree(src, target)
        command = [str(PYTHON), str(REF / script)] + argv if side == 'python' else [str(binary)] + prefix + argv
        log = dest / f'{name}.log'
        started = time.monotonic()
        with log.open('w') as f:
            try:
                p = subprocess.run(command, cwd=REF, env=env, stdout=f, stderr=subprocess.STDOUT, timeout=timeout)
                rc = p.returncode
            except subprocess.TimeoutExpired:
                rc = 124
        rec = {'command': command, 'argv': argv, 'cwd': str(REF), 'environment': environment(),
               'fixture_sha256': {str(p.relative_to(BASE)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((BASE/'fixtures').rglob('*')) if p.is_file()},
               'oracle_script_sha256': hashlib.sha256((REF/script).read_bytes()).hexdigest(),
               'returncode': rc, 'wall_s': time.monotonic()-started, 'log': str(log)}
        write_json(dest / f'{name}.command.json', rec)
        if name != 'certified-compare':
            target = BASE / 'work' / name
            if target.is_dir():
                if (dest / name).exists(): shutil.rmtree(dest / name)
                shutil.copytree(target, dest / name)
            for ext in ['.json', '.md']:
                if target.with_suffix(ext).is_file(): shutil.copy2(target.with_suffix(ext), dest / (name+ext))
        print(f'{side} {name}: rc={rc}, {rec["wall_s"]:.2f}s, {log}', flush=True)
        if rc: failures.append(name)
    if cache.exists():
        if (dest / 'cache').exists(): shutil.rmtree(dest / 'cache')
        shutil.copytree(cache, dest / 'cache')
    if failures: raise AssertionError('Failed oracle/CLI runs: ' + ', '.join(failures))


def scalar_equal(a, b, path):
    if isinstance(a, bool) or isinstance(b, bool):
        assert type(a) is type(b) and a == b, f'{path}: boolean mismatch {a!r} / {b!r}'
    elif isinstance(a, (int, float)) and isinstance(b, (int, float)):
        if math.isnan(a) or math.isnan(b): assert math.isnan(a) and math.isnan(b), f'{path}: NaN mask mismatch'
        elif math.isinf(a) or math.isinf(b): assert a == b, f'{path}: infinity mismatch'
        else: assert abs(a-b) <= TOL, f'{path}: {a!r} / {b!r}, abs diff={abs(a-b)} > {TOL}'
    else:
        assert type(a) is type(b) and a == b, f'{path}: {a!r} / {b!r}'


def compare_json(a, b, path='', durations=(), excluded=None):
    if isinstance(a, dict):
        assert isinstance(b, dict) and a.keys() == b.keys(), f'{path}: keys differ: {set(a)^set(b) if isinstance(b,dict) else type(b)}'
        for k in a: compare_json(a[k], b[k], path+'/'+k, durations, excluded)
    elif isinstance(a, list):
        assert isinstance(b, list) and len(a) == len(b), f'{path}: list schema mismatch'
        for i,(x,y) in enumerate(zip(a,b)): compare_json(x,y,path+'/'+str(i),durations,excluded)
    elif any(re.fullmatch(pattern, path) for pattern in durations):
        for x in [a,b]: assert isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x) and x >= 0, f'{path}: invalid duration {x}'
        if excluded is not None: excluded.append({'path':path,'python':a,'native':b,'reason':'fresh wall-clock measurement'})
    else: scalar_equal(a,b,path)


def compare_npz(a, b):
    with np.load(a, allow_pickle=False) as za, np.load(b, allow_pickle=False) as zb:
        assert set(za.files) == set(zb.files), f'{a.name}: NPZ keys differ {set(za.files)^set(zb.files)}'
        for k in za.files:
            x,y = za[k],zb[k]
            assert x.shape == y.shape, f'{k}: shape {x.shape} / {y.shape}'
            assert x.dtype == y.dtype, f'{k}: dtype {x.dtype} / {y.dtype}'
            if x.dtype.kind in 'fc':
                assert np.array_equal(np.isnan(x),np.isnan(y)), f'{k}: NaN mask differs'
                assert np.array_equal(np.isposinf(x),np.isposinf(y)) and np.array_equal(np.isneginf(x),np.isneginf(y)), f'{k}: infinity mask differs'
                finite=np.isfinite(x)
                delta=float(np.max(np.abs(x[finite].astype(np.float64)-y[finite].astype(np.float64)),initial=0))
                assert delta <= TOL, f'{k}: max abs {delta} > {TOL}'
            else:
                assert np.array_equal(x,y), f'{k}: non-floating values differ'


def compare_log(a, b):
    # CLI emits wall-time table rows rounded to seconds. Compare every other line verbatim.
    duration_row = re.compile(r'^\| (?:extraction total \(s\)|extraction worst clip \(ms/frame\)|scoring .+ \(s\)|loading \(s\)) \|')
    def stable(p):
        lines=p.read_text().splitlines()
        start=next(i for i,l in enumerate(lines) if re.fullmatch(r'\d+ clips, \d+ frames',l))
        body=lines[start:]
        assert any('clips identical' in l for l in body), 'Missing certified comparison verdict'
        assert any(l.startswith('max |diff|') for l in body), 'Missing certified comparison maxdiff report'
        return [l for l in body if not duration_row.match(l)]
    assert stable(a) == stable(b), f'Certified compare output mismatch: {a} / {b}'


def numeric_stats(x, y):
    """Value equality, not bit equality; matching NaNs count as exact explicitly."""
    x, y = np.asarray(x), np.asarray(y)
    out = {'python_shape': list(x.shape), 'native_shape': list(y.shape),
           'python_count': int(x.size), 'native_count': int(y.size),
           'shape_equal': x.shape == y.shape,
           'python_nonfinite_count': int(np.count_nonzero(~np.isfinite(x))),
           'native_nonfinite_count': int(np.count_nonzero(~np.isfinite(y)))}
    if x.shape != y.shape:
        return out
    finite = np.isfinite(x) & np.isfinite(y)
    exact = (x == y) | (np.isnan(x) & np.isnan(y))
    # longdouble avoids losing integer differences above float64's exact range.
    delta = np.abs(x[finite].astype(np.longdouble)-y[finite].astype(np.longdouble))
    n, nf, ne = int(x.size), int(np.count_nonzero(finite)), int(np.count_nonzero(exact))
    out.update(numeric_count=n, finite_pair_count=nf, exact_count=ne,
               exact_ratio=ne/n if n else None,
               finite_exact_count=int(np.count_nonzero(exact & finite)),
               finite_exact_ratio=float(np.count_nonzero(exact & finite))/nf if nf else None,
               sum_abs_error=float(delta.sum()), max_abs_error=float(delta.max()) if nf else None,
               mean_abs_error=float(delta.mean()) if nf else None,
               above_tolerance_count=int(np.count_nonzero(delta > TOL)),
               nan_mask_equal=bool(np.array_equal(np.isnan(x), np.isnan(y))),
               posinf_mask_equal=bool(np.array_equal(np.isposinf(x), np.isposinf(y))),
               neginf_mask_equal=bool(np.array_equal(np.isneginf(x), np.isneginf(y))))
    return out


def aggregate_stats(items):
    rows = [x for x in items if 'numeric_count' in x]
    n = sum(x['numeric_count'] for x in rows)
    nf = sum(x['finite_pair_count'] for x in rows)
    ne = sum(x['exact_count'] for x in rows)
    total = sum(x['sum_abs_error'] for x in rows)
    return {'numeric_count': n, 'finite_pair_count': nf, 'exact_count': ne,
            'exact_ratio': ne/n if n else None, 'sum_abs_error': total,
            'max_abs_error': max((x['max_abs_error'] for x in rows if x['max_abs_error'] is not None), default=None),
            'mean_abs_error': total/nf if nf else None,
            'above_tolerance_count': sum(x['above_tolerance_count'] for x in rows),
            'python_nonfinite_count': sum(x.get('python_nonfinite_count',0) for x in items),
            'native_nonfinite_count': sum(x.get('native_nonfinite_count',0) for x in items),
            'nonfinite_mask_mismatch_fields': sum(not all(x[k] for k in ['nan_mask_equal','posinf_mask_equal','neginf_mask_equal']) for x in rows),
            'shape_mismatch_fields': sum(not x.get('shape_equal',True) for x in items)}


def json_details(a, b, durations=()):
    fields, schemas, excluded = {}, {}, []
    def walk(x,y,path):
        if isinstance(x,dict) and isinstance(y,dict):
            schemas[path]={'keys_equal':x.keys()==y.keys(), 'python_only': sorted(x.keys()-y.keys()), 'native_only': sorted(y.keys()-x.keys())}
            for k in sorted(x.keys() & y.keys()): walk(x[k],y[k],path+'/'+k)
        elif isinstance(x,list) and isinstance(y,list):
            schemas[path]={'length_equal':len(x)==len(y),'python_length':len(x),'native_length':len(y)}
            for i,(xx,yy) in enumerate(zip(x,y)): walk(xx,yy,path+'/'+str(i))
        elif any(re.fullmatch(pattern,path) for pattern in durations):
            excluded.append({'path':path,'python':x,'native':y,'reason':'fresh wall-clock measurement'})
        elif all(isinstance(v,(int,float)) and not isinstance(v,bool) for v in [x,y]):
            fields[path]=numeric_stats(x,y)
            fields[path].update(python=x,native=y)
        else:
            schemas[path]={'python_type':type(x).__name__,'native_type':type(y).__name__,
                           'equal':type(x) is type(y) and x==y}
    walk(a,b,'')
    return {'numeric_fields':fields,'schema_checks':schemas,'excluded_durations':excluded,
            'statistics':aggregate_stats(list(fields.values()))}


def npz_details(a,b):
    arrays={}
    with np.load(a,allow_pickle=False) as za, np.load(b,allow_pickle=False) as zb:
        result={'keys_equal':set(za.files)==set(zb.files),'python_only':sorted(set(za.files)-set(zb.files)),
                'native_only':sorted(set(zb.files)-set(za.files)),'arrays':arrays}
        for k in sorted(set(za.files)&set(zb.files)):
            x,y=za[k],zb[k]
            row={'python_shape':list(x.shape),'native_shape':list(y.shape),'shape_equal':x.shape==y.shape,
                 'python_dtype':str(x.dtype),'native_dtype':str(y.dtype),'dtype_equal':x.dtype==y.dtype}
            if x.dtype.kind in 'fiu' and y.dtype.kind in 'fiu': row.update(numeric_stats(x,y))
            else:
                row.update(element_count=int(x.size),equal=bool(np.array_equal(x,y)))
                if x.shape==y.shape:
                    ne=int(np.count_nonzero(x==y))
                    row.update(exact_count=ne,exact_ratio=ne/x.size if x.size else None)
            arrays[k]=row
    result['statistics']=aggregate_stats(list(arrays.values()))
    return result


# Keep the intervening text verbatim: no whitespace, wording, or rounding normalization.
MD_NUMBER = re.compile(r'(?<![\w.])[-+]?(?:(?:\d{1,3}(?:,\d{3})+|\d+)(?:\.\d*)?(?:[eE][+-]?\d+)?|\.\d+(?:[eE][+-]?\d+)?|nan|inf(?:inity)?)(?![\w.])', re.IGNORECASE)


def markdown_details(a,b):
    raw_a,raw_b=Path(a).read_bytes(),Path(b).read_bytes()
    def split(raw):
        text=raw.decode('utf-8')
        matches=list(MD_NUMBER.finditer(text))
        spans=[]
        end=0
        for match in matches:
            spans.append(text[end:match.start()]);end=match.end()
        spans.append(text[end:])
        tokens=[match.group() for match in matches]
        return spans,tokens,[float(t.replace(',','')) for t in tokens]
    sa,ta,va=split(raw_a);sb,tb,vb=split(raw_b)
    numbers={}
    for i,(x,y) in enumerate(zip(va,vb)):
        numbers[str(i)]={**numeric_stats(x,y),'python_token':ta[i],'native_token':tb[i]}
    result={'kind':'markdown','byte_exact':raw_a==raw_b,'python_bytes':len(raw_a),'native_bytes':len(raw_b),
            'nonnumeric_text_equal':sa==sb,'number_count_equal':len(ta)==len(tb),
            'number_structure_equal':len(ta)==len(tb) and sa==sb,
            'python_number_count':len(ta),'native_number_count':len(tb),'numeric_fields':numbers,
            'statistics':aggregate_stats(list(numbers.values()))}
    st=result['statistics']
    result['within_tolerance']=(result['number_structure_equal'] and st['nonfinite_mask_mismatch_fields']==0
                                and st['above_tolerance_count']==0)
    return result


def compare_markdown(a,b):
    detail=markdown_details(a,b)
    assert detail['number_count_equal'], f'{a.name}: Markdown numeric token counts differ'
    assert detail['nonnumeric_text_equal'], f'{a.name}: Markdown nonnumeric text/number structure differs'
    assert detail['statistics']['nonfinite_mask_mismatch_fields']==0, f'{a.name}: Markdown nonfinite masks differ'
    assert detail['statistics']['above_tolerance_count']==0, f'{a.name}: Markdown max abs {detail["statistics"]["max_abs_error"]} > {TOL}'
    return detail


def case_details(name):
    a,b=BASE/'python',BASE/'native'
    artifacts={}
    if name.startswith('locomotion'): specs=[(name+'/eval.json',(r'/eval_s',))]
    elif name in ['compare','objective']: specs=[(name+'.json',())]
    elif name=='certified-compare': specs=[]
    else: specs=[(name+'/timings.json',(r'/[^/]+/load_s',r'/[^/]+/extract_s',r'/[^/]+/score_s/[^/]+'))]
    for file,durations in specs:
        try: artifacts[file]=json_details(json.loads((a/file).read_text()),json.loads((b/file).read_text()),durations)
        except (OSError,ValueError,TypeError) as e: artifacts[file]={'diagnostic_error':str(e)}
    if name.startswith('certified-') and name!='certified-compare':
        files=sorted(set(p.name for p in (a/name).glob('*.npz')) | set(p.name for p in (b/name).glob('*.npz')))
        for f in files:
            try: artifacts[name+'/'+f]=npz_details(a/name/f,b/name/f)
            except (OSError,ValueError,TypeError) as e: artifacts[name+'/'+f]={'diagnostic_error':str(e)}
    md = name+'/eval.md' if name.startswith('locomotion') else name+'.md' if name in ['compare','objective'] else None
    if md:
        try:
            artifacts[md]=markdown_details(a/md,b/md)
        except OSError as e: artifacts[md]={'diagnostic_error':str(e)}
    leaves=[v for artifact in artifacts.values() for v in artifact.get('numeric_fields',artifact.get('arrays',{})).values()]
    return {'artifacts':artifacts,'statistics':aggregate_stats(leaves)}


def compare(selected):
    excluded=[]
    checked=[]
    failures={}
    details={}
    for name in selected:
        details[name]=case_details(name)
        try:
            a,b=BASE/'python',BASE/'native'
            ca=json.loads((a/f'{name}.command.json').read_text());cb=json.loads((b/f'{name}.command.json').read_text())
            assert ca['returncode'] == cb['returncode'] == 0, f'{name}: unsuccessful CLI run'
            for k in ['argv','cwd','environment','fixture_sha256','oracle_script_sha256']: assert ca[k] == cb[k], f'{name}: {k} differ'
            if name.startswith('locomotion'):
                compare_json(json.loads((a/name/'eval.json').read_text()),json.loads((b/name/'eval.json').read_text()),durations=(r'/eval_s',),excluded=excluded)
                compare_markdown(a/name/'eval.md',b/name/'eval.md')
            elif name in ['compare','objective']:
                compare_json(json.loads((a/f'{name}.json').read_text()),json.loads((b/f'{name}.json').read_text()))
                compare_markdown(a/f'{name}.md',b/f'{name}.md')
            elif name == 'certified-compare': compare_log(a/f'{name}.log',b/f'{name}.log')
            else:
                files=sorted(p.name for p in (a/name).glob('*.npz'))
                assert files and files == sorted(p.name for p in (b/name).glob('*.npz')), f'{name}: empty/different clip inventory'
                for f in files: compare_npz(a/name/f,b/name/f)
                compare_json(json.loads((a/name/'timings.json').read_text()),json.loads((b/name/'timings.json').read_text()),
                    durations=(r'/[^/]+/load_s',r'/[^/]+/extract_s',r'/[^/]+/score_s/[^/]+'),excluded=excluded)
            checked.append(name)
            details[name]['status']='pass'
        except (AssertionError, OSError, ValueError, StopIteration) as e:
            failures[name]=str(e)
            details[name].update(status='fail',failure=str(e))
    report={'absolute_tolerance':TOL,'relative_tolerance':0,'passed':checked,'failures':failures,'excluded_durations':excluded,'cases':details,
            'statistics':aggregate_stats([v for case in details.values() for artifact in case['artifacts'].values() for v in artifact.get('numeric_fields',artifact.get('arrays',{})).values()]),
            'aggregation_scope':'JSON numeric leaves, NPZ numeric elements, and Markdown numeric tokens; separately serialized representations are counted separately; booleans and text are checked exactly but excluded from numeric aggregates.',
            'exact_ratio_definition':'Equal numeric values including matching NaNs and same-sign infinities; not bit exact. Empty counts have null ratios. Error statistics use finite pairs only.',
            'policy':'Exact key/shape/dtype/non-finite masks. No metric normalization or timing-input exclusions. Markdown nonnumeric text and numeric-token structure exact, numeric tokens atol=1e-4; certified stdout skips only wall-duration table rows.'}
    write_json(BASE/'comparison.json',report)
    print(json.dumps({k:v for k,v in report.items() if k!='cases'},indent=2))
    print('Per-case/per-array/per-field details:', BASE/'comparison.json')
    assert not failures, 'Parity failed; see comparison.json'


def self_test():
    import tempfile
    def rejects(fn):
        try: fn()
        except AssertionError: return
        raise AssertionError('Comparator accepted a deliberate mismatch')
    compare_json({'n':3,'x':1.0},{'n':3,'x':1.00009})
    for bad in [{'n':3,'x':1.0002},{'n':3},{'n':3,'x':None},{'n':True,'x':1.0},{'n':3,'x':float('nan')}]:
        rejects(lambda bad=bad:compare_json({'n':3,'x':1.0},bad))
    compare_json({'eval_s':1.0},{'eval_s':200.0},durations=(r'/eval_s',))
    rejects(lambda:compare_json({'eval_s':1.0},{'eval_s':-1.0},durations=(r'/eval_s',)))
    rejects(lambda:compare_json({'solve_s':1.0},{'solve_s':2.0},durations=(r'/eval_s',)))
    with tempfile.TemporaryDirectory() as d:
        a,b=Path(d)/'a.npz',Path(d)/'b.npz'
        np.savez(a,x=np.array([1.,np.nan]))
        np.savez(b,x=np.array([1.00009,np.nan]));compare_npz(a,b)
        for x in [np.array([1.0002,np.nan]),np.array([1.,0.]),np.array([[1.,np.nan]]),np.array([1.,np.nan],dtype='f4')]:
            np.savez(b,x=x);rejects(lambda:compare_npz(a,b))
        np.savez(b,x=np.array([1.,np.nan]),unexpected=np.array(1));rejects(lambda:compare_npz(a,b))
    stats=numeric_stats([1.,2.,float('nan'),float('inf')],[1.,2.00005,float('nan'),float('inf')])
    assert stats['numeric_count']==4 and stats['finite_pair_count']==2
    assert stats['exact_count']==3 and stats['exact_ratio']==0.75
    assert abs(stats['max_abs_error']-0.00005)<1e-12 and abs(stats['mean_abs_error']-0.000025)<1e-12
    assert stats['python_nonfinite_count']==2 and stats['nan_mask_equal']
    assert numeric_stats([float('inf')],[-float('inf')])['posinf_mask_equal'] is False
    assert numeric_stats([],[])['exact_ratio'] is None
    assert numeric_stats([2**60],[2**60+1])['max_abs_error']==1
    detail=json_details({'eval_s':1.,'metric':[1.,2.]},{'eval_s':99.,'metric':[1.,2.00005]},(r'/eval_s',))
    assert detail['statistics']['numeric_count']==2 and len(detail['excluded_durations'])==1
    assert abs(detail['statistics']['mean_abs_error']-0.000025)<1e-12
    summary=aggregate_stats([stats,stats])
    assert summary['numeric_count']==8 and summary['exact_ratio']==0.75
    assert summary['max_abs_error']==stats['max_abs_error']
    with tempfile.TemporaryDirectory() as d:
        a,b=Path(d)/'a.md',Path(d)/'b.md'
        a.write_text('metric 3.0e-15 / 1.0; mask nan +inf -inf; count 1,000\n')
        b.write_text('metric 3.3e-15 / 1.00009; mask nan +inf -inf; count 1,000\n')
        md=compare_markdown(a,b)
        assert md['within_tolerance'] and not md['byte_exact'] and md['python_number_count']==6
        assert md['statistics']['exact_ratio']==4/6
        for text in [
            'metric 3.3e-15 / 1.0002; mask nan +inf -inf; count 1,000\n',
            'changed 3.3e-15 / 1.0; mask nan +inf -inf; count 1,000\n',
            'metric 3.3e-15 / 1.0; mask 0 +inf -inf; count 1,000\n',
            'metric 3.3e-15 / 1.0; mask nan -inf -inf; count 1,000\n',
            'metric 3.3e-15 / 1.0 2; mask nan +inf -inf; count 1,000\n',
            'metric 3.3e-15 / 1.0; mask nan +inf -inf; count 1,000  \n',
        ]:
            b.write_text(text);rejects(lambda:compare_markdown(a,b))
    print('Comparator mutation tests passed (metric/schema/dtype/shape/NaN/duration checks).')


class VerificationDeadline(Exception):
    """Total deadline, kept distinct from recoverable file/subprocess errors."""


def verify_native(binary, timeout, total_timeout):
    """One bounded CTest entry point. Comparison still runs after ordinary CLI failures."""
    def expired(signum, frame):
        raise VerificationDeadline(f'verify-native exceeded {total_timeout}s total timeout')
    (BASE/'comparison.json').unlink(missing_ok=True)
    previous=signal.signal(signal.SIGALRM, expired)
    signal.setitimer(signal.ITIMER_REAL,total_timeout)
    run_error=None
    try:
        try: run('native',list(cases()),binary,timeout)
        except (AssertionError,OSError,RuntimeError) as e: run_error=str(e)
        compare(list(cases()))
        if run_error: raise AssertionError(run_error)
    except VerificationDeadline as e:
        write_json(BASE/'comparison.json',{'passed':[],'failures':{'verify-native':str(e)},'timed_out':True})
        raise
    finally:
        signal.setitimer(signal.ITIMER_REAL,0)
        signal.signal(signal.SIGALRM,previous)


def main():
    global BASE
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['prepare','run','compare','verify-native','self-test'])
    p.add_argument('side',nargs='?',choices=['python','native'])
    p.add_argument('--binary',type=Path)
    p.add_argument('--base',type=Path,default=BASE,help='oracle workspace containing fixtures/, python/, and native/')
    p.add_argument('--total-timeout',type=float,default=600,help='verify-native whole invocation wall-time limit (seconds)')
    p.add_argument('--case',action='append',choices=list(cases()))
    p.add_argument('--timeout',type=int,default=300)
    a=p.parse_args()
    BASE=a.base.expanduser().resolve()
    if a.timeout<=0 or not math.isfinite(a.total_timeout) or a.total_timeout<=0: p.error('timeouts must be positive')
    if a.binary: a.binary=a.binary.expanduser().resolve()
    if a.action=='verify-native':
        if not a.binary or a.case or a.side: p.error('verify-native requires --binary and runs all cases; no side/--case')
        verify_native(a.binary,a.timeout,a.total_timeout)
        return
    if a.action=='prepare': prepare()
    elif a.action=='self-test': self_test()
    elif a.action=='compare': compare(a.case or list(cases()))
    elif a.action=='run':
        if not a.side or (a.side=='native' and not a.binary): p.error('run requires side; native requires --binary')
        run(a.side,a.case or list(cases()),a.binary,a.timeout)

if __name__ == '__main__': main()
