#!/usr/bin/env python3
"""Step2B validation-only sidecar. Frozen fixtures; unchanged reference scripts.

prepare: stage evaluator input results and case manifests (generation scripts live in --base).
run python/native: finite same-argument CLI runs and per-case snapshots.
compare: strict schemas/gates/nonfinite masks, numeric atol=1e-4, Markdown token/text structure.
verify-native: all native cases followed by comparison with a whole-action deadline.
"""
from pathlib import Path
import argparse,hashlib,importlib.util,json,math,os,shutil,signal,subprocess,time,fcntl
from contextlib import contextmanager
import numpy as np
ROOT=Path('/home/ubuntu/HPX_LOCO_2')
BASE=ROOT/'htmr-full-closure/batch2b-eval-parity'
REF=ROOT/'htmr-reference-emr'
PYTHON=ROOT/'htmr-oracle-env/bin/python'
spec=importlib.util.spec_from_file_location('batch2a_comparator',Path(__file__).with_name('test_batch2a_parity.py'))
P=importlib.util.module_from_spec(spec);spec.loader.exec_module(P)


def write(p,obj):P.write_json(p,obj)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def environment():return json.loads((BASE/'environment.json').read_text())
def hashes(root):return {str(p.relative_to(root)):sha(p) for p in sorted(root.rglob('*')) if p.is_file() and 'eval' not in p.relative_to(root).parts}

def cases():
    runs=BASE/'work/runs';out=BASE/'work/reports';hand=BASE/'fixtures/hand/grab_runs_active'
    shared=['--run',f'emr={runs}/hand_first','--run',f'dec={runs}/decoupled','--floating-ref',str(runs/'decoupled'),'--clips',str(BASE/'clips.json'),'--groups','--by-tag']
    cores=json.loads((BASE/'cores.json').read_text()) if (BASE/'cores.json').exists() else sorted(os.sched_getaffinity(0))[:2]
    res={}
    for name,flags in [('hoi-overwrite',['--overwrite']),('hoi-cache',[]),('hoi-no-f1',['--overwrite','--no-f1']),('hoi-scaled-guard',['--overwrite']),('hoi-scaled-allow',['--overwrite','--allow-scaled-object']),('hoi-workers',['--overwrite','--cores',','.join(map(str,cores))])]:
        args=list(shared)
        if name.startswith('hoi-scaled'):
            args=['--run',f'scaled={runs}/scaled','--floating-ref',str(runs/'decoupled'),'--clips',str(BASE/'clips.json'),'--groups','--by-tag']
        res[name]=('scripts/eval/hoi.py',['eval','hoi'],args+flags+['--out',str(out/name)])
    res['hand-active']=('scripts/eval/compare_dexterous_runs.py',['eval','compare-dexterous'],['--run',f'frax={hand}:contact_frax','--run',f'surface={hand}:contact_surface','--subset',f'active={BASE}/subset.json','--objective','0','--out',str(out/'hand-active')])
    for mode in ['exact','certified']:
        res['certified-'+mode]=('scripts/tools/check_certified_geometry.py',['tools','check-certified-geometry'],['--mode',mode,'--clips','s1/active','--hand-template','subject','--run-dir',str(hand),'--methods','contact_frax','contact_surface','--pen-fill','cavity','--out',str(out/('certified-'+mode))])
    res['certified-compare']=('scripts/tools/check_certified_geometry.py',['tools','check-certified-geometry'],['--compare',str(out/'certified-exact'),str(out/'certified-certified'),'--run-dir',str(hand)])
    res['locomotion-h2']=('scripts/eval/locomotion.py',['eval','locomotion'],['--run',f'h2={BASE}/fixtures/locomotion-h2','--out',str(out/'locomotion-h2')])
    return res


def prepare():
    evidence=json.loads((BASE/'active-contact-evidence.json').read_text())
    for row in evidence.values():
        assert sum(row['contact_frames'].values())>0 and sum(row['active_anchor_count'].values())>0
    for method in ['hand_first','decoupled']:
        for clip in ['s1_active','arctic_s01_box_use_01']:
            p=BASE/f'fixtures/hoi/{method}/{clip}.json'
            assert p.is_file(),f'Generate result first: {p}'
            row=json.loads(p.read_text());assert row['robot']==('unitree_g1_sharpa_wave' if method=='decoupled' else 'unitree_h2_sharpa_wave')
            with np.load(p.with_suffix('.npz')) as z:
                assert len(z['q'])==4 and len(z['frames'])==4
                if method=='decoupled':assert all('extra_floating_q_'+s in z.files for s in ['right','left'])
    hand=BASE/'fixtures/hand/grab_runs_active/s1_active.npz'
    with np.load(hand) as z:
        active=np.asarray(z['anchors_active'])
        assert active.any(), 'Hand fixture must contain active anchors'
        write(BASE/'hand-active-evidence.json',{'active_anchor_count':int(active.sum()),'frames_with_anchor':int(active.any(axis=1).sum()),'result_sha256':sha(hand)})
    target=BASE/'fixtures/hoi/scaled'
    shutil.copytree(BASE/'fixtures/hoi/hand_first',target,dirs_exist_ok=True)
    for p in target.glob('*.json'):
        row=json.loads(p.read_text());row['object_scale']=1.25
        row['meta']['validation_variant']='object_scale=1.25 guard test; stored poses unchanged'
        write(p,row)
    p=ROOT/'htmr-regression/emr-cli/h2-smplx3/dance1_subject2.npz'
    with np.load(p) as z:d={k:z[k] for k in z.files}
    meta=json.loads(str(d['meta_json']));meta['human_meta'].update(source='dance3.npz',source_root='data',frames=[0,3,1]);d['meta_json']=np.array(json.dumps(meta,sort_keys=True))
    dest=BASE/'fixtures/locomotion-h2';dest.mkdir(parents=True,exist_ok=True);np.savez(dest/'dance3.npz',**d)
    source=ROOT/'HT-MR/sample_data/lafan1_smplx/dance1_subject2.npz'
    with np.load(source) as z:d={k:z[k] for k in z.files}
    T=len(d['poses']);np.savez(BASE/'inputs/dance3.npz',**{k:v[:3] if v.ndim and len(v)==T else v for k,v in d.items()})
    write(BASE/'locomotion-provenance.json',{'source':str(source),'source_sha256':sha(source),'result':str(p),'result_sha256':sha(p),'operation':'first 3 source frames; existing H2 result unchanged except relative source path'})
    write(BASE/'subset.json',['s1_active'])
    write(BASE/'cores.json',sorted(os.sched_getaffinity(0))[:2])
    write(BASE/'cases.json',{k:{'script':s,'native_prefix':n,'argv':a} for k,(s,n,a) in cases().items()})
    write(BASE/'fixture-hashes.json',hashes(BASE/'fixtures'))
    print('Prepared',BASE,flush=True)


@contextmanager
def workspace_lock(root):
    """Serialize independent invocations before either deletes shared run/cache data."""
    root.mkdir(parents=True, exist_ok=True)
    with (root/'.parity.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


def check_reference_stability(root):
    """Do not silently bless regenerated or hash-dependent top-eight oracles."""
    expected=json.loads((root/'fixture-hashes.json').read_text())
    assert hashes(root/'fixtures')==expected, 'Frozen fixture changed; explicitly regenerate and review reference evidence'
    base=root/'python/hoi-overwrite/rows'
    for source in base.glob('*/*.json'):
        expected_pairs=json.loads(source.read_text())['self_pairs']
        for case in ['hoi-cache','hoi-no-f1','hoi-workers']:
            target=root/'python'/case/'rows'/source.relative_to(base)
            assert json.loads(target.read_text())['self_pairs']==expected_pairs, (
                'Nondeterministic reference self_pairs top-eight cutoff: '+str(target))


def run(side,selected,binary,timeout):
    env={**os.environ,**environment()};dest=BASE/side;dest.mkdir(parents=True,exist_ok=True)
    runs=BASE/'work/runs'
    if runs.exists():shutil.rmtree(runs)
    if any(name.startswith('hoi-') for name in selected):
        shutil.copytree(BASE/'fixtures/hoi',runs)
    else:runs.mkdir(parents=True,exist_ok=True)
    for p in runs.glob('*/eval'):shutil.rmtree(p)
    cache=Path(env['EMR_CACHE_DIR'])
    if cache.exists():shutil.rmtree(cache)
    fail=[]
    for name in selected:
        script,prefix,args=cases()[name];log=dest/(name+'.log');product=BASE/'work/reports'/name;snapshot=dest/name
        if snapshot.exists():shutil.rmtree(snapshot)
        (dest/(name+'.command.json')).unlink(missing_ok=True)
        if product.is_dir():shutil.rmtree(product)
        for ext in ['.json','.md']:product.with_suffix(ext).unlink(missing_ok=True)
        if name=='hoi-cache' and not list(runs.glob('*/eval/*.json')):
            prior=dest/'hoi-overwrite/rows'
            assert prior.exists(),'Run hoi-overwrite before standalone hoi-cache'
            for p in prior.glob('*/*.json'):
                to=runs/p.parent.name/'eval'/p.name;to.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,to)
        if name=='certified-compare':
            for dep in ['certified-exact','certified-certified']:
                source=dest/dep/'output';to=BASE/'work/reports'/dep
                assert source.exists(),f'Run {dep} first'
                if to.exists():shutil.rmtree(to)
                shutil.copytree(source,to)
        before={str(p.relative_to(runs)):sha(p) for p in runs.glob('*/eval/*.json')}
        command=([str(PYTHON),str(REF/script)] if side=='python' else [str(binary)]+prefix)+args
        t=time.monotonic()
        with log.open('w') as f:
            try:
                with subprocess.Popen(command,cwd=REF,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True) as proc:
                    try:rc=proc.wait(timeout=timeout)
                    except BaseException:
                        os.killpg(proc.pid,signal.SIGKILL);proc.wait();raise
            except subprocess.TimeoutExpired:rc=124
        rec={'command':command,'argv':args,'cwd':str(REF),'environment':environment(),'returncode':rc,'wall_s':time.monotonic()-t,'fixture_hashes':hashes(BASE/'fixtures'),'input_hashes':hashes(BASE/'inputs'),'source_sha256':sha(REF/script)}
        snapshot.mkdir(parents=True,exist_ok=True)
        if product.is_dir():shutil.copytree(product,snapshot/'output')
        for ext in ['.json','.md']:
            if product.with_suffix(ext).exists():shutil.copy2(product.with_suffix(ext),snapshot/('report'+ext))
        if name.startswith('hoi-'):
            for p in runs.glob('*/eval/*.json'):
                if (p.parent.parent.name=='scaled') != name.startswith('hoi-scaled'):continue
                to=snapshot/'rows'/p.parent.parent.name/p.name;to.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,to)
            if name=='hoi-cache':
                after={str(p.relative_to(runs)):sha(p) for p in runs.glob('*/eval/*.json')}
                rec['cache_unchanged']=bool(before) and before==after
                if not rec['cache_unchanged']:fail.append(name+': cache rewritten')
        if rc==0 and name.startswith('hoi-'):
            try:
                rows=[json.loads(p.read_text()) for p in (snapshot/'rows').glob('*/*.json')]
                assert len(rows)==(2 if name.startswith('hoi-scaled') else 4), 'Missing per-run clip rows'
                for row in rows:
                    assert row['hands_contact_frames']>0, 'Contact fixture has no contact frames'
                    if name=='hoi-no-f1':assert all(row[s+'_f1_5'] is None for s in ['right','left','hands'])
                    if name.startswith('hoi-scaled'):
                        assert row['object_scale_not_1'] is True
                        for side_ in ['right','left','hands']:
                            assert (row[side_+'_wrist_pos_obj'] is None)==(name=='hoi-scaled-guard')
                rec['behavior_checks']='passed'
            except (AssertionError,KeyError) as e:
                rec['behavior_checks']=str(e);fail.append(name+': '+str(e))
        write(dest/(name+'.command.json'),rec)
        print(side,name,'rc',rc,'seconds',round(rec['wall_s'],2),flush=True)
        if rc:fail.append(name)
    if fail:raise AssertionError(fail)


def check_exact_gates(a,b,path=''):
    if isinstance(a,dict) and isinstance(b,dict):
        for k in a.keys()&b.keys():
            if k in ['gates','gate_pass'] or k in ['pass','pass_r2','pass_count','pass_r2_count'] or k.startswith('gate:'):
                assert a[k]==b[k],f'{path}/{k}: exact gate verdict mismatch'
            check_exact_gates(a[k],b[k],path+'/'+k)
    elif isinstance(a,list) and isinstance(b,list):
        for i,(x,y) in enumerate(zip(a,b)):check_exact_gates(x,y,path+'/'+str(i))


def compare(selected):
    details={};failures={};allstats=[]
    for name in selected:
        a,b=BASE/'python'/name,BASE/'native'/name
        details[name]={'artifacts':{},'failures':[]}
        def fail(msg):details[name]['failures'].append(str(msg))
        try:
            x=json.loads((BASE/'python'/(name+'.command.json')).read_text());y=json.loads((BASE/'native'/(name+'.command.json')).read_text())
            assert x['returncode']==y['returncode']==0,'CLI failed'
            for k in ['argv','cwd','environment','fixture_hashes','input_hashes','source_sha256']:assert x[k]==y[k],f'{k} differs'
            if name.startswith('hoi-'):assert x['behavior_checks']==y['behavior_checks']=='passed','behavior checks failed'
            if name=='hoi-cache':assert x['cache_unchanged'] and y['cache_unchanged'],'cache not reused unchanged'
        except (AssertionError,OSError,KeyError) as e:fail(e)
        fa={str(p.relative_to(a)) for p in a.rglob('*') if p.is_file()};fb={str(p.relative_to(b)) for p in b.rglob('*') if p.is_file()}
        if fa!=fb:fail(f'Artifact inventory mismatch: {fa^fb}')
        if not fa and name!='certified-compare':fail('Empty output inventory')
        for f in sorted(fa&fb):
            try:
                if f.endswith('.json'):
                    x=json.loads((a/f).read_text());y=json.loads((b/f).read_text())
                    duration=(r'/eval_s',) if f.startswith('rows/') or f.endswith('/eval.json') else (r'/[^/]+/load_s',r'/[^/]+/extract_s',r'/[^/]+/score_s/[^/]+') if f.endswith('timings.json') else ()
                    detail=P.json_details(x,y,duration);details[name]['artifacts'][f]=detail
                    P.compare_json(x,y,durations=duration);check_exact_gates(x,y)
                elif f.endswith('.md'):
                    details[name]['artifacts'][f]=P.markdown_details(a/f,b/f);P.compare_markdown(a/f,b/f)
                elif f.endswith('.npz'):
                    details[name]['artifacts'][f]=P.npz_details(a/f,b/f);P.compare_npz(a/f,b/f)
                else:assert (a/f).read_bytes()==(b/f).read_bytes(),f'Bytes differ: {f}'
            except (AssertionError,OSError,ValueError,TypeError) as e:fail(f'{f}: {e}')
        if name=='certified-compare':
            try:P.compare_log(BASE/'python'/(name+'.log'),BASE/'native'/(name+'.log'))
            except (AssertionError,OSError,StopIteration) as e:fail(e)
        stats=[v for art in details[name]['artifacts'].values() for v in art.get('numeric_fields',art.get('arrays',{})).values()]
        details[name]['statistics']=P.aggregate_stats(stats);allstats+=stats
        details[name]['status']='fail' if details[name]['failures'] else 'pass'
        if details[name]['failures']:failures[name]=details[name]['failures']
    report={'atol':1e-4,'rtol':0,'cases':details,'failures':failures,'statistics':P.aggregate_stats(allstats),'policy':'Exact schema/NPZ dtype/shape/nonfinite masks and gate verdicts; Markdown text/token structure exact with numeric tolerance. Only fresh eval_s and certified extraction/scoring wall durations excluded.'}
    write(BASE/'comparison.json',report);print(json.dumps({'failures':failures,'statistics':report['statistics']},indent=2))
    assert not failures,'See comparison.json'


def self_test():
    P.self_test()
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        with workspace_lock(Path(td)):
            try:
                with workspace_lock(Path(td)):
                    raise AssertionError('Concurrent workspace owner admitted')
            except BlockingIOError:
                pass
        with workspace_lock(Path(td)):
            pass
    check_exact_gates({'gates':{'x':False},'pass':0.},{'gates':{'x':False},'pass':0.})
    try:check_exact_gates({'pass':0.},{'pass':1e-8})
    except AssertionError:pass
    else:raise AssertionError('Gate tolerance accidentally accepted')
    def rejects(fn):
        try:fn()
        except AssertionError:return
        raise AssertionError('Mutation was incorrectly accepted')
    for key in ['gates','gate_pass','pass','pass_r2']:
        rejects(lambda key=key:check_exact_gates({key:0.0},{key:1e-8}))
    for value in [float('nan'),float('inf'),-1.0]:
        rejects(lambda value=value:P.compare_json({'eval_s':1.0},{'eval_s':value},durations=(r'/eval_s',)))
    rejects(lambda:P.compare_json({'solve_s':1.0},{'solve_s':1.001},durations=(r'/eval_s',)))
    rejects(lambda:P.compare_json({'metrics':{'eval_s':1.0}},{'metrics':{'eval_s':1.001}},durations=(r'/eval_s',)))
    rejects(lambda:P.compare_json({'metric':float('inf')},{'metric':float('-inf')}))
    rejects(lambda:P.compare_json({'metric':float('nan')},{'metric':0.0}))
    print('Step2B exact gates, nonfinite masks and duration boundary tests passed')


def main():
    global BASE
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['prepare','run','compare','verify-native','self-test']);p.add_argument('side',nargs='?',choices=['python','native'])
    p.add_argument('--base',type=Path,default=BASE);p.add_argument('--binary',type=Path);p.add_argument('--case',action='append');p.add_argument('--timeout',type=int,default=300);p.add_argument('--total-timeout',type=int,default=1800)
    a=p.parse_args();BASE=a.base.resolve()
    if a.timeout<=0 or a.total_timeout<=0:p.error('positive timeout required')
    selected=a.case or list(cases())
    if any(x not in cases() for x in selected):p.error('unknown case')
    if a.action=='prepare':prepare()
    elif a.action=='self-test':self_test()
    elif a.action=='compare':compare(selected)
    elif a.action=='run':
        if not a.side or (a.side=='native' and not a.binary):p.error('side and native --binary required')
        with workspace_lock(BASE):
            run(a.side,selected,a.binary.resolve() if a.binary else None,a.timeout)
    else:
        if not a.binary or a.case:p.error('verify-native needs --binary and runs all cases')
        def expired(*args):raise P.VerificationDeadline('Step2B total timeout')
        signal.signal(signal.SIGALRM,expired);signal.alarm(a.total_timeout)
        try:
            with workspace_lock(BASE):
                check_reference_stability(BASE)
                try:run('native',selected,a.binary.resolve(),a.timeout)
                except AssertionError:pass
                compare(selected)
        finally:signal.alarm(0)
if __name__=='__main__':main()
