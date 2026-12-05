#!/usr/bin/env python3
"""Step3B same-argv visualization oracle. Synthetic fixtures; measured pixels, no equality claim.

prepare; run python [--raw]; freeze-python; verify-native --binary BIN --capture-binary BIN.
Raw observer comparisons use the video prefix; PNG comparisons cover sheets/stills.
"""
from pathlib import Path
import argparse, contextlib, fcntl, hashlib, json, os, re, shutil, signal, subprocess, time
from fractions import Fraction
import numpy as np
from PIL import Image
ROOT = Path('/home/ubuntu/HPX_LOCO_2')
REF = ROOT/'htmr-reference-emr'
PYTHON = ROOT/'htmr-oracle-env/bin/python'
BASE = ROOT/'htmr-full-closure/batch3b-vis-parity'
EVIDENCE = ROOT/'HT-MR/docs/evidence/batch3b-vis-dex-hoi-compare-parity.json'

def write(p, data):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')

def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def hashes(p): return {str(x.relative_to(p)):sha(x) for x in sorted(p.rglob('*')) if x.is_file() and '__pycache__' not in x.parts}
def read(p): return json.loads(p.read_text())

@contextlib.contextmanager
def lock(b):
    b.mkdir(parents=True, exist_ok=True)
    with (b/'.parity.lock').open('a') as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try: yield
        finally: fcntl.flock(f, fcntl.LOCK_UN)

def cases(b):
    result = {}
    all3 = ['contact_frax','contact_surface','interaction_mesh']
    for name, script, labels, methods, folder in [
        ('dex-all3','dexterous',['s1_fixture'],all3,'paired'),
        ('dex-active-concat','dexterous',['s1_active','s1_repeat'],all3[:2],'active'),
        ('bimanual-all3-concat','dexterous_bimanual',['s1_fixture','s1_repeat'],all3,'paired')]:
        out = b/'work'/name
        args = ['--run-dir',str(b/'fixtures'/folder),'--clips',*labels,'--methods',*methods,
                '--grab-root',str(b/'inputs'/('grab-paired' if folder=='paired' else 'grab')),
                '--mano-dir',str(b/'inputs'/('grab-paired/mano' if folder=='paired' else 'synthetic-mano')),
                '--width','240','--height','180','--max-frames','4','--jobs','1','--threads','1','--speed','1.25','--out-dir',str(out)]
        videos = [f"{label}_{'bimanual_' if script.endswith('bimanual') else ''}{'_'.join(methods)}.mp4" for label in labels]
        artifacts = list(videos)
        if script=='dexterous': artifacts += [str(Path(p).with_suffix('.json')) for p in videos]
        if len(labels)>1:
            args += ['--concat','combined.mp4']; artifacts += ['combined.mp4','combined.txt']
        result[name] = dict(script=f'scripts/visualize/{script}.py', native_prefix=['visualize',script.replace('_','-')],argv=args,output=str(out),videos=videos,artifacts=artifacts,frames=4,fps=37.5,raw_frames=4*len(labels))
    for name, annotated, flags in [
        ('hoi-base',False,[]),('hoi-eval-colors',True,[]),
        ('hoi-sheet-only',True,['--sheet-only','--single-view'])]:
        out=b/'work'/name
        folder=b/'fixtures'/('hoi-eval' if annotated else 'hoi')
        args=['--run',f'hand_first={folder}/hand_first/s1_active.npz','--run',f'decoupled={folder}/decoupled/s1_active.npz',
              '--width','200','--height','160','--stride','1','--sheet-frames','2','--sheet-scale','0.75',
              '--still','0','1','2','3','99',*flags,'--out',str(out)]
        videos=[] if '--sheet-only' in flags else ['s1_active.mp4']
        artifacts=[*videos,'s1_active_sheet.png',*[f's1_active_f{x:04d}.png' for x in [0,1,2,3,99]]]
        result[name]=dict(script='scripts/visualize/hoi_compare.py',native_prefix=['visualize','hoi-compare'],argv=args,output=str(out),videos=videos,artifacts=artifacts,frames=4,fps=30.,raw_frames=4 if videos else 0)
    return result

CAPTURE = '''from pathlib import Path
import os,sys,runpy,json,numpy as np
from extreme_motion_retargeting.vis import video
from extreme_motion_retargeting.vis.render import Scene
root=Path(os.environ['HTMR_VIS_RAW_CAPTURE']);root.mkdir(parents=True,exist_ok=True)
original=video.write_mp4
mesh=Scene.add_mesh
counts={}
def add_mesh(self,*a,**kw):
 c=tuple(kw.get('color',()))
 for name,value in [('gate',(0.9,0.12,0.12)),('hover',(0.95,0.9,0.1))]:
  if c==value:counts[name]=counts.get(name,0)+1
 return mesh(self,*a,**kw)
Scene.add_mesh=add_mesh
def writer(path,frames,**kw):
 captured=[]
 def observed():
  for im in video._frames(frames):
   captured.append(im.copy());yield im
 result=original(path,observed(),**kw)
 np.save(root/(Path(path).stem+'.npy'),np.stack(captured))
 (root/(Path(path).stem+'.observer.json')).write_text(json.dumps({'frames':len(captured),'shape':list(captured[0].shape),'scene_color_calls':counts}))
 return result
video.write_mp4=writer
script=sys.argv[1];sys.argv=sys.argv[1:];runpy.run_path(script,run_name='__main__')
'''

def prepare(b):
    assert not (b/'frozen-python-manifest.json').exists(), 'Refuse to overwrite frozen oracle'
    source=ROOT/'htmr-full-closure/batch2b-eval-parity'
    shutil.copytree(source/'inputs',b/'inputs',dirs_exist_ok=True)
    paired=ROOT/'htmr-full-closure/batch1b-cli-parity/python/grab_to_robot_hand/grab_runs_sharpa'
    shutil.copytree(paired,b/'fixtures/paired',dirs_exist_ok=True)
    # Stage the exact Step1B GRAB source; Step3A uses a longer variant.
    shutil.copytree(Path('/tmp/hoi-grab-input-oracle'),b/'inputs/grab-paired',dirs_exist_ok=True)
    shutil.copytree(source/'fixtures/hand/grab_runs_active',b/'fixtures/active',dirs_exist_ok=True)
    for folder,old in [('paired','s1_fixture'),('active','s1_active')]:
        for suffix in ['', '_left']:
            for ext in ['.json','.npz']:
                p=b/'fixtures'/folder/(old+suffix+ext)
                if p.exists(): shutil.copy2(p,p.with_name('s1_repeat'+suffix+ext))
    for method in ['hand_first','decoupled']:
        for folder in ['hoi','hoi-eval']:
            for ext in ['.npz','.json']:
                src=source/'fixtures/hoi'/method/('s1_active'+ext)
                dst=b/'fixtures'/folder/method/src.name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,dst)
        # Explicit synthetic eval annotations, NOT evaluation results or quality claims.
        ev={'right_hand_obj_gt5_list':[1,3],'left_hand_obj_gt5_list':[],
            'right_hover_break_list':[2,3],'left_hover_break_list':[],
            'right_hand_obj_max':8.5,'right_hand_obj_worst_frame':1,
            'left_hand_obj_max':6.5,'left_hand_obj_worst_frame':3,
            'right_wrist_rot_obj_max':45.,'right_wrist_rot_obj_worst_frame':2}
        write(b/'fixtures/hoi-eval'/method/'eval/s1_active.json',ev)
    env=read(source/'environment.json')
    for k,v in list(env.items()):
        if str(source/'inputs') in v: env[k]=v.replace(str(source/'inputs'),str(b/'inputs'))
    env.update(EMR_CACHE_DIR=str(b/'cache'),EMR_OUTPUTS_DIR=str(b/'work'),IMAGEIO_FFMPEG_EXE='/usr/bin/ffmpeg')
    env['PYTHONPATH']+=':'+str(ROOT/'htmr-full-closure/batch3a-vis-parity/python-deps')
    write(b/'environment.json',env);write(b/'cases.json',cases(b));(b/'capture_raw.py').write_text(CAPTURE)
    contact={}
    for p in (b/'fixtures').glob('*/*.npz'):
        with np.load(p) as z:
            if 'anchors_active' in z:
                active=z['anchors_active'];contact[str(p.relative_to(b))]={'active_anchor_frame_entries':int(active.sum()),'frames_with_active_anchors':int(active.any(1).sum()),'frames':len(active),'sha256':sha(p)}
    assert contact['fixtures/active/s1_active.npz']['active_anchor_frame_entries']>0
    write(b/'fixture-provenance.json',{'hand_pair_source':str(paired),'active_source':str(source/'fixtures/hand/grab_runs_active'),
      'hoi_source':str(source/'fixtures/hoi'),'grab_pair_source':'/tmp/hoi-grab-input-oracle',
      'synthetic_variants':'s1_repeat aliases the original stored result/sequence for real two-file concat. HOI eval lists are deliberately synthetic: frame0 normal, frame1 gate red, frame2 hover yellow, frame3 both (red priority). No evaluator-quality claim.',
      'limitations':['Synthetic clips only, four frames. Step1B paired stored anchors are empty; Step2B active run separately exercises anchor rendering.','No real-dataset acceptance or universal pixel equivalence claim.'], 'stored_contacts':contact})
    write(b/'fixture-hashes.json',{'inputs':hashes(b/'inputs'),'fixtures':hashes(b/'fixtures')})
    print('Prepared',b,flush=True)

def frozen_inventory(b):
    d={}
    for folder in ['inputs','fixtures','python','python-raw']:
        d.update({folder+'/'+k:v for k,v in hashes(b/folder).items()})
    for f in ['environment.json','cases.json','capture_raw.py','fixture-provenance.json','fixture-hashes.json']: d[f]=sha(b/f)
    return d

def verify_fixtures(b):
    assert read(b/'fixture-hashes.json')=={'inputs':hashes(b/'inputs'),'fixtures':hashes(b/'fixtures')}, 'Fixture content changed'

def verify_frozen(b):
    assert read(b/'frozen-python-manifest.json')['files']==frozen_inventory(b), 'Frozen oracle changed'

def video(p):
    cmd=['ffprobe','-v','error','-select_streams','v:0','-count_frames','-show_entries','stream=width,height,avg_frame_rate,nb_read_frames,codec_name,pix_fmt','-of','json',str(p)]
    s=json.loads(subprocess.check_output(cmd,timeout=60))['streams'][0]
    raw=subprocess.check_output(['ffmpeg','-v','error','-threads','1','-i',str(p),'-f','rawvideo','-pix_fmt','rgb24','-'],timeout=60)
    arr=np.frombuffer(raw,np.uint8).reshape(-1,int(s['height']),int(s['width']),3)
    assert len(arr)==int(s['nb_read_frames'])
    return arr,dict(shape=list(arr.shape),fps=float(Fraction(s['avg_frame_rate'])),codec=s['codec_name'],pix_fmt=s['pix_fmt'],sha256=sha(p))

def collect_native_raw(out,c):
    entries=[]
    for p in out.glob('frame-*.ppm'):
        m=re.fullmatch(r'frame-(\d+)\.ppm',p.name);assert m,p
        entries.append((int(m[1]),p))
    entries.sort()
    assert [i for i,p in entries]==list(range(len(entries))), 'Noncontiguous raw observer frames'
    assert len(entries)>=c['raw_frames'], 'Missing raw video frames'
    shapes=[]
    for _,p in entries:
        with Image.open(p) as im:
            assert im.mode=='RGB' and im.format=='PPM';shapes.append([im.height,im.width,3])
    for i,v in enumerate(c['videos']):
        segment=entries[i*c['frames']:(i+1)*c['frames']]
        arrays=np.stack([np.asarray(Image.open(p)).copy() for _,p in segment])
        np.save(out/(Path(v).stem+'.npy'),arrays)
    write(out/'observer.json',{'total_frames':len(entries),'shapes':shapes,'video_prefix_frames':c['raw_frames'],'remaining_frames':'HOI observer sheet/still calls; canonical PNG comparison covers these.'})

def run(b,side,selected,binary,capture_binary,raw,timeout):
    verify_fixtures(b)
    failures={}
    for name in selected:
        c=cases(b)[name];out=b/(side+'-raw' if raw else side)/name
        if out.exists(): shutil.rmtree(out)
        out.mkdir(parents=True)
        product=Path(c['output'])
        if product.exists(): shutil.rmtree(product)
        env={**os.environ,**read(b/'environment.json')};env.pop('HTMR_VIS_RAW_CAPTURE',None)
        if raw:env['HTMR_VIS_RAW_CAPTURE']=str(out)
        command=([str(PYTHON),*([str(b/'capture_raw.py')] if raw else []),str(REF/c['script'])] if side=='python' else [str(capture_binary if raw else binary),*c['native_prefix']])+c['argv']
        rec={'command':command,'argv':c['argv'],'cwd':str(REF),'environment':read(b/'environment.json'),'executable_sha256':sha(Path(command[0]).resolve()),'script_sha256':sha(REF/c['script']),'helper_sha256':sha(Path(__file__)),'fixture_hashes':read(b/'fixture-hashes.json'),'raw':raw}
        start=time.monotonic()
        try:
            with (out/'run.log').open('w') as f:
                with subprocess.Popen(command,cwd=REF,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True) as p:
                    try:rec['returncode']=p.wait(timeout=timeout)
                    except BaseException:
                        os.killpg(p.pid,signal.SIGKILL);p.wait();raise
            assert rec['returncode']==0,'CLI failed'
            actual=sorted(str(p.relative_to(product)) for p in product.rglob('*') if p.is_file())
            assert actual==sorted(c['artifacts']),f'Output inventory: {actual} expected {sorted(c["artifacts"])}'
            shutil.copytree(product,out/'artifacts')
            meta={}
            for v in [x for x in c['artifacts'] if x.endswith('.mp4')]:
                arr,m=video(out/'artifacts'/v)
                expected=c['frames']*(len(c['videos']) if v=='combined.mp4' else 1)
                assert len(arr)==expected and m['fps']==c['fps'],(v,m,expected,c['fps'])
                np.save(out/(Path(v).stem+'.decoded.npy'),arr);meta[v]=m
            write(out/'videos.json',meta)
            if 's1_active_f0099.png' in c['artifacts']:
                assert np.array_equal(np.asarray(Image.open(product/'s1_active_f0003.png')),np.asarray(Image.open(product/'s1_active_f0099.png'))),'Still clamping differs'
            if raw and side=='native':collect_native_raw(out,c)
            if raw and side=='python':
                for v in c['videos']:assert len(np.load(out/(Path(v).stem+'.npy')))==c['frames']
            rec['status']='pass'
        except (AssertionError,OSError,ValueError,subprocess.SubprocessError) as e:
            rec['status']='fail';rec['error']=str(e);failures[name]=str(e)
        finally:
            rec['wall_s']=time.monotonic()-start;write(out/'command.json',rec)
        print(side+('-raw' if raw else ''),name,rec['status'],round(rec['wall_s'],2),rec.get('error',''),flush=True)
    return failures

def pixels(x,y):
    assert x.shape==y.shape and x.dtype==y.dtype==np.uint8, f'RGB shape/dtype mismatch {x.shape} {y.shape}'
    d=np.abs(x.astype(np.int16)-y.astype(np.int16));frames=d if d.ndim==4 else d[None]
    return {'shape':list(x.shape),'scalar_count':int(d.size),'mae':float(d.mean()),'mean_abs_rgb':float(d.mean()),'max_abs_error':int(d.max()),'max_abs_rgb':int(d.max()),'exact_scalar_ratio':float((d==0).mean()),'per_frame_mae':[float(v.mean()) for v in frames]}

def compare(b,selected,require_raw=True):
    report={'schema':1,'status':'measured','policy':'Same argv/cwd/environment/fixtures; exact inventory, metadata and JSON/TXT. Pixel measurements plus explicit empirical per-frame guards: decoded <=0.25, raw/PNG <=0.025 RGB levels. These Step3A budgets are regression guards, not whole-image equality or universal acceptance.','cases':{},'failures':{},'fixture_provenance':read(b/'fixture-provenance.json'),'behavior_validation':read(b/'behavior-validation.json') if (b/'behavior-validation.json').exists() else {},'eval_annotation_image_effect':read(b/'oracle-status.json').get('eval_annotation_image_effect',{}),'frozen_python_manifest_sha256':sha(b/'frozen-python-manifest.json')}
    for name in selected:
        c=cases(b)[name];p=b/'python'/name;n=b/'native'/name;d={'artifacts':{}};errors=[]
        try:
            pc,nc=read(p/'command.json'),read(n/'command.json')
            assert pc['status']==nc['status']=='pass'
            for key in ['argv','cwd','environment','script_sha256','fixture_hashes']:assert pc[key]==nc[key],key
            pm,nm=read(p/'videos.json'),read(n/'videos.json')
            for v in pm:
                for k in ['shape','fps','codec','pix_fmt']:assert pm[v][k]==nm[v][k],(v,k)
            for f in c['artifacts']:
                if f.endswith('.mp4'):
                    data=pixels(np.load(p/(Path(f).stem+'.decoded.npy')),np.load(n/(Path(f).stem+'.decoded.npy')));budget=.25
                elif f.endswith('.png'):
                    data=pixels(np.asarray(Image.open(p/'artifacts'/f).convert('RGB')),np.asarray(Image.open(n/'artifacts'/f).convert('RGB')));budget=.025
                elif f.endswith('.json'):
                    assert read(p/'artifacts'/f)==read(n/'artifacts'/f),(f,'JSON mismatch');d['artifacts'][f]={'exact_json':True};continue
                else:
                    assert (p/'artifacts'/f).read_bytes()==(n/'artifacts'/f).read_bytes(),(f,'bytes mismatch');d['artifacts'][f]={'exact_bytes':True};continue
                d['artifacts'][f]=data
                if max(data['per_frame_mae'])>budget:errors.append(f'{f}: per-frame MAE exceeds {budget}')
            if require_raw:
                pr,nr=b/'python-raw'/name,b/'native-raw'/name
                prc,nrc=read(pr/'command.json'),read(nr/'command.json')
                assert prc['status']==nrc['status']=='pass'
                for key in ['argv','cwd','environment','script_sha256','fixture_hashes']:assert prc[key]==nrc[key]==pc[key],key
                for v in c['videos']:
                    x,y=np.load(pr/(Path(v).stem+'.npy')),np.load(nr/(Path(v).stem+'.npy'))
                    data=pixels(x,y);d['artifacts'][v+'.raw']=data
                    if max(data['per_frame_mae'])>.025:errors.append(v+': raw per-frame MAE exceeds 0.025')
        except (AssertionError,OSError,KeyError,ValueError) as e:errors.append(str(e) or type(e).__name__)
        d['status']='fail' if errors else 'pass';d['failures']=errors;report['cases'][name]=d
        if errors:report['failures'][name]=errors
    status=read(b/'oracle-status.json')
    report['color_observer']={k:v for k,v in status.items() if k.endswith('_color_observer')}
    for side,effect in report['eval_annotation_image_effect'].items():
        if effect.get('0',{}).get('changed_pixels')!=0 or any(effect.get(str(t),{}).get('changed_pixels',0)<=0 for t in [1,2,3]):
            report['failures'][side+'-eval-effect']=['Controlled annotation effect not exercised']
    observer=report['color_observer'].get('python_color_observer',{}).get('scene_color_calls',{})
    if not observer.get('gate') or not observer.get('hover'):report['failures']['python-color-observer']=['Gate/hover color mesh calls absent']
    summary={}
    for kind in ['decoded_video','raw_video','png']:
        values=[v for d in report['cases'].values() for f,v in d['artifacts'].items() if 'scalar_count' in v and (f.endswith('.mp4') if kind=='decoded_video' else f.endswith('.raw') if kind=='raw_video' else f.endswith('.png'))]
        count=sum(v['scalar_count'] for v in values)
        if count:summary[kind]={'scalar_count':count,'mae':sum(v['mae']*v['scalar_count'] for v in values)/count,'max_abs_error':max(v['max_abs_error'] for v in values),'exact_scalar_ratio':sum(v['exact_scalar_ratio']*v['scalar_count'] for v in values)/count,'artifact_count':len(values)}
    for value in summary.values():
        value['mean_abs_rgb']=value['mae'];value['max_abs_rgb']=value['max_abs_error']
    report['pixel_summary']=summary
    report['diagnostic_notes']=['Active-contact raw pixel differences are measured separately from encoding; decoded amplification must not be presented as a renderer-level error.','Canonical concat comparisons count the joined frames again; aggregate scalar counts describe inspected artifacts, not unique source frames.']
    for name,c in cases(b).items():
        for v in c['videos']:
            pr,nr=b/'python-raw'/name/(Path(v).stem+'.npy'),b/'native-raw'/name/(Path(v).stem+'.npy')
            if pr.exists() and nr.exists():
                x,y=np.load(pr),np.load(nr)
                if x.shape==y.shape:
                    idx=np.argwhere(x!=y)
                    if 0<len(idx)<=20:
                        report['cases'][name].setdefault('sparse_raw_differences',{})[v]={'scalar_count':len(idx),'indices_t_y_x_channel':idx.tolist(),'python_native_values':[[int(x[tuple(i)]),int(y[tuple(i)])] for i in idx]}

    report['status']='fail' if report['failures'] else 'pass'
    # Preserve parent-owned regression additions across explicit re-comparison.
    if EVIDENCE.exists():
        previous=read(EVIDENCE)
        for key,value in previous.items():
            if key not in report and ('regression' in key or key in ['ctest','final_validation']):report[key]=value
    write(b/'comparison.json',report);write(EVIDENCE,report)
    print(json.dumps({'status':report['status'],'failures':report['failures']},indent=2),flush=True)
    return report['failures']

def oracle_status(b):
    report={'schema':1,'status':'oracle_preparation_only','parity_claim':False,'base':str(b),'fixture_provenance':read(b/'fixture-provenance.json'),'cases':{}}
    for name,c in cases(b).items():
        d={}
        for side in ['python','python-raw','native','native-raw']:
            p=b/side/name/'command.json'
            if p.exists():d[side]=read(p)
        report['cases'][name]=d
    # Measured image effect of controlled eval annotations; same geometry/camera/labels.
    effects={}
    for side in ['python','native']:
        normal=b/side/'hoi-base/artifacts';colored=b/side/'hoi-eval-colors/artifacts'
        if normal.exists() and colored.exists():
            effects[side]={}
            for t in range(4):
                f=f's1_active_f{t:04d}.png'
                if not (normal/f).exists() or not (colored/f).exists():continue
                x=np.asarray(Image.open(normal/f));y=np.asarray(Image.open(colored/f))
                effects[side][str(t)]=pixels(x,y)
                effects[side][str(t)]['changed_pixels']=int(np.any(x!=y,axis=-1).sum())
    report['eval_annotation_image_effect']=effects
    for side in ['python','native']:
        p=b/(side+'-raw')/'hoi-eval-colors/s1_active.observer.json'
        if p.exists():report[side+'_color_observer']=read(p)
    write(b/'oracle-status.json',report);write(EVIDENCE,report)
    return report

def behavior_validation(b,side,binary,timeout):
    """Named finite CLI behavior checks; never alter canonical snapshots."""
    records={}
    env={**os.environ,**read(b/'environment.json')}
    for name in ['dex-active-concat','bimanual-all3-concat']:
        c=cases(b)[name];args=list(c['argv']);out=b/'behavior-work'/side/name
        args[args.index('--out-dir')+1]=str(out)
        args[args.index('--jobs')+1]='2'
        if out.exists():shutil.rmtree(out)
        def invoke(label):
            cmd=([str(PYTHON),str(REF/c['script'])] if side=='python' else [str(binary),*c['native_prefix']])+args
            log=b/'behavior-logs'/side/(name+'-'+label+'.log');log.parent.mkdir(parents=True,exist_ok=True)
            start=time.monotonic()
            with log.open('w') as f:
                with subprocess.Popen(cmd,cwd=REF,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True) as proc:
                    try:rc=proc.wait(timeout=timeout)
                    except BaseException:os.killpg(proc.pid,signal.SIGKILL);proc.wait();raise
            assert rc==0,(name,label,str(log))
            return {'command':cmd,'returncode':rc,'wall_s':time.monotonic()-start,'log':str(log)}
        q=invoke('jobs2')
        assert sorted(p.name for p in out.iterdir())==sorted(c['artifacts'])
        measurements={}
        for v in c['videos']+['combined.mp4']:
            arr,meta=video(out/v);canonical=np.load(b/side/name/(Path(v).stem+'.decoded.npy'))
            measurements[v]=pixels(canonical,arr)
            assert measurements[v]['max_abs_error']==0,'jobs2 differs from canonical jobs1'
        rec={'jobs2':q,'jobs1_vs_jobs2_decoded':measurements}
        if name=='dex-active-concat':
            before={v:{'mtime_ns':(out/v).stat().st_mtime_ns,'sha256':sha(out/v)} for v in c['videos']}
            skipped=invoke('skip-existing')
            after={v:{'mtime_ns':(out/v).stat().st_mtime_ns,'sha256':sha(out/v)} for v in c['videos']}
            assert before==after,'Existing clips rewritten'
            assert '0 to render' in Path(skipped['log']).read_text(),'Skip queue not empty'
            rec['skip_existing']={'run':skipped,'unchanged_mtime_and_hash':True,'before':before,'after':after}
        records[name]=rec
    p=b/'behavior-validation.json';data=read(p) if p.exists() else {};data[side]=records;write(p,data)
    print(side,'jobs2 and skip-existing checks passed',flush=True)

def main():
    global EVIDENCE
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action',choices=['prepare','run','freeze-python','compare','verify-native','status','behavior'])
    ap.add_argument('side',nargs='?',choices=['python','native']);ap.add_argument('--base',type=Path,default=BASE)
    ap.add_argument('--binary',type=Path);ap.add_argument('--capture-binary',type=Path);ap.add_argument('--case',action='append')
    ap.add_argument('--raw',action='store_true');ap.add_argument('--timeout',type=int,default=300);ap.add_argument('--total-timeout',type=int,default=1800)
    a=ap.parse_args();b=a.base.resolve();selected=a.case or list(cases(b))
    # CTest verification records belong to its external workspace, not the
    # committed acceptance report (oracle_status would erase its regression).
    if a.action=='verify-native':EVIDENCE=b/'regression-evidence.json'
    if set(selected)-cases(b).keys():ap.error('unknown case')
    if min(a.timeout,a.total_timeout)<=0:ap.error('positive timeout required')
    with lock(b):
        if a.action=='prepare':prepare(b);oracle_status(b)
        elif a.action=='status':oracle_status(b)
        elif a.action=='behavior':
            if not a.side or (a.side=='native' and not a.binary):ap.error('behavior needs side and native binary')
            behavior_validation(b,a.side,a.binary,a.timeout)
        elif a.action=='freeze-python':
            assert not (b/'frozen-python-manifest.json').exists(),'Already frozen'
            for name in cases(b):
                for side in ['python','python-raw']:
                    assert read(b/side/name/'command.json')['status']=='pass'
                    assert read(b/side/name/'command.json')['fixture_hashes']==read(b/'fixture-hashes.json')
            write(b/'frozen-python-manifest.json',{'files':frozen_inventory(b)});oracle_status(b)
        elif a.action=='run':
            if not a.side:ap.error('side required')
            if a.side=='native':
                verify_frozen(b)
                if not (a.capture_binary if a.raw else a.binary):ap.error('native binary required')
            elif (b/'frozen-python-manifest.json').exists():ap.error('Refuse to modify frozen Python reference')
            failed=run(b,a.side,selected,a.binary,a.capture_binary,a.raw,a.timeout);oracle_status(b)
            if failed:raise SystemExit(1)
        elif a.action=='compare':
            verify_frozen(b)
            if compare(b,selected):raise SystemExit(1)
        else:
            if not a.binary or not a.capture_binary or a.case:ap.error('verify-native requires both binaries and all cases')
            verify_frozen(b)
            def expired(*_):raise TimeoutError('Whole verification deadline exceeded')
            old=signal.signal(signal.SIGALRM,expired);signal.alarm(a.total_timeout)
            try:
                run(b,'native',selected,a.binary,a.capture_binary,False,a.timeout)
                run(b,'native',selected,a.binary,a.capture_binary,True,a.timeout)
                verify_frozen(b);oracle_status(b)
                if compare(b,selected):raise SystemExit(1)
            finally:signal.alarm(0);signal.signal(signal.SIGALRM,old)
if __name__=='__main__':main()
