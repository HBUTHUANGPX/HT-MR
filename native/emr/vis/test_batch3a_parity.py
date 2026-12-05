#!/usr/bin/env python3
"""Validation-only visualization CLI oracle. Pixel measurements plus explicit empirical regression guards; no whole-image equality claim."""
from pathlib import Path
import argparse,json,hashlib,os,subprocess,signal,time,shutil,re,fcntl,contextlib
from fractions import Fraction
import numpy as np
ROOT=Path('/home/ubuntu/HPX_LOCO_2');REF=ROOT/'htmr-reference-emr';PY=ROOT/'htmr-oracle-env/bin/python';BASE=ROOT/'htmr-full-closure/batch3a-vis-parity'
def write(p,d):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(d,indent=2)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def hashes(p):return {str(x.relative_to(p)):sha(x) for x in sorted(p.rglob('*')) if x.is_file()}
def cases(b):
 res={}
 for name,kind,flags in [('loco-default','locomotion',[]),('loco-human-collision','locomotion',['--human','--collision']),('hoi-default','hoi',[]),('hoi-collision-still','hoi',['--collision','--still','0'])]:
  result=b/('fixtures/locomotion/dance16.npz' if kind=='locomotion' else 'fixtures/hoi/s1_fixture.npz')
  res[name]={'script':f'scripts/visualize/{kind}.py','native_prefix':['visualize',kind],'argv':['--result',str(result),'--frames','6',*flags,'--out',str(b/'work'/f'{name}.mp4')]}
 return res

def probe(p,out):
 cmd=['ffprobe','-v','error','-select_streams','v:0','-count_frames','-show_entries','stream=width,height,avg_frame_rate,r_frame_rate,nb_read_frames,codec_name,pix_fmt','-of','json',str(p)]
 r=subprocess.run(cmd,capture_output=True,text=True,check=True,timeout=60);d=json.loads(r.stdout);write(out/'ffprobe.json',{'command':cmd,'result':d})
 stream=d['streams'][0];w,h=int(stream['width']),int(stream['height'])
 cmd=['ffmpeg','-v','error','-i',str(p),'-f','rawvideo','-pix_fmt','rgb24','-']
 r=subprocess.run(cmd,capture_output=True,check=True,timeout=60)
 a=np.frombuffer(r.stdout,np.uint8).reshape(-1,h,w,3);np.save(out/'decoded.npy',a)
 assert len(a)==int(stream['nb_read_frames'])==6
 write(out/'video.json',{'fps':float(Fraction(stream['avg_frame_rate'])),'shape':list(a.shape),'codec':stream['codec_name'],'pixel_format':stream['pix_fmt'],'mp4_sha256':sha(p),'decode_command':cmd})
 return a

def collect_ppm(out):
 from PIL import Image
 indexed=[]
 for p in out.glob('frame-*.ppm'):
  match=re.fullmatch(r'frame-(\d+)\.ppm',p.name)
  assert match,f'Unexpected capture filename: {p.name}'
  indexed.append((int(match[1]),p))
 indexed.sort()
 assert [i for i,p in indexed]==list(range(6)), 'Expected exactly frames 0..5; no missing or duplicate indices'
 frames=[]
 for i,p in indexed:
  with Image.open(p) as im:
   assert im.format=='PPM' and im.mode=='RGB',f'Expected RGB PPM: {p}'
   frames.append(np.asarray(im).copy())
 assert all(x.dtype==np.uint8 and x.shape==frames[0].shape for x in frames)
 arrays=np.stack(frames);np.save(out/'frames.npy',arrays)
 write(out/'raw.json',{'shape':list(arrays.shape),'dtype':str(arrays.dtype),'fps':None,'fps_note':'PPM carries no timing; canonical MP4 probe establishes fps.','mode':'Native test binary frame observer; canonical emr-native run remains separate.','ppm_sha256':{p.name:sha(p) for _,p in indexed}})
 return arrays

@contextlib.contextmanager
def workspace_lock(base):
 base.mkdir(parents=True,exist_ok=True)
 with (base/'.batch3a-vis-parity.lock').open('a+') as lock:
  try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  except BlockingIOError:raise RuntimeError(f'Visualization workspace busy: {base}')
  try:yield
  finally:fcntl.flock(lock,fcntl.LOCK_UN)

def frozen_inventory(b):
 result={}
 for name in ['inputs','fixtures','python','python-raw']:
  result.update({name+'/'+k:v for k,v in hashes(b/name).items() if '__pycache__' not in Path(k).parts and not k.endswith('.pyc')})
 for name in ['environment.json','cases.json','capture_raw.py']:
  result[name]=sha(b/name)
 return result

def verify_frozen(b):
 expected=json.loads((b/'frozen-python-manifest.json').read_text())
 assert expected['files']==frozen_inventory(b),'Frozen reference or fixture content changed'

def run(a):
 b=a.base;env={**os.environ,**json.loads((b/'environment.json').read_text())};(b/'work').mkdir(exist_ok=True)
 for name,c in cases(b).items():
  if a.case and name not in a.case:continue
  remaining=getattr(a,'deadline',float('inf'))-time.monotonic()
  assert remaining>0,'Whole verification deadline exceeded'
  mode=a.side+'-raw' if a.raw else a.side;out=b/mode/name;out.mkdir(parents=True,exist_ok=True)
  if a.raw:
   for stale in out.glob('frame-*.ppm'):stale.unlink()
   for stale in ['frames.npy','raw.json']: (out/stale).unlink(missing_ok=True)
  command=([str(PY),str(b/'capture_raw.py'),str(REF/c['script'])] if a.raw and a.side=='python' else [str(PY),str(REF/c['script'])] if a.side=='python' else [str(a.capture_binary if a.raw else a.binary),*c['native_prefix']])+c['argv']
  local=dict(env);local.pop('HTMR_VIS_RAW_CAPTURE',None)
  if a.raw:local['HTMR_VIS_RAW_CAPTURE']=str(out)
  product=Path(c['argv'][-1])
  product.with_suffix('.png').unlink(missing_ok=True)
  if not a.raw:product.unlink(missing_ok=True)
  executable_hash=sha(Path(command[0]).resolve())
  t=time.monotonic()
  with (out/'run.log').open('w') as f:
   with subprocess.Popen(command,cwd=REF,env=local,stdout=f,stderr=subprocess.STDOUT,start_new_session=True) as p:
    try:rc=p.wait(timeout=min(a.timeout,remaining))
    except BaseException:
     os.killpg(p.pid,signal.SIGKILL);p.wait();raise
  rec={'command':command,'executable_sha256_at_start':executable_hash,'capture_kind':mode,'argv':c['argv'],'cwd':str(REF),'environment':json.loads((b/'environment.json').read_text()),'raw_capture_env':local.get('HTMR_VIS_RAW_CAPTURE'),'returncode':rc,'wall_s':time.monotonic()-t,'script_sha256':sha(REF/c['script']),'helper_sha256':sha(Path(__file__)),'input_hashes':hashes(b/'inputs'),'fixture_hashes':hashes(b/'fixtures'),'reference_vis_hashes':hashes(REF/'extreme_motion_retargeting/vis')}
  write(out/'command.json',rec);print(mode,name,'rc',rc,flush=True)
  assert rc==0,f'{name}: see {out}/run.log'
  product=Path(c['argv'][-1])
  if not a.raw:
   shutil.copy2(product,out/'video.mp4');probe(out/'video.mp4',out)
  if '--still' in c['argv']:
   shutil.copy2(product.with_suffix('.png'),out/'still.png')
  if a.raw:
   from PIL import Image
   frames=collect_ppm(out) if a.side=='native' else np.load(out/'frames.npy');assert len(frames)==6
   for i in [0,3,5]:Image.fromarray(frames[i]).save(out/f'frame-{i}.png')

def pixels(x,y):
 assert x.shape==y.shape and x.dtype==y.dtype==np.uint8
 assert x.ndim in (3,4) and x.shape[-1]==3, 'Expected RGB image or frame sequence'
 diff=np.abs(x.astype(np.int16)-y.astype(np.int16))
 per_frame=diff[None,...] if diff.ndim==3 else diff
 return {'shape':list(x.shape),'scalar_count':int(diff.size),'mae':float(diff.mean()),'max_abs_error':int(diff.max()),'exact_scalar_ratio':float((diff==0).mean()),'per_frame_mae':[float(v.mean()) for v in per_frame],'status':'measured_pixel_difference'}
def regression_guards(name,python_raw,native_raw,decoded):
 raw=pixels(python_raw,native_raw)
 # HOI compose_panels: 4 border rows + 24 title rows, imagery begins at 28.
 title_rows=28 if name.startswith('hoi-') else 32
 title_exact=bool(np.array_equal(python_raw[:,:title_rows],native_raw[:,:title_rows]))
 checks={'raw_per_frame_mae_budget':0.025,'decoded_per_frame_mae_budget':0.25,
         'raw_frame_mae_max':max(raw['per_frame_mae']),
         'decoded_frame_mae_max':max(decoded['per_frame_mae']),
         'title_rows':title_rows,'title_rgb_exact':title_exact,'shape_exact':True,
         'budget_kind':'Explicit empirical regression guard; distinct from measured error or a universal visual acceptance criterion.'}
 failures=[]
 if checks['raw_frame_mae_max']>0.025:failures.append('raw frame MAE exceeds 0.025 RGB levels')
 if checks['decoded_frame_mae_max']>0.25:failures.append('decoded frame MAE exceeds 0.25 RGB levels')
 if not title_exact:failures.append('raw title strip differs')
 checks['failures']=failures;checks['status']='fail' if failures else 'pass'
 return checks

def compare(a):
 b=a.base;report={'policy':'Exact fps/frame-count/shape and same arguments/input hashes. Raw per-frame MAE <=0.025 RGB levels; decoded <=0.25; layout-defined raw title strips exact. Empirical regression guards, not whole-image equality or universal visual acceptance.','cases':{},'regression_failures':{}}
 for n in cases(b):
  if a.case and n not in a.case:continue
  p,q=b/'python'/n,b/'native'/n;pc=json.loads((p/'command.json').read_text());nc=json.loads((q/'command.json').read_text())
  assert pc['returncode']==nc['returncode']==0
  for k in ['argv','cwd','environment','script_sha256','input_hashes','fixture_hashes']:assert pc[k]==nc[k],(n,k)
  pv,nv=[json.loads((z/'video.json').read_text()) for z in [p,q]]
  for k in ['fps','shape']:assert pv[k]==nv[k],(n,k)
  d={'video_metadata_match':True,'decoded_rgb':pixels(np.load(p/'decoded.npy'),np.load(q/'decoded.npy'))}
  raw=b/'python-raw'/n/'frames.npy'
  if raw.exists():d['python_encoding_delta']=pixels(np.load(raw),np.load(p/'decoded.npy'))
  nr=b/'native-raw'/n
  if (nr/'frames.npy').exists():
   pr=b/'python-raw'/n;prc=json.loads((pr/'command.json').read_text());nrc=json.loads((nr/'command.json').read_text())
   assert prc['returncode']==nrc['returncode']==0
   for k in ['argv','cwd','environment','script_sha256','input_hashes','fixture_hashes']:assert prc[k]==nrc[k]==pc[k],(n,'raw',k)
   d['raw_rgb']=pixels(np.load(raw),np.load(nr/'frames.npy'))
   d['native_encoding_delta']=pixels(np.load(nr/'frames.npy'),np.load(q/'decoded.npy'))
   d['raw_capture_binary_sha256']=nrc['executable_sha256_at_start']
   d['regression_guards']=regression_guards(n,np.load(raw),np.load(nr/'frames.npy'),d['decoded_rgb'])
   if d['regression_guards']['failures']:report['regression_failures'][n]=d['regression_guards']['failures']
  else:
   d['raw_rgb_status']='native capture not supplied'
   report['regression_failures'][n]=['Native raw capture required for regression guard']
  if (p/'still.png').exists():
   from PIL import Image
   d['still_rgb']=pixels(np.asarray(Image.open(p/'still.png').convert('RGB')),np.asarray(Image.open(q/'still.png').convert('RGB')))
  report['cases'][n]=d
 write(b/'comparison.json',report);print(json.dumps(report,indent=2))
 assert not report['regression_failures'],'Pixel regression guards failed; see comparison.json'
def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=['manifest','freeze-python','run','compare','verify-native']);p.add_argument('side',nargs='?',choices=['python','native']);p.add_argument('--base',type=Path,default=BASE);p.add_argument('--binary',type=Path);p.add_argument('--capture-binary',type=Path,help='Test observer binary for run native --raw only');p.add_argument('--case',action='append');p.add_argument('--raw',action='store_true');p.add_argument('--timeout',type=int,default=300);p.add_argument('--total-timeout',type=int,default=1800);a=p.parse_args()
 if a.action=='manifest':write(a.base/'cases.json',cases(a.base));return
 with workspace_lock(a.base):
  if a.action=='freeze-python':
   path=a.base/'frozen-python-manifest.json';assert not path.exists(),'Refuse to replace frozen reference manifest'
   for n in cases(a.base):
    for side in ['python','python-raw']:
     assert json.loads((a.base/side/n/'command.json').read_text())['returncode']==0
   write(path,{'schema':1,'files':frozen_inventory(a.base),'policy':'Frozen Python canonical/raw outputs and input/fixture hashes; no cache inventories.'});return
  if a.action=='verify-native':
   assert a.binary and a.capture_binary and not a.case,'verify-native requires both binaries and all four cases'
   verify_frozen(a.base)
   a.side='native';a.deadline=time.monotonic()+a.total_timeout
   def expired(signum,frame):raise TimeoutError('Whole verification deadline exceeded')
   old=signal.signal(signal.SIGALRM,expired);signal.setitimer(signal.ITIMER_REAL,a.total_timeout)
   try:
    a.raw=False;run(a)
    a.raw=True;run(a)
    verify_frozen(a.base);compare(a)
   finally:signal.setitimer(signal.ITIMER_REAL,0);signal.signal(signal.SIGALRM,old)
  elif a.action=='run':
   assert a.side
   if a.side=='native':
    verify_frozen(a.base)
    assert a.capture_binary if a.raw else a.binary, 'Use --capture-binary for native --raw; --binary for canonical native'
   assert not a.capture_binary or (a.side=='native' and a.raw), '--capture-binary requires run native --raw'
   run(a)
  else:verify_frozen(a.base);compare(a)
if __name__=='__main__':main()
