"""Original standalone multi-template dataset command, matched whole NPZ fields."""
import argparse,contextlib,io,json,subprocess,sys
from pathlib import Path
import numpy as np
root,binary,base,out=map(Path,sys.argv[1:]);out.mkdir(parents=True,exist_ok=False)
sys.path[:0]=[str(root/'scripts'),str(root)]
import build_correspondence_ae_dataset as ref
from humanoid_retarget_config import load_config,robot_config,resolve_path
c=load_config(base);robot=robot_config(c);xml=resolve_path(robot['xml'],c)
models=resolve_path(c.get('smplx_model_dir','smpl'),c)
missing=out/'absent-models'
common=['--smpl-dir',str(missing),'--smplx-dir',str(missing),'--smplh-dir',str(missing),'--no-g1-brainco-hand','--no-pipluspro','--no-supported-robots','--num-points','64','--surface-oversample-ratio','2','--no-robot-exterior-surface']
cases=[('empty',[]),('g1',['--include-original-g1','--g1-xml',str(xml)]),('human_g1',['--smplx-dir',str(models),'--include-original-g1','--g1-xml',str(xml)]),('piplus',['--include-pipluspro']),('mixed',['--include-original-g1','--g1-xml',str(xml),'--include-pipluspro'])]
for name in ref.SUPPORTED_ROBOT_SAMPLE_NAMES:cases.append((name,['--include-supported-robots','--supported-robot-names',name]))
reports=[]
for name,extra in cases:
 case=out/name;case.mkdir();target=case/'dataset.npz';cli=[*common,*extra,'--out',str(target)]
 sys.argv=['build',*cli];log=io.StringIO()
 with contextlib.redirect_stdout(log),contextlib.redirect_stderr(log):
  try:ref.main();error=None
  except Exception as e:error=type(e).__name__;print(repr(e))
 (case/'reference.log').write_text(log.getvalue())
 if not error:
  with np.load(target,allow_pickle=True) as data:expected={k:data[k] for k in data.files}
  target.rename(case/'reference.npz')
 proc=subprocess.run([str(binary),'build-dataset','--root',str(root),*cli],capture_output=True,text=True)
 (case/'native.log').write_text(proc.stdout+proc.stderr)
 if error:assert proc.returncode!=0,(name,error)
 else:
  assert proc.returncode==0,(name,proc.stderr)
  with np.load(target,allow_pickle=True) as data:
   assert data.files==list(expected),(name,'fields')
   for k,x in expected.items():
    y=data[k];assert x.dtype==y.dtype and x.shape==y.shape and x.tobytes()==y.tobytes(),(name,k,float(np.max(np.abs(x-y))) if x.dtype.kind not in 'UOS' else (x,y))
 reports.append({'fixture':name,'reference_error':error,'exact' if not error else 'both_rejected':True});print(reports[-1],flush=True)
(out/'report.json').write_text(json.dumps(reports,indent=2)+'\n')
