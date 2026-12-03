#!/usr/bin/env python3
"""Compare the staged Rust CPU/shadow/replacement using a MOCK driver, not CUDA."""
import hashlib,json,os,re,subprocess,sys
from pathlib import Path
binary,fixture,library,out=map(Path,sys.argv[1:5]);out.mkdir(parents=True,exist_ok=True)
env={k:v for k,v in os.environ.items() if not k.startswith(('UMR_GPU_QDLDL','UMR_GPU_REFINE','UMR_MOCK_CORRUPT'))}
reports={};values={}
for mode in ('cpu','shadow','replace'):
 e=dict(env)
 if mode!='cpu':e.update(UMR_GPU_REFINE_CUBIN='mock.cubin',UMR_GPU_REFINE_MODE=mode)
 output=out/(mode+'.json')
 r=subprocess.run([str(binary),str(fixture),str(output)],env=e,text=True,capture_output=True)
 (out/(mode+'.log')).write_text(r.stdout+r.stderr)
 assert r.returncode==0,(mode,r.stderr)
 values[mode]=json.loads(output.read_text())
 if mode!='cpu':
  calls=re.search(r'fused_refinement_calls=(\d+) batches=(\d+) max_batch=(\d+)',r.stderr)
  assert calls and int(calls[1])>0
  assert values[mode]==values['cpu'],mode
  reports[mode]=dict(zip(('calls','batches','max_batch'),map(int,calls.groups())))
negative={}
for mutation,message in [('final','refinement final state changed'),('trace','refinement per-round state changed')]:
 e=dict(env,UMR_GPU_REFINE_CUBIN='mock.cubin',UMR_GPU_REFINE_MODE='shadow',UMR_MOCK_CORRUPT=mutation)
 output=out/('rejected_'+mutation+'.json')
 assert not output.exists(),'Use a fresh output directory for rejection checks'
 r=subprocess.run([str(binary),str(fixture),str(output)],env=e,text=True,capture_output=True)
 (out/('reject_'+mutation+'.log')).write_text(r.stdout+r.stderr)
 assert r.returncode!=0 and message in r.stderr and not output.exists()
 negative[mutation]={'returncode':r.returncode,'gate':message}
report={'scope':'local CPU mock driver, not CUDA; original Rust control flow oracle','cases':len(values['cpu']),
 'exact_all_qp_fields':True,'fused':reports,'rejections':negative,
 'sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (binary,fixture,library)}}
(out/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
