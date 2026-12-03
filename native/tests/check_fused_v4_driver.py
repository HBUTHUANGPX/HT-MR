"""Bounded real native v4 driver routing, per-request counters and parity checks."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/benchmarks/native_workflow'))
from measure_parallel_backends import Driver,benchmark_environment,compare_output
p=argparse.ArgumentParser();p.add_argument('--binary',required=True);p.add_argument('--root',required=True);p.add_argument('--config',required=True);p.add_argument('--slots',required=True);p.add_argument('--runtime',required=True);p.add_argument('--cubin',required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
a.out.mkdir(parents=True);base='fused_v4_regression.npz'
case={'name':'fused','backend':'fused-v4','workers':1,'batch_size':1,'wait_us':10,'cubin':a.cubin,
 'environment':{'LD_PRELOAD':a.runtime,'LD_LIBRARY_PATH':str(Path(a.runtime).parent),'UMR_GPU_REFINE_MODE':'replace','UMR_GPU_REFINE_CUBIN':a.cubin,'UMR_GPU_REFINE_BATCH':'1'}}
def job(name):
 folder=a.out/name;folder.mkdir();return {'id':name,'argv':['--config',a.config,'--slots',a.slots,'--reference-full-source','--max-frames','2','--out',str(folder/base)]}
def submit(driver,jobs,**extra):return driver.submit({'jobs':jobs,'workers':1,**extra},'__UMR_PARALLEL_DONE__')
reference=Driver(a.binary,a.root,a.out/'cpu.log',180)
try:
 r=submit(reference,[job('cpu')],backend='cpu');assert r['jobs'][0]['code']==0,r
finally:reference.close()
driver=Driver(a.binary,a.root,a.out/'fused.log',180,benchmark_environment(case));results={}
try:
 options={k:case[k] for k in ['backend','batch_size','wait_us','cubin']}
 for name,overrides in [('implicit',{'backend':'cpu'}),('wrong_batch',{'batch_size':2}),('wrong_wait',{'wait_us':0}),('wrong_cubin',{'cubin':'missing.cubin'})]:
  result=submit(driver,[{'id':'bad','argv':['--invalid']}],**{**options,**overrides});assert 'error' in result,result;results[name]=result
 counts=[]
 for name in ['warm','second']:
  result=submit(driver,[job(name)],**options);assert 'error' not in result and result['jobs'][0]['code']==0,result
  counters=result['fused_v4'];assert counters['requests']==counters['replace_requests']>0 and counters['batches']>0 and counters['shadow_requests']==counters['failures']==0
  parity=compare_output(a.out/'cpu'/base,a.out/name/base);assert parity['exact'],parity
  counts.append(counters['requests']);results[name]={'report':result,'parity':parity}
 assert counts[0]==counts[1],('counters may be cumulative or computation changed',counts)
 result=submit(driver,[{'id':'bad','argv':['--invalid']}],**options)
 assert 'error' in result and result['fused_v4']['requests']==0,result
 results['zero_actual_gpu_work']=result
finally:driver.close()
(a.out/'report.json').write_text(json.dumps(results,indent=2)+'\n');print('fused-v4 per-request routing/counters and all-field parity passed')
