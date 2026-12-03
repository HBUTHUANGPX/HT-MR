#!/usr/bin/env python3
"""Full trajectory v4 correctness via the common measurement driver; timings are diagnostic."""
import argparse,json,sys,shutil
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--harness',type=Path,required=True);p.add_argument('--binary',required=True);p.add_argument('--root',required=True);p.add_argument('--manifest',type=Path,required=True);p.add_argument('--runtime',required=True);p.add_argument('--cubin',required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--workers',type=int,default=1);p.add_argument('--jobs',default='dance1_subject2');p.add_argument('--case-name',default='fused-v4-correctness');p.add_argument('--timeout',type=float,default=3600);a=p.parse_args()
sys.path.insert(0,str(a.harness.parent))
from measure_parallel_backends import Driver,benchmark_environment,validate_jobs,run_case,runtime_hashes
manifest=json.loads(a.manifest.read_text());jobs=validate_jobs(manifest,1)
ids=a.jobs.split(',') if a.jobs!='all' else [j['id'] for j in jobs]
selected=[next(j for j in jobs if j['id']==id) for id in ids]
a.out.mkdir(parents=True);binary=a.out/'frozen_driver';shutil.copy2(a.binary,binary)
case={'name':a.case_name,'backend':'fused-v4','workers':a.workers,'batch_size':a.workers,'wait_us':10,'cubin':a.cubin,
'environment':{'LD_PRELOAD':a.runtime,'LD_LIBRARY_PATH':str(Path(a.runtime).parent),'UMR_GPU_REFINE_MODE':'replace','UMR_GPU_REFINE_CUBIN':a.cubin,'UMR_GPU_REFINE_BATCH':str(a.workers)}}
env=benchmark_environment(case);before=runtime_hashes(binary,env)
driver=Driver(str(binary),a.root,a.out/'driver.log',a.timeout,env)
result=None;failure=None
try: result=run_case([driver],case,selected,a.out/'outputs')
except Exception as error: failure=f'{type(error).__name__}: {error}'
finally:driver.close()
after=runtime_hashes(binary,env)
unchanged=all(before[key]==after[key] for key in ('binary','libraries','preloads'))
report={'scope':'full-trajectory correctness; concurrent timing is NOT a performance comparison','case':case,'frames':sum(j['frames'] for j in selected),'result':result,'artifacts_before':before,'artifacts_after':after,'artifacts_unchanged':unchanged,'failure':failure,'timeout_seconds':a.timeout}
tmp=a.out/'report.json.tmp'
tmp.write_text(json.dumps(report,indent=2)+'\n')
tmp.replace(a.out/'report.json')
if failure:raise RuntimeError(failure)
assert unchanged,'runtime artifacts changed'
assert result['exact'] and result['gpu_execution_verified'],result
print(json.dumps({'exact':True,'frames':report['frames'],'counts':result['raw']['fused_v4']}))
