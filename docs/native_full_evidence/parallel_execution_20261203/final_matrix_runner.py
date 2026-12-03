import json,os,sys,subprocess,time,fcntl,traceback
from pathlib import Path
W=Path('/home/sunteng/HPXLoco_ht/native_full_20261201/parallel_execution_20261203');F=W/'final_artifacts_audit.y7dnepn0';R=Path('/home/sunteng/HPXLoco_ht/native_exact_20261201/repo');P='/home/sunteng/HPXLoco_ht/UMR/.venv/bin/python';O=W/'final_matrix';O.mkdir(exist_ok=True)
lock=(W/'formal_machine.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
state={'pid':os.getpid(),'started':time.time(),'stages':{},'status':'running','protocol':'exclusive; 8 P core hardware threads; no resource observer during timing'}
def save():
 p=O/'progress.json.tmp';p.write_text(json.dumps(state,indent=2));p.replace(O/'progress.json')
def dump(p,d): p.write_text(json.dumps(d,indent=2));return p
def stage(name,cmd,allow_failure=False):
 if name in state['stages']: raise RuntimeError('Duplicate stage')
 rec={'argv':list(map(str,cmd)),'started':time.time()};state['stages'][name]=rec;save()
 with (O/(name+'.log')).open('w') as out: rec['code']=subprocess.call(rec['argv'],stdout=out,stderr=subprocess.STDOUT)
 rec['ended']=time.time();save()
 if rec['code'] and not allow_failure:raise RuntimeError(f'{name} failed {rec["code"]}')
 return rec['code']
def prepared(name,cases,rounds=1,manifest=None,baseline=None):
 c=dump(O/(name+'_cases.json'),cases)
 return [P,F/'runner/measure_parallel_backends.py','--manifest',manifest or F/'manifest_full_source.json','--binary',F/'umr-test-parallel-retarget','--cubin',F/'normal_jacobian.cubin','--root',R,'--cases',c,'--out',O/name,'--rounds',str(rounds),'--timeout','900','--baseline',baseline or cases[0]['name'],'--stop-on-failure']
def raw(name,cases,rounds=1):
 c=dump(O/(name+'_cases.json'),cases)
 return [P,F/'runner/measure_production_parallel.py','--work',W/'raw_production_source_thread_8','--native',F/'umr-native','--root',R,'--cases',c,'--cubin',F/'normal_jacobian.cubin','--out',O/name,'--rounds',str(rounds),'--timeout','1800','--baseline',cases[0]['name']]
try:
 os.sched_setaffinity(0,{0,2,4,6,8,10,12,14})
 for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','BLIS_NUM_THREADS','VECLIB_MAXIMUM_THREADS'):os.environ[key]='1'
 active=subprocess.check_output(['nvidia-smi','--query-compute-apps=pid,process_name','--format=csv,noheader'],text=True).strip()
 if active:raise RuntimeError('CUDA still active: '+active)
 save()
 cases=json.loads((W/'multistream_cases.json').read_text());stage('multistream_screen',prepared('multistream_screen',cases))
 report=json.loads((O/'multistream_screen/report.json').read_text());gpu=[c for c in cases if c['backend']=='gpu'];best=min(gpu,key=lambda c:report['summary'][c['name']]['pure_batch_seconds']['median']);one=gpu[0]
 gain=report['summary'][best['name']]['pure_batch_seconds']['median']/report['summary'][one['name']]['pure_batch_seconds']['median']
 state['stream_selection']={'screen_best':best,'best_over_one':gain,'confirmation_threshold':.95,'selected':one};save()
 if best['streams']!=1 and gain<.95:
  stage('multistream_confirm',prepared('multistream_confirm',[one,best],5))
  cr=json.loads((O/'multistream_confirm/report.json').read_text());best=min([one,best],key=lambda c:cr['summary'][c['name']]['pure_batch_seconds']['median'])
 else:best=one
 state['stream_selection']['selected']=best;save()
 mpsbase=[P,F/'runner/run_mps_matrix.py','--manifest',F/'manifest_full_source.json','--binary',F/'umr-test-parallel-retarget','--cubin',F/'normal_jacobian.cubin','--root',R,'--gpu-uuid','GPU-668d57c6-b078-d1aa-4457-7c747b4dbf13','--timeout','900']
 stage('mps_screen',mpsbase+['--out',O/'mps_screen','--clients','2','4','8','--rounds','1'])
 mr=json.loads((O/'mps_screen/report.json').read_text());pairs=mr['paired'];chosen=max(pairs,key=lambda k:pairs[k]['median_pure_off_over_on']);clients=int(chosen.rsplit('_',1)[1]);state['mps_selection']={'clients':clients,'criterion':'largest screened paired off/on B ratio'};save()
 stage('mps_confirm',mpsbase+['--out',O/'mps_confirm','--clients',str(clients),'--rounds','5'])
 feeder_cases=json.loads((W/'raw_feeder_screen_cases.json').read_text());accepted=[]
 for case in feeder_cases:
  name='raw_feeder_'+str(case['source_workers']);code=stage(name,raw(name,[case]),True)
  if not code:accepted.append((json.loads((O/name/'report.json').read_text())['summary'][case['name']]['median_seconds'],case['source_workers']))
 if not accepted:raise RuntimeError('No source feeder screen satisfies parity and process audit')
 feeders=min(accepted)[1];state['source_selection']={'workers':feeders,'eligible':accepted,'criterion':'lowest accepted single-screen C_raw; same count for all final cases'};save()
 rawcases=json.loads((W/'production_cases.json').read_text())
 for c in rawcases:
  c['source_workers']=feeders
  if c['backend']=='gpu':c['streams']=best['streams']
 stage('raw_confirm',raw('raw_confirm',rawcases,5))
 stress=[{'name':'cpu_thread_8','backend':'cpu','executor':'thread','workers':8},dict(best)]
 stage('full32_screen',prepared('full32_screen',stress,1,F/'full32_manifest.json'))
 for case in [next(c for c in rawcases if c['name']=='process_8'),next(c for c in rawcases if c['name']=='thread_8'),next(c for c in rawcases if c['backend']=='gpu')]:
  name='resources_'+case['name'];cmd=raw(name,[case],0);c=dump(O/(name+'_command.json'),list(map(str,cmd)))
  stage(name,[P,F/'runner/measure_parallel_resources.py','--command-json',c,'--out',O/(name+'.json'),'--interval','0.2'])
 state['status']='complete';state['finished']=time.time();save()
except BaseException as e:
 state['status']='failed';state['error']=repr(e);state['traceback']=traceback.format_exc();save();raise
