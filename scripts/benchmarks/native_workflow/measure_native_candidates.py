"""Matched native candidate timing; full warmups and exact oracle checks."""
import argparse
import json
import os
from pathlib import Path
import queue
import shutil
import statistics
import subprocess
import threading
import time
from measure_frame_breakdown import exact, sha


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('baseline', 'candidate', 'root', 'config', 'slots', 'golden', 'out'):
        parser.add_argument('--'+key, type=Path, required=True)
    parser.add_argument('--pairs',type=int,default=3)
    args=parser.parse_args()
    assert args.pairs >= 3
    args.out.mkdir(parents=True,exist_ok=False)
    result=args.out/'result.npz'
    argv=['--config',str(args.config),'--slots',str(args.slots),'--out',str(result)]
    env=dict(os.environ)
    for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','BLIS_NUM_THREADS','VECLIB_MAXIMUM_THREADS','NUMEXPR_NUM_THREADS'):
        env[k]='1'
    for k in ('UMR_BATCH_PROFILE','UMR_DEEP_PROFILE','HUMANOID_BATCH_PROGRESS'):
        env.pop(k,None)
    hashed=('baseline','candidate','config','slots','golden')
    report={'paths':{k:str(v) for k,v in vars(args).items()},
            'hashes':{k:sha(getattr(args,k)) for k in hashed},
            'protocol':{'pairs':args.pairs,'threads':1,'active_workers':1,
                        'warmup':'one complete trajectory per persistent process, excluded',
                        'timing':'native coarse trajectory solve/selection/filter/finite check; excludes preparation/read/save/render',
                        'exact':'12 fields against frozen original Python golden and own warmup; no tolerance/path normalization',
                        'diagnostics':'both runtime profile switches unset'},
            'warmups':{},'trials':[],'complete':False}
    class Worker:
        def __init__(self,name):
            self.name=name;self.lines=queue.Queue();self.log=(args.out/(name+'.log')).open('w')
            start=time.perf_counter()
            self.p=subprocess.Popen([str(getattr(args,name)),str(args.root)],cwd=args.root,env=env,
                                    stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1)
            def read():
                for line in self.p.stdout:
                    self.log.write(line);self.log.flush()
                    if line.startswith('__UMR_'):self.lines.put(line.strip())
                self.lines.put(None)
            self.thread=threading.Thread(target=read,daemon=True);self.thread.start()
            while True:
                line=self.lines.get(timeout=300)
                assert line is not None,f'{name} startup exited; inspect log'
                if line=='__UMR_BENCH_READY__':break
            self.startup=time.perf_counter()-start
        def run(self,identity):
            start=time.perf_counter();pure=None
            self.p.stdin.write(json.dumps({'id':identity,'argv':argv})+'\n');self.p.stdin.flush()
            while True:
                line=self.lines.get(timeout=300)
                assert line is not None,f'{self.name} exited; inspect log'
                if line.startswith('__UMR_PURE__'):
                    assert pure is None
                    pure=float(line.removeprefix('__UMR_PURE__'))
                elif line.startswith('__UMR_BENCH_DONE__'):
                    data=json.loads(line.removeprefix('__UMR_BENCH_DONE__'));break
                elif line.startswith('__UMR_STAGE_PROFILE__'):
                    raise AssertionError('Unexpected profiling in performance comparison')
            assert data['code']==0 and pure is not None and 0 < pure < float('inf'),data
            data.update(pure_seconds=pure,request_wall_seconds=time.perf_counter()-start)
            data['golden_parity']=exact(args.golden,result)
            own=args.out/(self.name+'_warmup.npz')
            if identity=='warmup':shutil.copyfile(result,own)
            data['repeat_parity']=exact(own,result)
            data['ms_per_output_frame']=pure/data['golden_parity']['frames']*1000
            print(json.dumps({'mode':self.name,**data}),flush=True)
            return data
        def close(self):
            if self.p.poll() is None:
                self.p.stdin.close()
                try:self.p.wait(timeout=15)
                except subprocess.TimeoutExpired:self.p.terminate();self.p.wait(timeout=15)
            self.thread.join(timeout=5);self.log.close()
    def publish():
        summary={}
        for name in ('baseline','candidate'):
            values=[t[name]['pure_seconds'] for t in report['trials'] if name in t]
            if values:
                summary[name]={'samples_seconds':values,'median_seconds':statistics.median(values)}
        if len(summary)==2:
            summary['median_speedup']=summary['baseline']['median_seconds']/summary['candidate']['median_seconds']
            summary['paired_speedups']=[t['baseline']['pure_seconds']/t['candidate']['pure_seconds'] for t in report['trials'] if 'baseline' in t and 'candidate' in t]
        report['summary']=summary
        (args.out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    workers={}
    try:
        for name in ('baseline','candidate'):
            worker=workers[name]=Worker(name)
            report['warmups'][name]=worker.run('warmup');publish()
        for i in range(args.pairs):
            order=['baseline','candidate'] if i%2==0 else ['candidate','baseline']
            trial={'pair':i+1,'order':order};report['trials'].append(trial)
            for name in order:trial[name]=workers[name].run('pair_'+str(i+1));publish()
        report['postrun_hashes']={k:sha(getattr(args,k)) for k in hashed}
        assert report['hashes']==report['postrun_hashes']
        report['complete']=True;publish()
    finally:
        for worker in workers.values():worker.close()


if __name__=='__main__':main()
