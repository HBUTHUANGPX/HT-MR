"""One full native request against an immutable original golden, without timing claims."""
import argparse
import json
import os
from pathlib import Path
import subprocess
from measure_frame_breakdown import exact, sha


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('binary','root','golden','request','report'):
        p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();request=json.loads(a.request.read_text())
    out=Path(request['argv'][request['argv'].index('--out')+1]);out.parent.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ)
    for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','BLIS_NUM_THREADS','VECLIB_MAXIMUM_THREADS','NUMEXPR_NUM_THREADS'):env[k]='1'
    for k in ('UMR_BATCH_PROFILE','UMR_DEEP_PROFILE','HUMANOID_BATCH_PROGRESS'):env.pop(k,None)
    before={k:sha(getattr(a,k)) for k in ('binary','golden','request')}
    run=subprocess.run([str(a.binary),str(a.root)],input=json.dumps(request)+'\n',cwd=a.root,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    a.report.parent.mkdir(parents=True,exist_ok=True);a.report.with_suffix('.stdout.txt').write_text(run.stdout)
    assert run.returncode==0,run.stdout[-2000:]
    done=[json.loads(line.removeprefix('__UMR_BENCH_DONE__')) for line in run.stdout.splitlines() if line.startswith('__UMR_BENCH_DONE__')]
    assert len(done)==1 and done[0]['code']==0,run.stdout[-2000:]
    parity=exact(a.golden,out)
    after={k:sha(getattr(a,k)) for k in before};assert before==after
    report=dict(parity=parity,hashes=before,request=request,scope='Numerical regression only; no performance comparison')
    a.report.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))


if __name__=='__main__':main()
