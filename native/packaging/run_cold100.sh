#!/usr/bin/env bash
# Serial independent-process acceptance; not a filesystem/page-cache flush.
set -euo pipefail
if (( $# < 3 )) || [[ $3 != -- ]]; then
 echo "Usage: $0 NEW_EVIDENCE_DIR ABSOLUTE_BINARY -- [ARG ...]" >&2; exit 2
fi
out=$1 binary=$2; shift 3
[[ $binary == /* && -f $binary && -x $binary ]] || { echo 'Expected absolute executable file' >&2; exit 2; }
# mkdir is deliberately exclusive: never overwrite an existing evidence tree.
mkdir -- "$out"
out=$(realpath "$out")
exec python3 - "$out" "$binary" "$@" <<'PY'
import os,sys,json,hashlib,time,subprocess,datetime,pathlib
out=pathlib.Path(sys.argv[1]); binary=pathlib.Path(sys.argv[2]).resolve();args=sys.argv[3:]
def digest(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return h.hexdigest()
def save(name,data):
 with (out/name).open('x') as f:json.dump(data,f,indent=2);f.write('\n')
env=dict(os.environ);env.update(OMP_NUM_THREADS='16',MKL_NUM_THREADS='16',OPENBLAS_NUM_THREADS='16')
# Persist precisely the mapping passed to exec, rather than an inferred shell env.
sha=digest(binary); command=[str(binary),*args]; rows=[]
save('invocation.json',dict(command=command,cwd=os.getcwd(),binary_sha256=sha,environment=env,started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),runs=100,cold_definition='100 serial fresh processes; no OS cache flush'))
for i in range(1,101):
 prefix=f'run-{i:03d}'; before=digest(binary)
 save(prefix+'.env.json',env)
 start=time.monotonic_ns();stamp=datetime.datetime.now(datetime.timezone.utc).isoformat();error=None
 with (out/(prefix+'.stdout.log')).open('xb') as stdout,(out/(prefix+'.stderr.log')).open('xb') as stderr:
  try:
   if before!=sha:raise RuntimeError('binary SHA changed before launch')
   child=subprocess.Popen(command,env=env,stdout=stdout,stderr=stderr);pid=child.pid;code=child.wait()
  except Exception as e:pid=None;code=None;error=repr(e)
 elapsed=(time.monotonic_ns()-start)/1e9;after=digest(binary)
 row=dict(run=i,pid=pid,started_utc=stamp,elapsed_seconds=elapsed,exit_code=code,error=error,binary_sha256_before=before,binary_sha256_after=after,environment_file=prefix+'.env.json',stdout=prefix+'.stdout.log',stderr=prefix+'.stderr.log',pass_run=code==0 and before==after==sha)
 save(prefix+'.json',row);rows.append(row)
 # Exclusive initial creation, then update only this newly owned run directory.
 (out/'progress.json').write_text(json.dumps(dict(completed=i,passed=sum(x['pass_run'] for x in rows)),indent=2)+'\n')
 print(f"{i}/100 exit={code} elapsed={elapsed:.6f}s",flush=True)
passed=sum(r['pass_run'] for r in rows)
save('summary.json',dict(runs=100,passed=passed,failed=100-passed,binary_sha256=sha,total_elapsed_seconds=sum(r['elapsed_seconds'] for r in rows),min_elapsed_seconds=min(r['elapsed_seconds'] for r in rows),max_elapsed_seconds=max(r['elapsed_seconds'] for r in rows),mean_elapsed_seconds=sum(r['elapsed_seconds'] for r in rows)/100,results=rows))
sys.exit(0 if passed==100 else 1)
PY
