#!/usr/bin/env bash
# Bounded seven-invocation deployment acceptance. Run only after bundle ready.
set -euo pipefail
[[ $# == 2 ]] || { echo "Usage: $0 BUNDLE NEW_EVIDENCE_DIR" >&2; exit 2; }
bundle=$(realpath "$1")
mkdir -- "$2"
evidence=$(realpath "$2")
repo=$(realpath "$(dirname "$0")/../..")
base=/home/ubuntu/HPX_LOCO_2/htmr-full-closure
deployment=$base/deployment
humoto=$base/hoi-dataset-inputs/humoto-production-v1
manifest=$humoto/synthetic-production-acceptance-manifest-v1.json
python=${HTMR_ACCEPTANCE_PYTHON:-/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python}
[[ -x $python && -f $bundle/ASSEMBLED ]] || { echo 'Need ready bundle and external NumPy test interpreter' >&2; exit 2; }
# All analysis Python remains outside the isolated production runtime.
printf '%s\n' "$bundle" > "$evidence/bundle.txt"
sha256sum "$manifest" "$repo/native/packaging/run_isolated.sh" "$0" > "$evidence/driver-sha256.txt"
# Reuse the accepted five distinct production invocations and comparisons.
bash "$deployment/run-all-isolated.sh" "$bundle" "$evidence/five-cli" > "$evidence/five-driver.log" 2>&1
"$python" "$deployment/audit-runtime-traces.py" "$evidence/five-cli" > "$evidence/five-runtime-audit.log" 2>&1
"$python" "$deployment/verify-all-isolated.py" "$evidence/five-cli" > "$evidence/five-comparison.log" 2>&1
# New input mount root, never modify accepted input trees or reference files.
mkdir "$evidence/humoto-inputs" "$evidence/humoto-output"
raw=$base/hoi-dataset-inputs/humoto-full-original-v2/raw
models=/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets
mano=$base/hoi-dataset-inputs/synthetic-mano
assets=$base/deployment/isolated-all-inputs/assets
# Explicit bwrap binds avoid symlinks whose targets are hidden under /home.
for mode in full window; do
 args=(--die-with-parent --ro-bind / / --tmpfs /opt --dir /opt/inputs --dir /opt/output --ro-bind "$bundle" /opt/htmr --tmpfs /home --tmpfs /tmp --tmpfs /root --proc /proc --dev /dev --chdir /opt/htmr)
 for pair in "$raw:raw" "$models:models" "$mano:mano" "$assets:assets" "$repo/configs/emr:configs"; do
  src=${pair%:*}; name=${pair##*:}; args+=(--dir "/opt/inputs/$name" --ro-bind "$src" "/opt/inputs/$name")
 done
 mkdir "$evidence/humoto-output/$mode"
 args+=(--bind "$evidence/humoto-output/$mode" /opt/output)
 cmd=(/opt/htmr/bin/htmr-emr-hoi-retarget --humoto synthetic/held --humoto-root /opt/inputs/raw --models /opt/inputs/models --mano /opt/inputs/mano --assets /opt/inputs/assets --config-root /opt/inputs/configs --robot unitree_g1_sharpa_wave --output /opt/output)
 [[ $mode != window ]] || cmd+=(--window-start 1 --window-stop 3)
 printf '%q ' bwrap "${args[@]}" /usr/bin/env -i PATH=/usr/bin:/bin HOME=/tmp LANG=C OMP_NUM_THREADS=16 MKL_NUM_THREADS=16 OPENBLAS_NUM_THREADS=16 "${cmd[@]}" > "$evidence/humoto-$mode.command"
 set +e
 strace -f -qq -s 4096 -e trace=openat,openat2,execve -o "$evidence/humoto-$mode.runtime.strace" bwrap "${args[@]}" /usr/bin/env -i PATH=/usr/bin:/bin HOME=/tmp LANG=C OMP_NUM_THREADS=16 MKL_NUM_THREADS=16 OPENBLAS_NUM_THREADS=16 "${cmd[@]}" > "$evidence/humoto-$mode.log" 2>&1
 rc=$?
 set -e
 printf '%s\t%s\n' "$mode" "$rc" >> "$evidence/humoto-status.tsv"
 [[ $rc == 0 ]] || exit 1
 "$python" - "$manifest" "$mode" "$evidence/humoto-output/$mode" <<'PY'
import sys,json,pathlib,hashlib,numpy as np
manifest,mode,out=map(str,sys.argv[1:]);m=json.loads(pathlib.Path(manifest).read_text());out=pathlib.Path(out)
assert m['synthetic'] is True and m['real_long'] is False
sha=lambda p:hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()
for p,h in m['files'].items():assert sha(p)==h,('pin',p)
c=m['cases'][mode];a=np.load(c['reference'],allow_pickle=False);b=np.load(out/(m['metadata']['clip']+'.npz'),allow_pickle=False);i=np.load(c['input'],allow_pickle=False)
assert set(b.files)==set(a.files)|{'frames'}
rows={}
for k in a.files:
 u,v=a[k],b[k];assert u.shape==v.shape and u.dtype==v.dtype
 rows[k]={'values':int(u.size),'bit_exact':u.tobytes()==v.tobytes()}
assert b['frames'].dtype==np.dtype('<i8') and np.array_equal(b['frames'],i['source_frames'])
count=sum(x['values'] for x in rows.values());assert count==(820 if mode=='full' else 410)
assert b['frames'].tolist()==([0,1,2,3] if mode=='full' else [1,2])
r={'synthetic':True,'real_long':False,'mode':mode,'numeric_scalar_count':count,'frame_count':len(b['frames']),'arrays':rows,'reference_sha256':sha(c['reference']),'native_sha256':sha(out/(m['metadata']['clip']+'.npz'))}
(out/'deployment-comparison.json').write_text(json.dumps(r,indent=2)+'\n');assert all(x['bit_exact'] for x in rows.values())
PY
done
"$python" "$deployment/audit-runtime-traces.py" "$evidence" > "$evidence/humoto-runtime-audit.log" 2>&1
"$python" - "$evidence/runtime-path-audit.json" <<'PYTRACE'
import json,sys
r=json.load(open(sys.argv[1]));assert len(r)==2
assert all(x['successful_library_paths'] and x['successful_execs'] and not x['forbidden_path_events'] and not x['forbidden_exec_events'] for x in r.values())
PYTRACE
# Run audits on a private copy: audit_bundle writes audit/ldd.txt.
cp -a "$bundle" "$evidence/audit-bundle"
bash "$repo/native/packaging/audit_bundle.sh" "$evidence/audit-bundle" > "$evidence/ldd-audit.log" 2>&1
(cd "$bundle" && sha256sum -c audit/SHA256SUMS) > "$evidence/payload-checksums.log" 2>&1
cp "$bundle/share/licenses/index.tsv" "$evidence/license-index.tsv"
"$python" - "$bundle" "$evidence" <<'PYLICENSE'
import pathlib,hashlib,json,sys
b,e=map(pathlib.Path,sys.argv[1:]);rows=[]
for line in (b/'share/licenses/index.tsv').read_text().splitlines():
 rel,source_sha,notice=line.split('\t');p=b/notice
 actual=hashlib.sha256(p.read_bytes()).hexdigest();assert actual==p.name.split('-',1)[0],notice
 rows.append({'payload':rel,'source_sha256':source_sha,'notice':notice,'notice_sha256':actual})
assert rows
(e/'licenses-verified.json').write_text(json.dumps(rows,indent=2)+'\n')
PYLICENSE
# A real v7 executable must reject altered startup resources before its main.
"$python" - "$evidence/audit-bundle" "$evidence" <<'PYTAMPER'
import pathlib,sys,subprocess,json
b,e=map(pathlib.Path,sys.argv[1:]);exe=b/'bin/htmr-emr-hoi-retarget';rows=[]
for line in pathlib.Path(str(exe)+'.runtime').read_text().splitlines():
 identity,h,rel=line.split('\t')
 if not identity.startswith('resource/'):continue
 p=(exe.parent/rel).resolve();good=p.read_bytes()
 try:
  p.write_bytes(good+b'tamper')
  r=subprocess.run([str(exe),'--help'],capture_output=True)
  assert r.returncode!=0 and b'SHA256 mismatch' in r.stderr,identity
  (e/('v7-tamper-'+str(len(rows))+'.log')).write_bytes(r.stdout+r.stderr)
  rows.append({'identity':identity,'exit':r.returncode})
 finally:p.write_bytes(good)
assert len(rows)>=32
(e/'v7-resource-tamper.json').write_text(json.dumps(rows,indent=2)+'\n')
PYTAMPER
# Actual manifest resource tamper tests use their own independent temporary bundle.
bash "$repo/native/packaging/test_resource_manifest.sh" "$repo" "$evidence/tamper" > "$evidence/tamper.log" 2>&1
printf 'Seven isolated invocations and strict numeric comparisons passed. HUMOTO synthetic full=4 frames/820 scalars; window=2 frames/410 scalars.\n' > "$evidence/RESULT.txt"
