#!/usr/bin/env bash
# Offline acceptance orchestration only. Python is the external original oracle,
# never the native production entrypoint. Does not download or relocate assets.
set -euo pipefail
if [[ ${1:-} == --help ]]; then
  cat <<'HELP'
After the main agent validates transfer commit 3641b66, set:
  UMR_ASSETS_VERIFIED_COMMIT=3641b66
  UMR_PARITY_SCOPE=cpu-same-host|cuda-reference
  UMR_FULL_BINARY, UMR_ORACLE_PYTHON
  UMR_G1_CONFIG, UMR_G1_SLOTS
  UMR_PIPLUS_CONFIG, UMR_PIPLUS_PREPARED
  UMR_TRAJECTORY_OUT (new directory)
Optional: UMR_REFERENCE_ROOT, UMR_CAPABILITIES_FILE, LD_LIBRARY_PATH.
Configs must be resolved JSON with relocated absolute input/model/robot/slot paths,
complete frame selection, and explicit retarget.smplx_device=cpu or cuda.
CPU mode is a new same-host comparison, not a historical CUDA reproduction.
Both cases use the original 449a344 check_legacy_full.py, --backends native.
HELP
  exit 0
fi
: "${UMR_ASSETS_VERIFIED_COMMIT:?Wait for main-agent asset verification}"
[[ $UMR_ASSETS_VERIFIED_COMMIT == 3641b66* ]]
for key in UMR_PARITY_SCOPE UMR_FULL_BINARY UMR_ORACLE_PYTHON UMR_G1_CONFIG \
  UMR_G1_SLOTS UMR_PIPLUS_CONFIG UMR_PIPLUS_PREPARED UMR_TRAJECTORY_OUT; do
  [[ -n ${!key:-} ]] || { printf 'Missing %s\n' "$key" >&2; exit 2; }
done
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export UMR_REFERENCE_ROOT=${UMR_REFERENCE_ROOT:-$(dirname "$root")/htmr-deps/umr-reference-449a344}
export UMR_CAPABILITIES_FILE=${UMR_CAPABILITIES_FILE:-$(dirname "$UMR_FULL_BINARY")/capabilities.txt}
export UMR_NATIVE_ROOT="$root"
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_CORETYPE=Haswell
# Native sorting follows the original NumPy 1.26.4 CPU dispatch context.
export OPENBLAS_NUM_THREADS=16
export OMP_NUM_THREADS=16 MKL_NUM_THREADS=16
export BLIS_NUM_THREADS=16 VECLIB_MAXIMUM_THREADS=16 NUMEXPR_NUM_THREADS=16
case $UMR_PARITY_SCOPE in
  cpu-same-host) export CUDA_VISIBLE_DEVICES= ;;
  cuda-reference) ;;
  *) printf 'Invalid UMR_PARITY_SCOPE\n' >&2; exit 2 ;;
esac
[[ -x $UMR_FULL_BINARY && -x $UMR_ORACLE_PYTHON ]]
[[ ! -e $UMR_TRAJECTORY_OUT ]] || { printf 'Output already exists\n' >&2; exit 2; }
mkdir -p "$UMR_TRAJECTORY_OUT"
"$UMR_ORACLE_PYTHON" -B - <<'PY' > "$UMR_TRAJECTORY_OUT/preflight.json"
import os,json,hashlib,importlib
from pathlib import Path
e=os.environ; ref=Path(e['UMR_REFERENCE_ROOT']); root=Path(e['UMR_NATIVE_ROOT'])
caps=dict(line.split('=',1) for line in Path(e['UMR_CAPABILITIES_FILE']).read_text().splitlines() if '=' in line)
for name in ['solver','numerics','sparse','body-model','kinematics','frame','retarget','pipeline']:
    assert caps.get(name)=='enabled',('incomplete native build',name,caps.get(name))
def sha(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
pins=json.loads((root/'native/solvers/clarabel_legacy/native_pins.json').read_text())
for name,want in pins.items():assert sha(ref/'scripts'/name)==want,('changed original',name)
versions={}
for name,want in [('numpy','1.26.4'),('scipy','1.17.1'),('clarabel','0.11.1'),('mujoco','3.3.7')]:
    mod=importlib.import_module(name);versions[name]=mod.__version__;assert mod.__version__==want,(name,mod.__version__,want)
import numpy as np
import torch
assert torch.get_num_threads()==16, ('ATen threads',torch.get_num_threads())
from threadpoolctl import threadpool_info
pools=threadpool_info()
assert pools and all(p['num_threads']==16 for p in pools), pools
scope=e['UMR_PARITY_SCOPE'];device='cpu' if scope=='cpu-same-host' else 'cuda'
versions['torch']=torch.__version__;versions['torch_cuda']=torch.version.cuda
if device=='cuda':
    assert torch.__version__=='2.15.0+cu132' and torch.cuda.is_available(),'pinned CUDA reference unavailable'
else:assert torch.__version__=='2.15.0+cpu','CPU scope requires explicit Torch 2.15.0+cpu'
for key in ['UMR_G1_CONFIG','UMR_PIPLUS_CONFIG']:
    cfg=json.loads(Path(e[key]).read_text());m=cfg['motion'];rt=cfg['retarget']
    assert [m.get('start'),m.get('end'),m.get('stride'),m.get('max_frames')]==[0,-1,1,0],('not full motion',key,m)
    assert rt.get('smplx_device')==device,('explicit device mismatch',key,rt.get('smplx_device'))
    for value in [cfg['smplx_model_dir'],cfg['robot']['xml'],m['data']]:
        assert Path(value).is_absolute() and Path(value).exists(),('unresolved input path',key,value)
assert Path(e['UMR_G1_SLOTS']).is_file()
prepared=Path(e['UMR_PIPLUS_PREPARED'])
for name in ['constrained_slots.npz','regions.npz']:assert (prepared/name).is_file(),name
files=[e['UMR_FULL_BINARY'],e['UMR_G1_CONFIG'],e['UMR_G1_SLOTS'],e['UMR_PIPLUS_CONFIG']]
files += [str(p) for p in prepared.rglob('*') if p.is_file()]
print(json.dumps(dict(scope=scope,transfer_commit=e['UMR_ASSETS_VERIFIED_COMMIT'],versions=versions,reference_pins=pins,
                     numpy_avx512=np.core._multiarray_umath.__cpu_features__['AVX512F'],
                     capabilities=caps,input_sha256={p:sha(p) for p in files},full_trajectory_accepted=False),indent=2))
PY
harness=$UMR_REFERENCE_ROOT/scripts/benchmarks/native_workflow/check_legacy_full.py
status=0
for case_name in g1 piplus; do
  args=(--root "$UMR_REFERENCE_ROOT" --native "$UMR_FULL_BINARY" --backends native
    --out "$UMR_TRAJECTORY_OUT/$case_name")
  if [[ $case_name == g1 ]]; then
    args+=(--config "$UMR_G1_CONFIG" --slots "$UMR_G1_SLOTS")
  else
    args+=(--config "$UMR_PIPLUS_CONFIG" --prepared "$UMR_PIPLUS_PREPARED")
  fi
  printf '%q ' "$UMR_ORACLE_PYTHON" -B "$harness" "${args[@]}" > "$UMR_TRAJECTORY_OUT/$case_name.command"
  printf '\n' >> "$UMR_TRAJECTORY_OUT/$case_name.command"
  code=0
  "$UMR_ORACLE_PYTHON" -B "$harness" "${args[@]}" > "$UMR_TRAJECTORY_OUT/$case_name.log" 2>&1 || code=$?
  printf '%s\n' "$code" > "$UMR_TRAJECTORY_OUT/$case_name.exit"
  if [[ $code != 0 ]]; then status=1; fi
done
if [[ $status != 0 ]]; then exit "$status"; fi
"$UMR_ORACLE_PYTHON" -B - <<'PY'
import os,json,hashlib
from pathlib import Path
out=Path(os.environ['UMR_TRAJECTORY_OUT']);pre=json.loads((out/'preflight.json').read_text())
for path,want in pre['input_sha256'].items():
    with Path(path).open('rb') as f:assert hashlib.file_digest(f,'sha256').hexdigest()==want,('input/binary changed',path)
reports={}
for name,frames in [('g1',3945),('piplus',5771)]:
    report=json.loads((out/name/'report.json').read_text())
    assert len(report)==1 and report[0]==dict(backend='native',frames=frames,fields=12,exact=True),(name,report)
    reports[name]=report[0]
result=dict(scope=pre['scope'],cases=reports,full_trajectory_accepted=True,
            historical_cuda_reproduction_claimed=False,
            note='Same-input current-host dual implementation comparison. Historical frozen outputs and native-only isolation remain separate checks.')
(out/'full-trajectory-summary.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
PY
