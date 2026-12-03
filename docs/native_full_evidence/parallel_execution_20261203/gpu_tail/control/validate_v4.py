#!/usr/bin/env python3
"""Explicitly invoked, isolated v3/v4 build + GPU correctness gates. Never launches remotely itself."""
import argparse,hashlib,json,os,shutil,subprocess,sys
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('phase',choices=['build','smoke','corpus']);p.add_argument('--version',choices=['v3','v4'],required=True)
p.add_argument('--blocking-event',action='store_true',help='independent host waiting experiment')
p.add_argument('--native-source',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
p.add_argument('--archive',type=Path);p.add_argument('--clarabel-source',type=Path)
p.add_argument('--nvrtc-dir',type=Path);p.add_argument('--cuda-include',default='/usr/local/cuda-11.7/include')
p.add_argument('--scalar-blocks',action='store_true',help='v4 only: distribute scalar QPs one per CUDA block')
p.add_argument('--python',default=sys.executable);p.add_argument('--oracle-script',type=Path);p.add_argument('--corpus',type=Path)
a=p.parse_args();native=a.native_source.resolve();source=native/'clarabel_runtime/experiments'/a.version;out=a.out.resolve();art=out/'artifacts'
if a.scalar_blocks and a.version!='v4':p.error('--scalar-blocks requires v4')
base={k:v for k,v in os.environ.items() if not k.startswith(('UMR_GPU_QDLDL','UMR_GPU_REFINE','UMR_MOCK_CORRUPT'))}
base.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
def run(name,args,env=None):
 with (out/(name+'.log')).open('w') as f:
  f.write(json.dumps([str(v) for v in args])+'\n');f.flush()
  subprocess.run([str(v) for v in args],env=env or base,stdout=f,stderr=subprocess.STDOUT,check=True)
def hashes():
 return {str(f.relative_to(out)):hashlib.sha256(f.read_bytes()).hexdigest() for f in [art/'qdldl_solve.cubin',art/'libumr_qdldl_probe.so',art/('libumr_clarabel_gpu_'+a.version+'.so'),out/'stage/target/release/umr-clarabel-runtime']}
if a.phase=='build':
 if out.exists():raise SystemExit('Refusing to overwrite existing validation directory')
 if not all([a.archive,a.clarabel_source,a.nvrtc_dir]):raise SystemExit('build requires archive/source/nvrtc-dir')
 out.mkdir(parents=True);art.mkdir()
 (out/'build_configuration.json').write_text(json.dumps({'version':a.version,'scalar_blocks':a.scalar_blocks,'blocking_event':a.blocking_event},indent=2)+'\n')
 prep=source/('prepare_gpu_qdldl.py' if a.version=='v3' else 'prepare_fused_refine.py')
 run('prepare',[a.python,prep,'--clarabel-source',a.clarabel_source,'--clarabel-archive',a.archive,'--out',out/'stage'])
 nv=a.nvrtc_dir
 run('compiler',['c++','-O2','-std=c++20','-I'+str(nv/'include'),native/'cuda/build_cubin.cpp',nv/'lib/libnvrtc.so.13','-Wl,-rpath,'+str(nv/'lib'),'-o',art/'build_cubin'])
 run('cubin',[art/'build_cubin',source/'qdldl_solve.cu','sm_89',art/'qdldl_solve.cubin'])
 run('probe',['c++','-O2','-std=c++20','-ffp-contract=off','-pthread','-fPIC','-shared',*(['-DUMR_REFINE_BLOCKING_EVENT=1'] if a.blocking_event else []),*(['-DUMR_V4_SCALAR_BLOCKS=1'] if a.scalar_blocks else []),'-I'+a.cuda_include,source/'qdldl_probe.cpp','-lcuda','-o',art/'libumr_qdldl_probe.so'])
 env=dict(base,RUSTFLAGS=f'-L native={art} -l dylib=umr_qdldl_probe -C link-arg=-Wl,-rpath,{art}')
 run('rust',['cargo','build','--offline','--release','--manifest-path',out/'stage/replay/Cargo.toml','--target-dir',out/'stage/target'],env)
 shutil.copy2(out/'stage/target/release/libumr_clarabel_runtime.so',art/('libumr_clarabel_gpu_'+a.version+'.so'))
 if a.version=='v3':
  run('synthetic_build',['c++','-O2','-std=c++20','-pthread',source/'qdldl_callback_test.cpp',source/'qdldl_coordinator.cpp','-L'+str(art),'-lumr_clarabel_gpu_v3','-lumr_qdldl_probe','-Wl,-rpath,'+str(art),'-o',art/'synthetic'])
 else:
  # Link the real CUDA driver probe. Do NOT compile tests/cuda_mock.cpp or add its header directory.
  run('synthetic_build',['c++','-O2','-std=c++20','-ffp-contract=off','-pthread','-I'+str(source),source/'tests/refine_mock_test.cpp','-L'+str(art),'-lumr_qdldl_probe','-Wl,-rpath,'+str(art),'-o',art/'synthetic'])
 (out/'artifact_hashes.json').write_text(json.dumps(hashes(),indent=2)+'\n')
 print('Built isolated '+a.version+'; no parity claim yet')
else:
 if hashes()!=json.loads((out/'artifact_hashes.json').read_text()):raise SystemExit('Frozen artifact hash changed')
 if not a.oracle_script:raise SystemExit('oracle-script required')
 env=dict(base,LD_LIBRARY_PATH=str(art)+':'+base.get('LD_LIBRARY_PATH',''))
 if a.phase=='smoke':run('synthetic',[art/'synthetic',art/'qdldl_solve.cubin'],env)
 if a.version=='v3':env.update(UMR_GPU_QDLDL_CUBIN=str(art/'qdldl_solve.cubin'),UMR_GPU_QDLDL_CACHE='1',UMR_GPU_QDLDL_FACTOR='1',UMR_GPU_QDLDL_PROGRESS='1')
 else:env.update(UMR_GPU_REFINE_CUBIN=str(art/'qdldl_solve.cubin'),UMR_GPU_QDLDL_PROGRESS='1')
 if a.phase=='corpus':
  if not a.corpus:raise SystemExit('corpus path required')
  digest=hashlib.sha256(a.corpus.read_bytes()).hexdigest()
  if digest!='325727b5379aea1c8f78107e4cfa93b90f99225683527d64096fa82c8508efd2':raise SystemExit('Unexpected QP corpus SHA256')
 for mode in ('shadow','replace'):
  e=dict(env)
  if a.version=='v3':
   if mode=='replace':e['UMR_GPU_QDLDL_REPLACE']='1'
  else:e['UMR_GPU_REFINE_MODE']=mode
  name=a.phase+'_'+mode
  cmd=[a.python,a.oracle_script,out/'stage/target/release/umr-clarabel-runtime',out/(name+'.json')]
  if a.phase=='corpus':cmd.append(a.corpus)
  run(name,cmd,e)
 if hashes()!=json.loads((out/'artifact_hashes.json').read_text()):raise SystemExit('Artifact changed during gates')
 print(a.version+' '+a.phase+' strict gates passed')
