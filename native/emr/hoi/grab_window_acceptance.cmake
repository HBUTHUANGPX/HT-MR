include_guard(GLOBAL)
# Synthetic GRAB RAW production acceptance. Never a substitute for real-long data.
# The manifest is external and immutable: {schema:1, synthetic:true, sequence,
# files:{relative-or-absolute-path:sha256}, cases:{full/window:{reference,input,
# report}}, metadata:{robot,clip,fps,part_names} }.
# Every reference/input/report and every raw file must be listed in files.
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST "" CACHE FILEPATH "Pinned synthetic raw GRAB full/window acceptance manifest")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256 "" CACHE STRING "SHA256 of the external GRAB window acceptance manifest (required)")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_RAW_ROOT "" CACHE PATH "Original raw GRAB root; no preconverted inputs")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MODELS "" CACHE PATH "SMPL-X body model root")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANO "" CACHE PATH "MANO model root")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_ASSETS "" CACHE PATH "Raw robot assets root")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_CONFIG_ROOT "" CACHE PATH "Production EMR config root")
set(HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_PYTHON "" CACHE FILEPATH "Test-only Python with NumPy (never production preprocessing)")
if(NOT HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST)
  return()
endif()
if(NOT TARGET htmr-emr-hoi-retarget)
  message(FATAL_ERROR "GRAB window acceptance requires the official htmr-emr-hoi-retarget and raw GRAB loader")
endif()
foreach(_key RAW_ROOT MODELS MANO ASSETS CONFIG_ROOT PYTHON)
  if(NOT EXISTS "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_${_key}}")
    message(FATAL_ERROR "Missing HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_${_key}")
  endif()
endforeach()
string(LENGTH "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256}" _pin_length)
if(NOT _pin_length EQUAL 64 OR NOT HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256 MATCHES "^[0-9a-fA-F]+$")
  message(FATAL_ERROR "An explicit GRAB window acceptance manifest SHA256 pin is required")
endif()
file(SHA256 "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST}" _actual_pin)
string(TOLOWER "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_SHA256}" _expected_pin)
if(NOT _actual_pin STREQUAL _expected_pin)
  message(FATAL_ERROR "GRAB window acceptance manifest SHA256 mismatch")
endif()
set(_grab_window_runner "${CMAKE_CURRENT_BINARY_DIR}/grab_window_synthetic_acceptance.py")
file(WRITE "${_grab_window_runner}" [=[
import hashlib,json,os,pathlib,subprocess,sys
import numpy as np

def require(ok,msg):
    if not ok: raise RuntimeError(msg)
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()
exe,manifest,pin,mode,raw,models,mano,assets,config,out=sys.argv[1:]
manifest=pathlib.Path(manifest);root=manifest.parent
require(sha(manifest)==pin.lower(),'manifest SHA256 changed since configuration')
m=json.loads(manifest.read_text())
require(m['schema']==1 and m['synthetic'] is True,'requires explicitly synthetic manifest schema 1')
def path(s):
    p=pathlib.Path(s);return p if p.is_absolute() else root/p
pins={path(k).resolve():v for k,v in m['files'].items()}
for p,v in pins.items():require(p.is_file() and sha(p)==v,'asset/reference SHA256 mismatch: '+str(p))
raw=pathlib.Path(raw)
for folder in [raw,pathlib.Path(models),pathlib.Path(mano),pathlib.Path(assets),pathlib.Path(config)]:
    sources=[p.resolve() for p in folder.rglob('*') if p.is_file()]
    require(sources and all(p in pins for p in sources),'all input/config/model files must be SHA pinned: '+str(folder))
c=m['cases'][mode]
for key in ['reference','input','report']:require(path(c[key]).resolve() in pins,'unhashed oracle '+key)
out=pathlib.Path(out);out.mkdir(parents=True,exist_ok=True)
# Remove only this test's outputs, so a failed CLI cannot pass on stale results.
for ext in ['npz','json']:
    p=out/(m['metadata']['clip']+'.'+ext)
    if p.exists():p.unlink()
cmd=[exe,'--grab',m['sequence'],'--grab-root',str(raw),'--models',models,
     '--mano',mano,'--assets',assets,'--config-root',config,'--robot',m['metadata']['robot'],'--output',str(out)]
if mode=='window':cmd+=['--window-start','1','--window-stop','11']
(out/'command.json').write_text(json.dumps(cmd,indent=2))
with (out/'cli.log').open('w') as f: rc=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT).returncode
(out/'cli.exit').write_text(str(rc)+'\n')
require(rc==0,'official raw CLI failed; see '+str(out/'cli.log'))
a=np.load(path(c['reference']),allow_pickle=False)
n=np.load(out/(m['metadata']['clip']+'.npz'),allow_pickle=False)
i=np.load(path(c['input']),allow_pickle=False)
require(set(n.files)==set(a.files)|{'frames'},'production NPZ schema/key mismatch')
report={};total=0
for k in a.files:
    u,v=a[k],n[k]
    require(u.dtype==v.dtype and u.shape==v.shape,'dtype/shape mismatch '+k)
    require(np.isfinite(v).all(),'nonfinite '+k)
    bad=np.frombuffer(u.tobytes(),dtype='u1').reshape(u.size,u.dtype.itemsize)!=np.frombuffer(v.tobytes(),dtype='u1').reshape(v.size,v.dtype.itemsize)
    count=int(bad.any(axis=1).sum());report[k]={'values':u.size,'bit_mismatch':count};total+=u.size
require(n['frames'].dtype==np.dtype('<i8'),'source frame dtype')
require(np.array_equal(n['frames'],i['source_frames']),'source frame routing mismatch')
T=4 if mode=='full' else 3
require(n['frames'].tolist()==([0,4,8,12] if mode=='full' else [1,5,9]),'synthetic source frame contract')
require(n['frames'].shape==(T,) and total==m['cases'][mode]['values'],'synthetic fixture size/count changed')
meta=json.loads((out/(m['metadata']['clip']+'.json')).read_text())
original=json.loads(path(c['report']).read_text())
require(set(meta)=={'format','robot','method','clip','fps','joint_names','part_names','object_scale','table_scale','timing','diagnostics','meta'},'JSON schema keys')
require(meta['object_scale']==1.0,'real-size object scale')
require(meta['format']=='emr_hoi_result_v1' and meta['method']=='hand_first','result format/method')
for k,v in m['metadata'].items():require(meta[k]==v,'metadata mismatch '+k)
require(len(meta['joint_names'])==n['q'].shape[1]-7 and len(set(meta['joint_names']))==len(meta['joint_names']),'joint name schema')
require(len(meta['part_names'])==n['part_poses'].shape[1],'part schema')
stable_meta=['method','scene_map','object_placement','object_offset_minus_map_mm','body_config','hand','preset','clip_params','settings']
require(set(meta['meta'])==set(stable_meta),'native metadata schema changed')
require(set(original['meta'])==set(stable_meta)|{'dexterous_mode','object_parts'},'original metadata schema changed')
require(original['meta']['dexterous_mode']=='hand_mesh_object_mesh' and original['meta']['object_parts']=='parts','original synthetic routing metadata')
require(original['mode']==mode and original['frames']==T,'original fixture mode/frame metadata')
require(original['original_commit']=='67ad41c3997b810b0a6b779155f7d9dd57928074','original commit provenance')
loader=original['input_meta']
require(loader['dataset']=='grab' and loader['source_fps']==120.0 and loader['fps']==30.0,'original raw loader contract')
require(loader['source_frames']==n['frames'].tolist(),'original raw loader source frames')
require(loader['window_src']==([1,11] if mode=='window' else None),'original source window contract')
require(loader['crop']==('window' if mode=='window' else 'contact_both'),'original default contact crop/window override')
for k in stable_meta:
    require(meta['meta'][k]==original['meta'][k],'original metadata mismatch '+k)
# These two original loader bookkeeping keys are not serialized by native.
# Assert the differing schemas above explicitly; never claim full meta equality.
require(meta['table_scale']==original['meta']['scene_map']['scale'],'scene/table scale')
require(isinstance(meta['timing'],dict) and isinstance(meta['diagnostics'],dict),'timing/diagnostic schema')
summary={'synthetic':True,'real_long':False,'mode':mode,'values':total,'arrays':report,'source_frames':n['frames'].tolist(),'manifest_sha256':pin,'exit':rc,'metadata_exact_keys':stable_meta,'original_only_metadata_keys':['dexterous_mode','object_parts']}
(out/'comparison.json').write_text(json.dumps(summary,indent=2))
require(all(v['bit_mismatch']==0 for v in report.values()),'strict original reference mismatch; see comparison.json')
print(json.dumps(summary))
]=])
foreach(_mode full window)
  add_test(NAME emr.hoi_grab_window_synthetic_raw_${_mode}_production_exact
    COMMAND "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_PYTHON}" "${_grab_window_runner}"
    "$<TARGET_FILE:htmr-emr-hoi-retarget>" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANIFEST}"
    "${_expected_pin}" "${_mode}" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_RAW_ROOT}"
    "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MODELS}" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_MANO}"
    "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_ASSETS}" "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_CONFIG_ROOT}"
    "${CMAKE_CURRENT_BINARY_DIR}/grab_window-synthetic-acceptance/${_mode}")
  set_tests_properties(emr.hoi_grab_window_synthetic_raw_${_mode}_production_exact PROPERTIES
    ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16;OPENBLAS_NUM_THREADS=16"
    PROCESSORS 16 RUN_SERIAL TRUE TIMEOUT 600 LABELS "hoi;grab_window;synthetic;raw-input;production;exact")
endforeach()

# Parser checks use no assets and must reject before any dataset/model loading.
set(_grab_window_contract "${CMAKE_CURRENT_BINARY_DIR}/grab_window_cli_contract.py")
file(WRITE "${_grab_window_contract}" [=[
import json,pathlib,subprocess,sys
exe,out=sys.argv[1:];out=pathlib.Path(out);out.mkdir(parents=True,exist_ok=True)
cases=[
 ('no_input',['--window-start','1','--window-stop','11'],'choose exactly one raw input'),
 ('missing_stop',['--grab','absent.npz','--window-start','1'],'raw window requires both'),
 ('missing_start',['--grab','absent.npz','--window-stop','11'],'raw window requires both'),
 ('empty',['--grab','absent.npz','--window-start','1','--window-stop','1'],'raw window stop must exceed start'),
 ('negative',['--grab','absent.npz','--window-start','-1','--window-stop','11'],'invalid nonnegative window index'),
 ('trailing',['--grab','absent.npz','--window-start','1x','--window-stop','11'],'invalid nonnegative window index'),
 ('multiple_inputs',['--grab','absent.npz','--humoto','absent','--window-start','1','--window-stop','11'],'choose exactly one raw input'),
]
report=[]
for name,args,error in cases:
 p=subprocess.run([exe,*args],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
 (out/(name+'.log')).write_text(p.stdout)
 report.append(dict(name=name,args=args,exit=p.returncode,expected=error,output=p.stdout))
(out/'results.json').write_text(json.dumps(report,indent=2))
assert all(p['exit']!=0 and p['expected'] in p['output'] for p in report),report
print(json.dumps(report))
]=])
add_test(NAME emr.hoi_grab_window_cli_invalid_contract
  COMMAND "${HTMR_HOI_GRAB_WINDOW_ACCEPTANCE_PYTHON}" "${_grab_window_contract}"
  "$<TARGET_FILE:htmr-emr-hoi-retarget>" "${CMAKE_CURRENT_BINARY_DIR}/grab_window-invalid-contract")
set_tests_properties(emr.hoi_grab_window_cli_invalid_contract PROPERTIES
  ENVIRONMENT "OMP_NUM_THREADS=16;MKL_NUM_THREADS=16;OPENBLAS_NUM_THREADS=16"
  PROCESSORS 16 RUN_SERIAL TRUE TIMEOUT 120 LABELS "hoi;grab_window;raw-input;production;contract")
