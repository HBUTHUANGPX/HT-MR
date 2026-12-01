import sys,os,json,subprocess,shutil
from pathlib import Path
import numpy as np
binary,repo,config,work=sys.argv[1:];p=Path(work);p.mkdir(parents=True,exist_ok=False)
c=json.loads(Path(config).read_text());source=p/'source';source.mkdir()
with np.load(c['motion']['data']) as raw:
 poses=raw['poses'][:37].reshape(37,-1);trans=raw['trans'][:37]
 if poses.shape[-1]!=165:
  padded=np.zeros((len(poses),165),np.float32);padded[:,:poses.shape[-1]]=poses;poses=padded
 for k,v in dict(poses=poses,trans=trans,betas=raw['betas'] if 'betas' in raw else np.zeros(10),gender=np.array('neutral'),mocap_framerate=np.array(30.)).items():np.save(source/(k+'.npy'),v)
if os.environ.get('UMR_HIPHI_OBJECT'):
 import trimesh
 meshes=p/'object_meshes';meshes.mkdir();obj=meshes/'chair.obj'
 mesh=trimesh.creation.box(extents=[30,30,30]);obj.write_text(trimesh.exchange.obj.export_obj(mesh,include_normals=False,include_color=False))
 (source/'metadata.json').write_text(json.dumps(dict(dataset='hiphi',objects=[dict(object_id='chair',mesh_id='chair')])))
 (source/'object_tracks').mkdir();(source/'object_tracks'/'chair.csv').write_text('px,py,pz,qx,qy,qz,qw\n'+''.join('30,0,90,0,0,0,1\n' for _ in range(37)))
 c['hsi_hoi']=dict(object=dict(object_scale=.01,convert_y_up=False,source_num_samples=64,retarget_size='original'))
 c['solver'].update(object_contact_cost=2.,object_contact_threshold=.3,robot_object_penetration_soft_cost=3.,robot_object_hard_constraint=False)
 c['hiphi']=dict(non_interaction_overrides={})
c['motion'].update(data=str(source),seq_key='actor')
c['correspondence']['slots']='/home/sunteng/HPXLoco_ht/UMR/output/correspondence_unitree_g1_smplx_neutral_betas_c4eb7419e9/correspondence_slots_final.npz'
c['retarget'].update(out=str(p/'result.npz'),stream_chunk_frames=7,decoupled_source_preprocess=False)
c['retarget'].pop('source_feature_cache_root',None)
(p/'config.json').write_text(json.dumps(c));(p/'defaults.json').write_text('{}')
common=['--config',str(p/'config.json'),'--defaults',str(p/'defaults.json'),'--stage','retarget','--skip-view','--work-dir',str(p/'work')]
for name,prefix in [('reference',[sys.executable,str(Path(repo)/'scripts/humanoid_retarget_pipeline_hsi_hoi.py')]),('native',[binary,'hsi-pipeline','--root',repo])]:
 with (p/(name+'.log')).open('w') as log:subprocess.run(prefix+common+['--force-retarget'],env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),stdout=log,stderr=subprocess.STDOUT,check=True)
 if name=='reference':
  shutil.copy2(p/'result.npz',p/'reference.npz')
  if os.environ.get('UMR_HIPHI_OBJECT'):
   shutil.rmtree(p/'object_meshes'/'object_collision');(p/'object_meshes'/'chair.xml').unlink()
with np.load(p/'reference.npz',allow_pickle=True) as a,np.load(p/'result.npz',allow_pickle=True) as b:
 assert a.files==b.files
 for k in a.files:
  assert a[k].shape==b[k].shape and a[k].dtype==b[k].dtype and (np.array_equal(a[k],b[k]) if a[k].dtype.hasobject else a[k].tobytes()==b[k].tobytes()),k
 print(json.dumps(dict(exact=True,frames=len(a['qpos']),fields=len(a.files))),flush=True)
with (p/'reuse.log').open('w') as log:subprocess.run([binary,'hsi-pipeline','--root',repo]+common,stdout=log,stderr=subprocess.STDOUT,check=True)
assert 'reuse retarget result' in (p/'reuse.log').read_text()
print(json.dumps(dict(warm_reuse=True)),flush=True)
