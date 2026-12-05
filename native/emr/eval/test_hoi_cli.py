#!/usr/bin/env python3
"""Public CLI contract; catches fallback to the legacy difference runner."""
import json,os,subprocess,sys,tempfile
from pathlib import Path
binary=Path(sys.argv[1]).resolve()
help=subprocess.run([str(binary),'eval','hoi','--help'],capture_output=True,text=True)
assert help.returncode==0 and '--run' in help.stdout and '--floating-ref' in help.stdout, help.stdout+help.stderr
with tempfile.TemporaryDirectory(prefix='htmr-hoi-eval-cli-') as td:
 root=Path(td); (root/'run/eval').mkdir(parents=True)
 manifest=root/'clips.json'
 manifest.write_text(json.dumps({'clips':[{'dataset':'grab','sequence':'s1/a','tags':['rigid']},{'dataset':'grab','sequence':'s1/b','tags':['rigid']}],'groups':{'development':['s1/a']}}))
 config=root/'metrics.json'; config.write_text(json.dumps({'spec':'test','groups':[{'name':'Acceptance','rows':[{'key':'x','label':'x','pool':'pooled:n'},{'key':'peak','label':'peak','pool':'max'},{'key':'solve_fps','label':'FPS','pool':'fps'}]}],'gates':[{'name':'x','label':'x','key':'x','op':'>=','value':10},{'name':'r2','label':'r2','key':'peak','op':'<=','value':3,'round':2}],'targets':[{'key':'x','op':'>=','value':10}]}))
 for clip,x,n,peak,seconds,frames,r2 in [('s1_a',10,1,2,1,2,100.),('s1_b',30,3,4,3,6,0.)]:
  row={'clip':clip,'x':x,'n':n,'peak':peak,'solve_s':seconds,'frames':frames,'pass':100.,'pass_r2':r2,'gates':{'x':True,'r2':bool(r2)}}
  (root/'run/eval'/f'{clip}.json').write_text(json.dumps(row))
 before={p.name:p.read_bytes() for p in (root/'run/eval').iterdir()}
 args=['eval','hoi','--run','emr=run','--clips',str(manifest),'--out','tables/result','--groups','--by-tag','--metrics',str(config)]
 env={**os.environ,'EMR_OUTPUTS_DIR':str(root)}
 p=subprocess.run([str(binary),*args],capture_output=True,text=True,env=env)
 assert p.returncode==0,p.stderr
 out=json.loads((root/'tables/result.json').read_text())
 assert list(out['summary'])==['all','development','tag:rigid']
 a=out['summary']['all']['emr'];assert a['x']==25 and a['peak@worst']==4 and a['solve_fps']==2
 assert a['pass_count']==2 and a['pass_r2_count']==1 and a['gate_pass']['r2']==50
 assert out['summary']['development']['emr']['x']==10
 assert all(not Path(x).is_absolute() for x in out['runs'].values())
 assert (root/'tables/result.md').read_text().count('### Per clip')==1
 assert before=={p.name:p.read_bytes() for p in (root/'run/eval').iterdir()},'cache unexpectedly rewritten'
 equals=subprocess.run([str(binary),'eval','hoi','--run=emr=run','--clips='+str(manifest),'--out=tables/equals','--metrics='+str(config),'--groups','--by-tag'],capture_output=True,text=True,env=env)
 assert equals.returncode==0,equals.stderr
 assert json.loads((root/'tables/equals.json').read_text())==out
 # Worker children use the same cache and terminate before writing a report.
 cpus=sorted(os.sched_getaffinity(0))[:2]
 if len(cpus)==2:
  w=subprocess.run([str(binary),*args,'--cores',','.join(map(str,cpus))],capture_output=True,text=True,env=env)
  assert w.returncode==0,w.stderr
  assert json.loads((root/'tables/result.json').read_text())==out
  assert before=={p.name:p.read_bytes() for p in (root/'run/eval').iterdir()}
 for invalid in [[],['--run','emr=run','--clips'],['--run','emr=run','--unknown']]:
  bad=subprocess.run([str(binary),'eval','hoi',*invalid],capture_output=True,text=True,env=env)
  assert bad.returncode!=0,invalid

print('HOI help/cache/group/tag/weighted pooling contract passed')
