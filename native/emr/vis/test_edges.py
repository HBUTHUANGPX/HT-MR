#!/usr/bin/env python3
"""Frozen short-input checks for Python negative-index/frame-label semantics."""
import argparse, json, os, subprocess, tempfile, shutil
from pathlib import Path
import numpy as np
from PIL import Image

def main():
    p=argparse.ArgumentParser();p.add_argument('--base',type=Path,required=True);p.add_argument('--capture-binary',required=True);p.add_argument('--reference',type=Path,required=True);p.add_argument('--python',required=True);a=p.parse_args()
    env={**os.environ,**json.loads((a.base/'environment.json').read_text())}
    with tempfile.TemporaryDirectory(prefix='htmr-vis-edges-') as tmp:
        d=Path(tmp)
        original=a.base/'fixtures/hoi/s1_fixture.npz'
        for case in ['negative-start','negative-source-frame']:
            source=original
            flags=['--start','-1'] if case=='negative-start' else []
            if case=='negative-source-frame':
                source=d/'negative.npz'
                with np.load(original,allow_pickle=True) as data:
                    arrays={k:data[k] for k in data.files}
                arrays['frames']=arrays['frames'].copy();arrays['frames'][0]=-1
                np.savez(source,**arrays)
                shutil.copy2(original.with_suffix('.json'),source.with_suffix('.json'))
            args=['--result',str(source),'--frames','1','--width','480','--height','80','--still','0',*flags,'--out',str(d/'out.mp4')]
            py=subprocess.run([a.python,str(a.reference/'scripts/visualize/hoi.py'),*args],env=env,cwd=a.reference,capture_output=True,text=True,timeout=90)
            assert py.returncode==0,(case,py.stdout,py.stderr)
            expected=np.asarray(Image.open(d/'out.png').convert('RGB'))
            cap=d/case;local={**env,'HTMR_VIS_RAW_CAPTURE':str(cap)}
            native=subprocess.run([a.capture_binary,'visualize','hoi',*args],env=local,cwd=a.reference,capture_output=True,text=True,timeout=90)
            assert native.returncode==0,(case,native.stdout,native.stderr)
            actual=np.asarray(Image.open(cap/'frame-0.ppm').convert('RGB'))
            assert actual.shape==expected.shape
            # Header text must use the requested index, independently of lookup.
            assert np.array_equal(actual[:28],expected[:28]),case+' title mismatch'
            mae=float(np.abs(actual.astype(float)-expected).mean())
            assert mae<=0.025,(case,mae)
            print(case,'mean_abs_rgb',mae,flush=True)
if __name__=='__main__':main()
