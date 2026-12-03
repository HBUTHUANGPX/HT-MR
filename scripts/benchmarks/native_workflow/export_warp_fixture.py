"""Export native normal-Jacobian operator data at a real nonzero G1 pose.
Uses saved geometry bindings and frozen native kinematics executable. Samples
416 evenly spread bound slots; these are representative, not a captured active
normal-constraint set. Does not replay or alter the sequential solver.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('slots','golden','xml','native','out'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--frame',type=int,default=1000)
    p.add_argument('--count',type=int,default=416)
    args=p.parse_args()
    with np.load(args.slots,allow_pickle=False) as f:
        geom,pos,normal=[f[k] for k in ('geom','pos','normal')]
    with np.load(args.golden,allow_pickle=True) as f:
        qpos=np.asarray(f['qpos'][args.frame],dtype=np.float64)
    assert geom.dtype==np.int32 and pos.dtype==normal.dtype==np.float32
    assert args.count>0 and args.count<=len(geom) and np.any(qpos[7:] != 0)
    ids=np.linspace(0,len(geom)-1,args.count,dtype=np.int32)
    with tempfile.TemporaryDirectory(prefix='umr-warp-fixture-') as td:
        source=Path(td)/'input.npz'; result=Path(td)/'native.npz'
        np.savez(source,geom=geom,pos=pos,normal=normal,qpos=qpos,ids=ids)
        subprocess.run([str(args.native.resolve()),str(args.xml.resolve()),str(source),str(result)],check=True)
        with np.load(result,allow_pickle=False) as f:
            normals=f['normals']; jrot=np.stack([f[f'jr{i}'] for i in range(len(ids))]); expected=np.stack([f[f'jn{i}'] for i in range(len(ids))])
    provenance=dict(kind='real trajectory pose and native-bound geometry; representative sampled slots',
                    frame=args.frame,slots=len(ids),selection='evenly spread ids, not captured active constraints',
                    paths={k:str(getattr(args,k).resolve()) for k in ('slots','golden','xml','native')},
                    sha256={k:hashlib.sha256(getattr(args,k).read_bytes()).hexdigest() for k in ('slots','golden','xml','native')})
    args.out.parent.mkdir(parents=True,exist_ok=True)
    np.savez(args.out,normals=normals,jrot=jrot,expected=expected,qpos=qpos,ids=ids,provenance=json.dumps(provenance))
    print(json.dumps(provenance,indent=2))

if __name__=='__main__': main()
