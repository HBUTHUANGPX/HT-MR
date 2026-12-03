#!/usr/bin/env python3
"""Stage isolated v5 (ABI v4) on top of SHA-verified v3 source, no default-runtime edits."""
from pathlib import Path
import argparse,subprocess,sys,hashlib,json
p=argparse.ArgumentParser();p.add_argument('--clarabel-source',required=True);p.add_argument('--clarabel-archive',required=True);p.add_argument('--out',required=True);a=p.parse_args()
here=Path(__file__).resolve().parent
subprocess.run([sys.executable,str(here.parent/'v3/prepare_gpu_qdldl.py'),'--clarabel-source',a.clarabel_source,'--clarabel-archive',a.clarabel_archive,'--out',a.out],check=True)
out=Path(a.out);crate=out/'clarabel'
def edit(path,old,new):
 s=path.read_text();assert s.count(old)==1,(str(path),old,s.count(old));path.write_text(s.replace(old,new))
helper=crate/'src/umr_fused_refine.rs';helper.write_text((here/'refine_helper.rs').read_text())
with (crate/'src/lib.rs').open('a') as f:f.write('\n#[doc(hidden)] pub mod umr_fused_refine;\n')
# v4 probe exports versioned v3-derived primitive APIs, while the fused API is separate.
for path in (crate/'src/umr_gpu_probe.rs',out/'replay/src/lib.rs'):
 path.write_text(path.read_text().replace('_v3','_v4'))
base=crate/'src/solver/core/kktsolvers/direct/quasidef'
edit(base/'mod.rs','    fn update_values(&mut self, index: &[usize], values: &[T]);','''    fn umr_refine_candidate(&self, _kkt:&CscMatrix<T>, _b:&[T], _e:&[T], _dx:&[T],
        _settings:&crate::solver::core::CoreSettings<T>)->Option<Vec<u64>> {None}
    fn update_values(&mut self, index: &[usize], values: &[T]);''')
edit(base/'ldlsolvers/qdldl.rs','    fn update_values(&mut self, index: &[usize], values: &[T]) {','''    fn umr_refine_candidate(&self,kkt:&CscMatrix<T>,b:&[T],e:&[T],dx:&[T],settings:&CoreSettings<T>)->Option<Vec<u64>> {
        self.factors.umr_refine_candidate(kkt,b,e,dx,settings)
    }
    fn update_values(&mut self, index: &[usize], values: &[T]) {''')
edit(crate/'src/qdldl/qdldl.rs','    pub(crate) fn umr_external_solve(&self, x: &mut [T], b: &[T]) -> bool {','''    pub(crate) fn umr_refine_candidate(&self,kkt:&CscMatrix<T>,b:&[T],e:&[T],dx:&[T],settings:&crate::solver::core::CoreSettings<T>)->Option<Vec<u64>> {
        crate::umr_fused_refine::run(self.umr_generation,&self.L.colptr,&self.L.rowval,&self.L.nzval,&self.perm,&self.Dinv,kkt,b,e,dx,settings)
    }
    pub(crate) fn umr_external_solve(&self, x: &mut [T], b: &[T]) -> bool {''')
d=base/'directldlkktsolver.rs'
edit(d,'        self.ldlsolver.solve(&self.KKT, &mut self.x, &mut self.b);','''        let candidate=self.ldlsolver.umr_refine_candidate(&self.KKT,&self.b,&self.work1,&self.work2,settings);
        if crate::umr_fused_refine::enabled() { assert!(candidate.is_some(),"fused backend requires QDLDL"); }
        if crate::umr_fused_refine::replace() {
            let success=crate::umr_fused_refine::consume(candidate.as_ref().unwrap(),&mut self.x,&mut self.work1,&mut self.work2);
            if success {self.getlhs(lhsx,lhsz);} return success;
        }
        let mut trace=Vec::new();
        self.ldlsolver.solve(&self.KKT, &mut self.x, &mut self.b);
        crate::umr_fused_refine::trace(&mut trace,0,T::zero(),T::zero(),&self.x,&self.work1,&self.work2);''')
edit(d,'self.iterative_refinement(settings)','self.iterative_refinement(settings,&mut trace)')
edit(d,'        if is_success {\n            self.getlhs(lhsx, lhsz);','''        if let Some(candidate)=candidate {crate::umr_fused_refine::verify(&candidate,is_success,&self.x,&self.work1,&self.work2,&trace);}
        if is_success {
            self.getlhs(lhsx, lhsz);''')
edit(d,'fn iterative_refinement(&mut self, settings: &CoreSettings<T>) -> bool','fn iterative_refinement(&mut self, settings: &CoreSettings<T>,trace:&mut Vec<u64>) -> bool')
edit(d,'        let mut norme = _get_refine_error(e, b, &KKTsym, x);','''        let mut norme = _get_refine_error(e, b, &KKTsym, x);
        crate::umr_fused_refine::trace(trace,1,norme,normb,x,e,dx);''')
edit(d,'                //within tolerance.  Exit','''                crate::umr_fused_refine::trace(trace,2,norme,T::zero(),x,e,dx);
                //within tolerance.  Exit''')
edit(d,'            if !norme.is_finite() {\n                return false;','''            if !norme.is_finite() {
                crate::umr_fused_refine::trace(trace,3,norme,T::zero(),x,e,dx);
                return false;''')
edit(d,'                break;\n            }\n            std::mem::swap(x, dx);','''                crate::umr_fused_refine::trace(trace,if improved_ratio>T::one(){4}else{5},norme,improved_ratio,x,e,dx);
                break;
            }
            std::mem::swap(x, dx);
            crate::umr_fused_refine::trace(trace,6,norme,improved_ratio,x,e,dx);''')
paths=[helper,base/'mod.rs',base/'ldlsolvers/qdldl.rs',crate/'src/qdldl/qdldl.rs',d,crate/'src/umr_gpu_probe.rs',out/'replay/src/lib.rs']


edit(out/'replay/src/main.rs','    fs::write(&args[2], serde_json::to_vec(&results)?)?;','''    if clarabel::umr_fused_refine::enabled() && unsafe {clarabel::umr_fused_refine::umr_refine_finish_v4()} != 0 {
        return Err("No actual fused CUDA refinement work observed".into());
    }
    fs::write(&args[2], serde_json::to_vec(&results)?)?;''')

paths.append(out/'replay/src/main.rs')
(out/'v5_provenance.json').write_text(json.dumps({str(p.relative_to(out)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},indent=2)+'\n')
