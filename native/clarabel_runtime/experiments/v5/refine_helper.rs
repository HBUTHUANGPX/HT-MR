use crate::algebra::{CscMatrix,FloatT};
use crate::solver::core::CoreSettings;
use std::any::TypeId;
#[repr(C)]
struct RefineJob {
 n:usize,lp:*const usize,li:*const usize,lx:*const f64,perm:*const usize,dinv:*const f64,
 kp:*const usize,ki:*const usize,kx:*const f64,rhs:*const f64,initial_e:*const f64,initial_dx:*const f64,
 generation:u64,reltol:f64,abstol:f64,stopratio:f64,maxiter:usize,enabled:i32,trace:i32,
 output:*mut u64,output_words:usize,
}
extern "C" {fn umr_refine_call_v4(job:*const RefineJob)->i32;pub fn umr_refine_finish_v4()->i32;}
pub fn enabled()->bool {std::env::var("UMR_GPU_REFINE_MODE").map_or(false,|x|x=="shadow"||x=="replace")}
pub(crate) fn replace()->bool {std::env::var("UMR_GPU_REFINE_MODE").map_or(false,|x|x=="replace")}
fn scalar<T:'static>(x:T)->f64 {assert_eq!(TypeId::of::<T>(),TypeId::of::<f64>());unsafe{*(&x as *const T).cast::<f64>()}}
pub(crate) fn run<T:FloatT>(generation:u64,lp:&[usize],li:&[usize],lx:&[T],perm:&[usize],dinv:&[T],
 kkt:&CscMatrix<T>,b:&[T],e:&[T],dx:&[T],settings:&CoreSettings<T>)->Option<Vec<u64>> {
 if !enabled(){return None}
 assert!(std::env::var_os("UMR_GPU_QDLDL_CUBIN").is_none(),"primitive GPU probe would contaminate fused CPU oracle");
 assert_eq!(TypeId::of::<T>(),TypeId::of::<f64>());
 let n=b.len();let maxiter=settings.iterative_refinement_max_iter as usize;
 let trace=!replace();let size=3+3*n+if trace{(maxiter+3)*(3+3*n)}else{0};
 let mut out=vec![0u64;size];
 let job=RefineJob{n,lp:lp.as_ptr(),li:li.as_ptr(),lx:lx.as_ptr().cast(),perm:perm.as_ptr(),dinv:dinv.as_ptr().cast(),
 kp:kkt.colptr.as_ptr(),ki:kkt.rowval.as_ptr(),kx:kkt.nzval.as_ptr().cast(),rhs:b.as_ptr().cast(),
 initial_e:e.as_ptr().cast(),initial_dx:dx.as_ptr().cast(),generation,
 reltol:scalar(settings.iterative_refinement_reltol),abstol:scalar(settings.iterative_refinement_abstol),
 stopratio:scalar(settings.iterative_refinement_stop_ratio),maxiter,enabled:settings.iterative_refinement_enable as i32,
 trace:trace as i32,output:out.as_mut_ptr(),output_words:size};
 assert_eq!(unsafe{umr_refine_call_v4(&job)},0,"fused CUDA refinement failed");Some(out)
}
pub(crate) fn trace<T:FloatT>(out:&mut Vec<u64>,event:u64,error:T,ratio:T,x:&[T],e:&[T],dx:&[T]) {
 if !enabled()||replace(){return}out.extend([event,scalar(error).to_bits(),scalar(ratio).to_bits()]);
 for a in [x,e,dx]{out.extend(a.iter().map(|v|scalar(*v).to_bits()));}
}
pub(crate) fn verify<T:FloatT>(candidate:&[u64],success:bool,x:&[T],e:&[T],dx:&[T],trace:&[u64]) {
 let n=x.len();assert_eq!(candidate[0],success as u64,"refinement status changed");
 let mut expected=Vec::new();for a in [x,e,dx]{expected.extend(a.iter().map(|v|scalar(*v).to_bits()));}
 assert_eq!(&candidate[3..3+3*n],expected.as_slice(),"refinement final state changed");
 let width=3+3*n;assert_eq!(candidate[1] as usize,trace.len()/width,"refinement trace count changed");
 assert_eq!(&candidate[3+3*n..3+3*n+trace.len()],trace,"refinement per-round state changed");
 let swaps=trace.chunks(width).filter(|r|r[0]==4||r[0]==6).count()%2;
 assert_eq!(candidate[2] as usize,swaps,"refinement swap parity changed");
}
pub(crate) fn consume<T:FloatT>(candidate:&[u64],x:&mut[T],e:&mut[T],dx:&mut[T])->bool {
 assert_eq!(TypeId::of::<T>(),TypeId::of::<f64>());let n=x.len();
 for (i,a) in [x,e,dx].into_iter().enumerate(){unsafe{std::ptr::copy_nonoverlapping(candidate.as_ptr().add(3+i*n).cast::<T>(),a.as_mut_ptr(),n)}}
 candidate[0]!=0
}
