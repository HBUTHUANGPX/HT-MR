// Offline fixture generator for the local staged Rust shadow/replace smoke gate.
use clarabel::algebra::CscMatrix;
use clarabel::solver::{DefaultSettings,SupportedConeT};
fn main(){let mut cases=Vec::new();for n in [2,8,35,36,64]{
 let p=CscMatrix::new(n,n,(0..=n).collect(),(0..n).collect(),(1..=n).map(|i|i as f64).collect());
 let a=CscMatrix::new(2*n,n,(0..=n).map(|i|2*i).collect(),(0..n).flat_map(|i|[i,n+i]).collect(),(0..n).flat_map(|_|[-1.,1.]).collect());
 let q:Vec<_>=(1..=n).map(|i|-(i as f64)).collect();let b:Vec<_>=(0..2*n).map(|i|if i<n{0.}else{2.}).collect();
 let mut settings=DefaultSettings::<f64>::default();settings.verbose=false;settings.time_limit=f64::MAX;
 cases.push(serde_json::json!({"P":p,"q":q,"A":a,"b":b,"cones":[SupportedConeT::<f64>::NonnegativeConeT(2*n)],"settings":settings}));}
 std::fs::write(std::env::args().nth(1).unwrap(),serde_json::to_vec(&cases).unwrap()).unwrap();}
