//! Diagnostic-only thread-local timing. Arithmetic and solver settings are untouched.
#![allow(missing_docs)]
use std::cell::RefCell;
use std::time::Instant;
pub const NAMES: [&str; 17] = ["setup", "presolve", "equilibration", "kktinit", "solve", "default start", "IP iteration", "scale cones", "kkt update", "kkt solve", "post-process", "numeric factorization", "initial backsolve", "iterative refinement", "refinement backsolve", "regularize and refactor", "direct kkt solve"];
#[derive(Clone, Copy, Default)]
pub struct Entry { pub inclusive: f64, pub exclusive: f64, pub calls: u64 }
#[derive(Default)]
struct State { enabled: bool, entries: [Entry; 17], stack: Vec<f64> }
thread_local! { static STATE: RefCell<State> = RefCell::new(State::default()); }
pub fn reset(enabled: bool) { STATE.with(|s| { let mut s=s.borrow_mut(); assert!(s.stack.is_empty()); s.enabled=enabled; s.entries=[Entry::default();17]; }); }
pub fn read(index: usize) -> Option<Entry> { STATE.with(|s| s.borrow().entries.get(index).copied()) }
pub struct Guard { start: Option<Instant>, index: usize }
impl Guard {
    pub fn new(name: &str) -> Self {
        STATE.with(|s| { let mut s=s.borrow_mut();
            if !s.enabled { return Self{start:None,index:0}; }
            let index=NAMES.iter().position(|v| *v==name).expect("unknown diagnostic phase");
            s.stack.push(0.0); Self{start:Some(Instant::now()),index}
        })
    }
}
impl Drop for Guard {
    fn drop(&mut self) {
        if let Some(start)=self.start {
            let seconds=start.elapsed().as_secs_f64();
            STATE.with(|s| { let mut s=s.borrow_mut(); let children=s.stack.pop().unwrap();
                let e=&mut s.entries[self.index]; e.inclusive+=seconds; e.exclusive+=seconds-children; e.calls+=1;
                if let Some(parent)=s.stack.last_mut() { *parent+=seconds; }
            });
        }
    }
}
