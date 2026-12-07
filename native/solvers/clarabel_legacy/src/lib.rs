//! Compact Clarabel C ABI for dense-to-CSC UMR step solves.
#![deny(unsafe_op_in_unsafe_fn)]

use clarabel::algebra::CscMatrix;
use clarabel::solver::{DefaultSettings, DefaultSolver, IPSolver, SupportedConeT};
use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::{ptr, slice};

struct Handle {
    solver: DefaultSolver<f64>,
}

unsafe fn matrix(
    nr: usize,
    nc: usize,
    p: *const usize,
    i: *const usize,
    v: *const f64,
) -> CscMatrix<f64> {
    // SAFETY: Caller provides a valid CSC column-pointer array of length `nc + 1`,
    // and row/value arrays of length `colptr[nc]`.
    let colptr = unsafe { slice::from_raw_parts(p, nc + 1) }.to_vec();
    let nnz = colptr[nc];
    // SAFETY: `i` and `v` have at least `nnz` elements per CSC contract.
    let (rowval, nzval) = unsafe {
        (
            slice::from_raw_parts(i, nnz).to_vec(),
            slice::from_raw_parts(v, nnz).to_vec(),
        )
    };
    CscMatrix::new(nr, nc, colptr, rowval, nzval)
}

/// Construct a Clarabel solver instance from raw CSC arrays and cone specifications.
///
/// # Safety
/// - `pp` must point to `n + 1` elements, and `pi`/`pv` to `pp[n]` elements.
/// - `ap` must point to `n + 1` elements, and `ai`/`av` to `ap[n]` elements.
/// - `q` must point to `n` elements and `b` to `m` elements.
/// - `types` and `dims` must each point to `nc` elements (`0` = nonnegative, `1` = SOC).
#[no_mangle]
pub unsafe extern "C" fn htmr_clarabel_legacy_new(
    n: usize,
    m: usize,
    pp: *const usize,
    pi: *const usize,
    pv: *const f64,
    q: *const f64,
    ap: *const usize,
    ai: *const usize,
    av: *const f64,
    b: *const f64,
    nc: usize,
    types: *const i32,
    dims: *const usize,
) -> *mut c_void {
    catch_unwind(|| {
        // SAFETY: Validated by the FFI caller contract documented on `htmr_clarabel_legacy_new`.
        let (p, a, q_slice, b_slice, type_slice, dim_slice) = unsafe {
            (
                matrix(n, n, pp, pi, pv),
                matrix(m, n, ap, ai, av),
                slice::from_raw_parts(q, n),
                slice::from_raw_parts(b, m),
                slice::from_raw_parts(types, nc),
                slice::from_raw_parts(dims, nc),
            )
        };
        let cones: Vec<SupportedConeT<f64>> = type_slice
            .iter()
            .zip(dim_slice)
            .map(|(&t, &d)| match t {
                0 => SupportedConeT::NonnegativeConeT(d),
                1 => SupportedConeT::SecondOrderConeT(d),
                _ => panic!("unsupported cone"),
            })
            .collect();
        let settings = DefaultSettings::<f64> {
            verbose: false,
            ..Default::default()
        };
        let solver = DefaultSolver::new(&p, q_slice, &a, b_slice, &cones, settings).unwrap();
        Box::into_raw(Box::new(Handle { solver })).cast()
    })
    .unwrap_or(ptr::null_mut())
}

/// Solve the conic QP owned by `ptr` and copy the primal solution into `out`.
///
/// # Safety
/// - `ptr` must be a live handle returned by `htmr_clarabel_legacy_new` and not concurrently aliased.
/// - `out` must point to at least `n` writable `f64` elements.
/// - `iterations` must point to a writable `u32`.
#[no_mangle]
pub unsafe extern "C" fn htmr_clarabel_legacy_solve(
    ptr: *mut c_void,
    out: *mut f64,
    iterations: *mut u32,
) -> i32 {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: `ptr`, `out`, and `iterations` satisfy the FFI contract above.
        unsafe {
            let h = &mut *ptr.cast::<Handle>();
            h.solver.solve();
            slice::from_raw_parts_mut(out, h.solver.solution.x.len())
                .copy_from_slice(&h.solver.solution.x);
            *iterations = h.solver.solution.iterations;
            match format!("{:?}", h.solver.solution.status).as_str() {
                "Solved" => 0,
                "AlmostSolved" => 1,
                _ => -2,
            }
        }
    }))
    .unwrap_or(-1)
}

/// Free a solver handle returned by `htmr_clarabel_legacy_new`.
///
/// # Safety
/// - `ptr` must either be null or a live pointer returned by `htmr_clarabel_legacy_new`.
#[no_mangle]
pub unsafe extern "C" fn htmr_clarabel_legacy_free(ptr: *mut c_void) {
    if !ptr.is_null() {
        // SAFETY: `ptr` was allocated via `Box::into_raw` in `htmr_clarabel_legacy_new`.
        unsafe { drop(Box::from_raw(ptr.cast::<Handle>())) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_1d_box_via_legacy_c_abi() {
        let pp = [0usize, 1usize];
        let pi = [0usize];
        let pv = [2.0f64];
        let q = [0.0f64];
        // -x + s = -1.5, s >= 0 => x >= 1.5 => x* = 1.5
        let ap = [0usize, 1usize];
        let ai = [0usize];
        let av = [-1.0f64];
        let b = [-1.5f64];
        let types = [0i32];
        let dims = [1usize];

        // SAFETY: All slices are valid stack arrays matching n=1, m=1, nc=1.
        unsafe {
            let h = htmr_clarabel_legacy_new(
                1,
                1,
                pp.as_ptr(),
                pi.as_ptr(),
                pv.as_ptr(),
                q.as_ptr(),
                ap.as_ptr(),
                ai.as_ptr(),
                av.as_ptr(),
                b.as_ptr(),
                1,
                types.as_ptr(),
                dims.as_ptr(),
            );
            assert!(!h.is_null());
            let mut x = [0.0f64];
            let mut iters = 0u32;
            let status = htmr_clarabel_legacy_solve(h, x.as_mut_ptr(), &mut iters);
            assert_eq!(status, 0);
            assert!(iters > 0);
            assert!((x[0] - 1.5).abs() < 1e-6);
            htmr_clarabel_legacy_free(h);
        }
    }
}
