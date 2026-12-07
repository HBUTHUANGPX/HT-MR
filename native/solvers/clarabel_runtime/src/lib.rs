//! Versioned native Clarabel C ABI. Callers own input buffers; the handle owns
//! all solver state and result buffers.
#![deny(unsafe_op_in_unsafe_fn)]

use clarabel::algebra::CscMatrix;
use clarabel::solver::{DefaultSettings, DefaultSolver, IPSolver, SupportedConeT};
use std::ffi::{c_char, c_void, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::{mem, ptr, slice};

#[repr(C)]
pub struct CscView {
    pub rows: usize,
    pub cols: usize,
    pub nnz: usize,
    pub colptr: *const usize,
    pub rowval: *const usize,
    pub values: *const f64,
}

#[repr(C)]
pub struct ConeView {
    pub kind: u32,
    pub dim: usize,
    pub parameter: f64,
}

#[repr(C)]
pub struct SolutionView {
    pub n: usize,
    pub m: usize,
    pub x: *const f64,
    pub s: *const f64,
    pub z: *const f64,
    pub status: *const c_char,
    pub iterations: u32,
    pub objective: f64,
    pub dual_objective: f64,
    pub primal_residual: f64,
    pub dual_residual: f64,
}

struct Handle {
    solver: DefaultSolver<f64>,
    status: CString,
}

#[cfg(feature = "deep-profile")]
thread_local! {
    static BACKEND_COUNTS: std::cell::Cell<[u64; 3]> = const { std::cell::Cell::new([0; 3]) };
}

unsafe fn input<'a, T>(p: *const T, n: usize) -> Result<&'a [T], String> {
    if n == 0 {
        return Ok(&[]);
    }
    if p.is_null()
        || !(p as usize).is_multiple_of(mem::align_of::<T>())
        || n > (isize::MAX as usize) / mem::size_of::<T>()
    {
        return Err("invalid null, alignment or size in solver buffer".into());
    }
    // SAFETY: `p` is non-null, aligned to `T`, and `n * size_of::<T>() <= isize::MAX`;
    // the FFI caller guarantees `n` contiguous initialized elements outliving this call.
    Ok(unsafe { slice::from_raw_parts(p, n) })
}

unsafe fn matrix(v: &CscView) -> Result<CscMatrix<f64>, String> {
    let count = v.cols.checked_add(1).ok_or("CSC column count overflow")?;
    // SAFETY: Caller guarantees `v` fields point to buffers matching `cols` and `nnz`.
    let (p, rows, values) = unsafe {
        (
            input(v.colptr, count)?,
            input(v.rowval, v.nnz)?,
            input(v.values, v.nnz)?,
        )
    };
    if p[0] != 0
        || p[v.cols] != v.nnz
        || p.windows(2).any(|x| x[0] > x[1])
        || rows.iter().any(|&x| x >= v.rows)
    {
        return Err("invalid CSC indices".into());
    }
    Ok(CscMatrix::new(
        v.rows,
        v.cols,
        p.to_vec(),
        rows.to_vec(),
        values.to_vec(),
    ))
}

unsafe fn write_error(out: *mut c_char, capacity: usize, message: &str) {
    if out.is_null() || capacity == 0 {
        return;
    }
    let bytes = message.as_bytes();
    let n = bytes.len().min(capacity - 1);
    // SAFETY: `out` is non-null and writable for `capacity >= n + 1` bytes, and
    // `message` lives in Rust stack/heap memory disjoint from the caller buffer.
    unsafe {
        ptr::copy_nonoverlapping(bytes.as_ptr(), out.cast(), n);
        *out.add(n) = 0;
    }
}

unsafe fn guard<F: FnOnce() -> Result<(), String>>(out: *mut c_char, capacity: usize, f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(Ok(())) => {
            // SAFETY: Forwarded from FFI caller's `message` and `message_capacity`.
            unsafe { write_error(out, capacity, "") };
            0
        }
        Ok(Err(message)) => {
            // SAFETY: Forwarded from FFI caller's `message` and `message_capacity`.
            unsafe { write_error(out, capacity, &message) };
            -1
        }
        Err(_) => {
            // SAFETY: Forwarded from FFI caller's `message` and `message_capacity`.
            unsafe { write_error(out, capacity, "panic inside native Clarabel") };
            -2
        }
    }
}

#[no_mangle]
pub extern "C" fn umr_solver_abi_version() -> u32 {
    1
}

/// Create a Clarabel solver handle for a conic QP `min 0.5 x^T P x + q^T x` s.t. `A x + s = b`.
///
/// # Safety
/// - `p` and `a` must point to valid `CscView` structs whose backing index/value arrays
///   are valid for the declared lengths.
/// - `q` and `b` must point to `p.cols` and `a.rows` finite/valid `f64` values respectively.
/// - `cones` must point to `cone_count` valid `ConeView` elements.
/// - If `settings_len > 0`, `settings_json` must point to `settings_len` readable bytes.
/// - `output` must point to a writable `*mut c_void`; if `message_capacity > 0` and
///   `message` is non-null, `message` must be writable for `message_capacity` bytes.
#[no_mangle]
pub unsafe extern "C" fn umr_solver_create(
    p: *const CscView,
    q: *const f64,
    a: *const CscView,
    b: *const f64,
    cones: *const ConeView,
    cone_count: usize,
    settings_json: *const u8,
    settings_len: usize,
    output: *mut *mut c_void,
    message: *mut c_char,
    message_capacity: usize,
) -> i32 {
    if !output.is_null() {
        // SAFETY: `output` was checked non-null and points to caller-owned pointer storage.
        unsafe { *output = ptr::null_mut() };
    }
    let body = || {
        if p.is_null() || a.is_null() || output.is_null() {
            return Err("null solver argument".into());
        }
        // SAFETY: `p` and `a` are non-null and valid `CscView` pointers per FFI contract.
        let p_mat = unsafe { matrix(&*p)? };
        // SAFETY: `a` is non-null and valid per FFI contract.
        let a_mat = unsafe { matrix(&*a)? };
        if p_mat.m != p_mat.n || a_mat.n != p_mat.n {
            return Err("QP matrix dimensions do not agree".into());
        }
        // SAFETY: `q`, `b`, and `cones` satisfy lengths `p_mat.n`, `a_mat.m`, `cone_count`.
        let q_slice = unsafe { input(q, p_mat.n)? };
        // SAFETY: `b` points to `a_mat.m` elements.
        let b_slice = unsafe { input(b, a_mat.m)? };
        // SAFETY: `cones` points to `cone_count` elements.
        let cone_views = unsafe { input(cones, cone_count)? };
        let mut parsed = Vec::with_capacity(cone_count);
        let mut total = 0usize;
        for c in cone_views {
            let cone = match c.kind {
                0 => SupportedConeT::ZeroConeT(c.dim),
                1 => SupportedConeT::NonnegativeConeT(c.dim),
                2 => SupportedConeT::SecondOrderConeT(c.dim),
                3 if c.dim == 3 => SupportedConeT::ExponentialConeT(),
                4 if c.dim == 3 => SupportedConeT::PowerConeT(c.parameter),
                _ => return Err("unsupported cone kind/dimension in native ABI".into()),
            };
            total = total.checked_add(c.dim).ok_or("cone dimension overflow")?;
            parsed.push(cone);
        }
        if total != a_mat.m {
            return Err("cone dimensions do not match constraint rows".into());
        }
        let mut settings = if settings_len == 0 {
            DefaultSettings::<f64>::default()
        } else {
            // SAFETY: `settings_json` points to `settings_len` bytes per FFI contract.
            let raw = unsafe { input(settings_json, settings_len)? };
            serde_json::from_slice::<DefaultSettings<f64>>(raw).map_err(|e| e.to_string())?
        };
        if settings.time_limit == f64::MAX {
            settings.time_limit = f64::INFINITY;
        }
        let solver = DefaultSolver::new(&p_mat, q_slice, &a_mat, b_slice, &parsed, settings)
            .map_err(|e| e.to_string())?;
        #[cfg(feature = "deep-profile")]
        BACKEND_COUNTS.with(|counts| {
            let mut value = counts.get();
            let index = match solver.info.linsolver.name.as_str() {
                "qdldl" => 0,
                "faer" => 1,
                _ => 2,
            };
            value[index] += 1;
            counts.set(value);
        });
        let handle = Box::new(Handle {
            solver,
            status: CString::new("Unsolved").unwrap(),
        });
        // SAFETY: `output` was checked non-null above.
        unsafe { *output = Box::into_raw(handle).cast() };
        Ok(())
    };
    // SAFETY: `message` and `message_capacity` satisfy the FFI contract above.
    unsafe { guard(message, message_capacity, body) }
}

/// Solve the QP owned by `handle` and populate `output` with borrowed views into the handle.
///
/// # Safety
/// - `handle` must be a live handle returned by `umr_solver_create` and not concurrently
///   aliased or destroyed.
/// - `output` must point to a writable `SolutionView`; borrowed pointers inside `output`
///   remain valid until the next `umr_solver_solve` or `umr_solver_destroy` on `handle`.
/// - If `message_capacity > 0` and `message` is non-null, `message` must be writable for
///   `message_capacity` bytes.
#[no_mangle]
pub unsafe extern "C" fn umr_solver_solve(
    handle: *mut c_void,
    output: *mut SolutionView,
    message: *mut c_char,
    message_capacity: usize,
) -> i32 {
    let body = || {
        if handle.is_null() || output.is_null() {
            return Err("null solver handle/result".into());
        }
        // SAFETY: `handle` is non-null and uniquely borrowed for the duration of this call.
        let h = unsafe { &mut *handle.cast::<Handle>() };
        h.solver.solve();
        let s = &h.solver.solution;
        h.status = CString::new(format!("{:?}", s.status)).map_err(|e| e.to_string())?;
        // SAFETY: `output` is non-null and writable per FFI contract.
        unsafe {
            *output = SolutionView {
                n: s.x.len(),
                m: s.s.len(),
                x: s.x.as_ptr(),
                s: s.s.as_ptr(),
                z: s.z.as_ptr(),
                status: h.status.as_ptr(),
                iterations: s.iterations,
                objective: s.obj_val,
                dual_objective: s.obj_val_dual,
                primal_residual: s.r_prim,
                dual_residual: s.r_dual,
            };
        }
        Ok(())
    };
    // SAFETY: `message` and `message_capacity` satisfy the FFI contract above.
    unsafe { guard(message, message_capacity, body) }
}

/// Destroy a solver handle previously created by `umr_solver_create`.
///
/// # Safety
/// - `handle` must either be null or a live pointer returned by `umr_solver_create`
///   that has not yet been destroyed.
#[no_mangle]
pub unsafe extern "C" fn umr_solver_destroy(handle: *mut c_void) {
    if !handle.is_null() {
        // SAFETY: `handle` was allocated by `Box::into_raw` in `umr_solver_create`
        // and ownership transfers back here once.
        unsafe { drop(Box::from_raw(handle.cast::<Handle>())) };
    }
}

#[no_mangle]
pub extern "C" fn umr_solver_deep_profile_reset(enabled: u32) {
    #[cfg(feature = "deep-profile")]
    {
        clarabel::deep_profile::reset(enabled != 0);
        BACKEND_COUNTS.with(|c| c.set([0; 3]));
    }
    #[cfg(not(feature = "deep-profile"))]
    let _ = enabled;
}

/// Read thread-local deep-profile counters when built with the `deep-profile` feature.
///
/// # Safety
/// - When `deep-profile` is enabled and `index` is in range, `inclusive`, `exclusive`,
///   and `calls` must either be null (returning null) or point to writable `f64`/`u64` storage.
#[no_mangle]
pub unsafe extern "C" fn umr_solver_deep_profile_read(
    index: u32,
    inclusive: *mut f64,
    exclusive: *mut f64,
    calls: *mut u64,
) -> *const c_char {
    #[cfg(feature = "deep-profile")]
    {
        const NAMES: [&[u8]; 17] = [
            b"clarabel_setup\0",
            b"clarabel_presolve\0",
            b"clarabel_equilibration\0",
            b"clarabel_kktinit\0",
            b"clarabel_solve\0",
            b"clarabel_default_start\0",
            b"clarabel_ip_iteration\0",
            b"clarabel_scale_cones\0",
            b"clarabel_kkt_update\0",
            b"clarabel_kkt_solve\0",
            b"clarabel_post-process\0",
            b"clarabel_numeric_factorization\0",
            b"clarabel_initial_backsolve\0",
            b"clarabel_iterative_refinement\0",
            b"clarabel_refinement_backsolve\0",
            b"clarabel_regularize_and_refactor\0",
            b"clarabel_direct_kkt_solve\0",
        ];
        if (17..20).contains(&index) {
            if inclusive.is_null() || exclusive.is_null() || calls.is_null() {
                return ptr::null();
            }
            const BACKENDS: [&[u8]; 3] = [
                b"clarabel_backend_qdldl_creates\0",
                b"clarabel_backend_faer_creates\0",
                b"clarabel_backend_other_creates\0",
            ];
            // SAFETY: Pointers were checked non-null above and are writable per FFI contract.
            unsafe {
                *inclusive = 0.0;
                *exclusive = 0.0;
                *calls = BACKEND_COUNTS.with(|c| c.get()[(index - 17) as usize]);
            }
            return BACKENDS[(index - 17) as usize].as_ptr().cast();
        }
        if let Some(entry) = clarabel::deep_profile::read(index as usize) {
            if inclusive.is_null() || exclusive.is_null() || calls.is_null() {
                return ptr::null();
            }
            // SAFETY: Pointers were checked non-null above and are writable per FFI contract.
            unsafe {
                *inclusive = entry.inclusive;
                *exclusive = entry.exclusive;
                *calls = entry.calls;
            }
            return NAMES[index as usize].as_ptr().cast();
        }
    }
    let _ = (index, inclusive, exclusive, calls);
    ptr::null()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_1d_nonnegative_qp_via_c_abi() {
        let p_colptr = [0usize, 1usize];
        let p_rowval = [0usize];
        let p_vals = [2.0f64];
        let p_view = CscView {
            rows: 1,
            cols: 1,
            nnz: 1,
            colptr: p_colptr.as_ptr(),
            rowval: p_rowval.as_ptr(),
            values: p_vals.as_ptr(),
        };
        // min x^2 - 2x  s.t. -x + s = -3, s >= 0  =>  x >= 3  =>  x* = 3
        let q = [-2.0f64];
        let a_colptr = [0usize, 1usize];
        let a_rowval = [0usize];
        let a_vals = [-1.0f64];
        let a_view = CscView {
            rows: 1,
            cols: 1,
            nnz: 1,
            colptr: a_colptr.as_ptr(),
            rowval: a_rowval.as_ptr(),
            values: a_vals.as_ptr(),
        };
        let b = [-3.0f64];
        let cones = [ConeView {
            kind: 1,
            dim: 1,
            parameter: 0.0,
        }];
        let mut handle: *mut c_void = ptr::null_mut();
        let mut msg = [0 as c_char; 128];
        // SAFETY: Stack buffers match all declared dimensions and outlive the handle.
        unsafe {
            let rc = umr_solver_create(
                &p_view,
                q.as_ptr(),
                &a_view,
                b.as_ptr(),
                cones.as_ptr(),
                cones.len(),
                ptr::null(),
                0,
                &mut handle,
                msg.as_mut_ptr(),
                msg.len(),
            );
            assert_eq!(rc, 0);
            assert!(!handle.is_null());

            let mut sol = SolutionView {
                n: 0,
                m: 0,
                x: ptr::null(),
                s: ptr::null(),
                z: ptr::null(),
                status: ptr::null(),
                iterations: 0,
                objective: 0.0,
                dual_objective: 0.0,
                primal_residual: 0.0,
                dual_residual: 0.0,
            };
            let solve_rc = umr_solver_solve(handle, &mut sol, msg.as_mut_ptr(), msg.len());
            assert_eq!(solve_rc, 0);
            assert_eq!(sol.n, 1);
            let x0 = *sol.x;
            assert!((x0 - 3.0).abs() < 1e-6, "unexpected x0={x0}");
            umr_solver_destroy(handle);
        }
    }
}
