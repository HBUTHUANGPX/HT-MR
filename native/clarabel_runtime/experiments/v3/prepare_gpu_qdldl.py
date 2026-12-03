#!/usr/bin/env python3
"""Stage the pinned Clarabel dependency and a native CUDA replay executable."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import tarfile


HELPER = """
use std::any::TypeId;
use std::cell::Cell;
use std::ffi::c_void;

pub type SolveCallback = unsafe extern "C" fn(
    *mut c_void, u64, usize, *const usize, *const usize, *const f64,
    *const usize, *const f64, *const f64, *mut f64,
) -> i32;

thread_local! {
    static CALLBACK: Cell<Option<(SolveCallback, *mut c_void)>> = const { Cell::new(None) };
}

pub fn set_callback(callback: Option<SolveCallback>, user: *mut c_void) {
    CALLBACK.with(|slot| slot.set(callback.map(|function| (function, user))));
}

pub(crate) fn external_solve<T: 'static>(
    generation: u64, columns: &[usize], rows: &[usize], values: &[T],
    perm: &[usize], diagonal: &[T], rhs: &[T], io: &mut [T],
) -> bool {
    if TypeId::of::<T>() != TypeId::of::<f64>() { return false; }
    let Some((callback, user)) = CALLBACK.with(Cell::get) else { return false; };
    let status = unsafe {
        callback(user, generation, rhs.len(), columns.as_ptr(), rows.as_ptr(), values.as_ptr().cast(),
            perm.as_ptr(), diagonal.as_ptr().cast(), rhs.as_ptr().cast(), io.as_mut_ptr().cast())
    };
    assert_eq!(status, 0, "isolated QDLDL solve callback failed");
    true
}

extern "C" {
    pub fn umr_qdldl_probe_finish() -> i32;
    fn umr_qdldl_probe_mode() -> i32;
    fn umr_qdldl_probe_factor_mode() -> i32;
    pub(crate) fn umr_qdldl_probe_factor(n: usize, ap: *const usize, ai: *const usize,
        ax: *const f64, lnz: *const usize, tree: *const usize, signs: *const i8,
        regularize: i32, eps: f64, delta: f64, lp: *mut usize, li: *mut usize,
        lx: *mut f64, lnnz: usize, diagonal: *mut f64, inverse: *mut f64,
        positive: *mut usize, regularized: *mut usize, status: i32) -> i32;
    fn umr_qdldl_probe_record_v3(kind: u32, generation: u64, n: usize,
        columns: *const usize, rows: *const usize, values: *const f64,
        perm: *const usize, diagonal_or_x: *const f64,
        rhs: *const f64, output: *mut f64);
}

pub(crate) fn mode<T: 'static>() -> i32 {
    if TypeId::of::<T>() == TypeId::of::<f64>() {
        unsafe { umr_qdldl_probe_mode() }
    } else {
        0
    }
}

pub(crate) fn factor_mode<T: 'static>() -> i32 {
    if TypeId::of::<T>() == TypeId::of::<f64>() {
        unsafe { umr_qdldl_probe_factor_mode() }
    } else { 0 }
}

pub(crate) fn record<T: 'static>(
    kind: u32, generation: u64, columns: &[usize], rows: &[usize], values: &[T],
    perm: &[usize], diagonal_or_x: &[T], rhs: &[T], output: &mut [T],
) {
    assert_eq!(TypeId::of::<T>(), TypeId::of::<f64>());
    assert_eq!(rhs.len(), output.len());
    assert_eq!(diagonal_or_x.len(), rhs.len());
    let permutation = if perm.is_empty() { std::ptr::null() } else { perm.as_ptr() };
    // Bit-preserving f64 views, guarded by exact type identity.
    unsafe {
        umr_qdldl_probe_record_v3(kind, generation, rhs.len(),
            columns.as_ptr(), rows.as_ptr(), values.as_ptr().cast(),
            permutation, diagonal_or_x.as_ptr().cast(),
            rhs.as_ptr().cast(), output.as_mut_ptr().cast());
    }
}
"""

SOLVE_PRELUDE = """
        let gpu_mode = crate::umr_gpu_probe::mode::<T>();
        let observed_rhs = if gpu_mode != 0 { b.to_vec() } else { Vec::new() };
        if gpu_mode == 2 {
            crate::umr_gpu_probe::record(0, self.umr_generation, &self.L.colptr, &self.L.rowval,
                &self.L.nzval, &self.perm, &self.Dinv, &observed_rhs, b);
            return;
        }

"""

SOLVE_POSTLUDE = """
        if gpu_mode == 1 {
            crate::umr_gpu_probe::record(0, self.umr_generation, &self.L.colptr, &self.L.rowval,
                &self.L.nzval, &self.perm, &self.Dinv, &observed_rhs, b);
        }
"""

RESIDUAL = """
    let gpu_mode = crate::umr_gpu_probe::mode::<T>();
    if gpu_mode != 2 {
        e.copy_from(b);
        KKTsym.symv(e, ξ, -T::one(), T::one()); //#  e = b - Kξ
    }
    if gpu_mode != 0 {
        let matrix = KKTsym.src;
        crate::umr_gpu_probe::record(1, 0, &matrix.colptr, &matrix.rowval,
            &matrix.nzval, &[], ξ, b, e);
    }
"""

FACTOR_HELPER = """
fn umr_gpu_factor<T: FloatT>(
    L: &mut CscMatrix<T>, D: &mut [T], Dinv: &mut [T],
    workspace: &mut QDLDLWorkspace<T>, status: i32,
) -> i32 {
    assert_eq!(std::any::TypeId::of::<T>(), std::any::TypeId::of::<f64>());
    let A = &workspace.triuA;
    unsafe {
        crate::umr_gpu_probe::umr_qdldl_probe_factor(
            A.n, A.colptr.as_ptr(), A.rowval.as_ptr(), A.nzval.as_ptr().cast(),
            workspace.Lnz.as_ptr(), workspace.etree.as_ptr(), workspace.Dsigns.as_ptr(),
            workspace.regularize_enable as i32,
            workspace.regularize_eps.to_f64().unwrap(),
            workspace.regularize_delta.to_f64().unwrap(),
            L.colptr.as_mut_ptr(), L.rowval.as_mut_ptr(), L.nzval.as_mut_ptr().cast(),
            L.nzval.len(), D.as_mut_ptr().cast(), Dinv.as_mut_ptr().cast(),
            &mut workspace.positive_inertia, &mut workspace.regularize_count, status)
    }
}
"""

CALLBACK_EXPORT = """
/// Isolated experiment ABI. The caller retains the borrowed callback userdata
/// until all solves on this thread return and the callback is unset.
#[no_mangle]
pub extern "C" fn umr_solver_set_qdldl_callback_v3(
    callback: Option<clarabel::umr_gpu_probe::SolveCallback>, userdata: *mut std::ffi::c_void,
) {
    clarabel::umr_gpu_probe::set_callback(callback, userdata);
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clarabel-source", type=Path, required=True)
    parser.add_argument("--clarabel-archive", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    source, out = args.clarabel_source.resolve(), args.out.resolve()
    runtime = Path(__file__).resolve().parents[2]
    if out.exists():
        raise SystemExit(f"refusing to overwrite {out}")
    expected = re.search(
        r'name = "clarabel"\nversion = "0.11.1"\nsource = [^\n]+\nchecksum = "([a-f0-9]+)"',
        (runtime / "Cargo.lock").read_text()).group(1)
    if hashlib.sha256(args.clarabel_archive.read_bytes()).hexdigest() != expected:
        raise SystemExit("archive differs from pinned Cargo.lock checksum")
    out.mkdir(parents=True)
    crate = out / "clarabel"
    checked = 0
    with tarfile.open(args.clarabel_archive) as archive:
        for member in archive.getmembers():
            if not member.isfile():
                continue
            name = Path(member.name).relative_to("clarabel-0.11.1")
            if ".." in name.parts:
                raise SystemExit(f"invalid archive member: {name}")
            content = archive.extractfile(member).read()
            if (source / name).read_bytes() != content:
                raise SystemExit(f"upstream file differs: {name}")
            path = crate / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(content)
            checked += 1

    replay = out / "replay"
    (replay / "src").mkdir(parents=True)
    for name in ("Cargo.toml", "Cargo.lock", "src/lib.rs", "src/main.rs"):
        shutil.copy2(runtime / name, replay / name)
    with (replay / "Cargo.toml").open("a") as manifest:
        manifest.write('\n[patch.crates-io]\nclarabel = { path = "../clarabel" }\n')

    def replace(path, before, after):
        content = path.read_text()
        if content.count(before) != 1:
            raise SystemExit(f"patch anchor mismatch: {path}")
        path.write_text(content.replace(before, after))

    helper = crate / "src/umr_gpu_probe.rs"
    helper.write_text(HELPER)
    with (crate / "src/lib.rs").open("a") as handle:
        handle.write("\n#[doc(hidden)]\npub mod umr_gpu_probe;\n")
    solve = crate / "src/qdldl/qdldl.rs"
    replace(solve, "    is_symbolic: bool,\n", "    is_symbolic: bool,\n    umr_generation: u64,\n")
    replace(solve, "        is_symbolic: opts.logical,\n", """        is_symbolic: opts.logical,
        umr_generation: umr_next_generation(),
""")
    replace(solve, """            self.is_symbolic,
        )
    }

    /// Returns the number of nonzeros in A""", """            self.is_symbolic,
        )?;
        self.umr_generation = umr_next_generation();
        Ok(())
    }

    pub(crate) fn umr_external_solve(&self, x: &mut [T], b: &[T]) -> bool {
        crate::umr_gpu_probe::external_solve(self.umr_generation, &self.L.colptr,
            &self.L.rowval, &self.L.nzval, &self.perm, &self.Dinv, b, x)
    }

    /// Returns the number of nonzeros in A""")
    with solve.open("a") as handle:
        handle.write("""
fn umr_next_generation() -> u64 {
    static GENERATION: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    GENERATION.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}
""")
    adapter = crate / "src/solver/core/kktsolvers/direct/quasidef/ldlsolvers/qdldl.rs"
    replace(adapter, "        // NB: QDLDL solves in place\n", """        if self.factors.umr_external_solve(x, b) {
            return;
        }
        // NB: QDLDL solves in place
""")
    anchor = "        // permute b\n"
    replace(solve, anchor, SOLVE_PRELUDE + anchor)
    anchor = "        ipermute(b, tmp, &self.perm);\n"
    replace(solve, anchor, anchor + SOLVE_POSTLUDE)
    anchor = "    // factor using QDLDL C style converted code\n"
    replace(solve, anchor, """
    let gpu_factor = if !logical && !D.is_empty() {
        crate::umr_gpu_probe::factor_mode::<T>()
    } else { 0 };
    if gpu_factor == 2 {
        return match umr_gpu_factor(L, D, Dinv, workspace, 0) {
            0 => Ok(()),
            _ => Err(QDLDLError::ZeroPivot),
        };
    }
""" + anchor)
    anchor = "        &mut workspace.regularize_count,\n    )?;\n\n    workspace.positive_inertia = pos_d_count;"
    replace(solve, anchor, """        &mut workspace.regularize_count,
    );
    if let Ok(value) = pos_d_count {
        workspace.positive_inertia = value;
    }
    if gpu_factor == 1 {
        umr_gpu_factor(L, D, Dinv, workspace, pos_d_count.is_err() as i32);
    }
    pos_d_count?;
""")
    with solve.open("a") as handle:
        handle.write(FACTOR_HELPER)
    with (replay / "src/lib.rs").open("a") as handle:
        handle.write(CALLBACK_EXPORT)
    direct = crate / "src/solver/core/kktsolvers/direct/quasidef/directldlkktsolver.rs"
    replace(direct, "    e.copy_from(b);\n    KKTsym.symv(e, ξ, -T::one(), T::one()); //#  e = b - Kξ\n", RESIDUAL)
    anchor = "        solver.solve();"
    replace(replay / "src/main.rs", "    let mut results", "    let mut qdldl_cases = 0;\n    let mut results")
    replace(replay / "src/main.rs", anchor, """
        qdldl_cases += (solver.info.linsolver.name == "qdldl") as usize;
""" + anchor)
    marker = "    for mut p in problems {"
    replace(replay / "src/main.rs", marker, """    let report_progress = std::env::var_os("UMR_GPU_QDLDL_PROGRESS").is_some();
    let total_qps = problems.len();
""" + marker + """
        if report_progress && !results.is_empty() && results.len() % 100 == 0 {
            eprintln!("qdldl_progress={}/{}", results.len(), total_qps);
        }""")
    anchor = "    fs::write(&args[2], serde_json::to_vec(&results)?)?;"
    replace(replay / "src/main.rs", anchor, """
    eprintln!("qdldl_qps={} total_qps={}", qdldl_cases, results.len());
    if std::env::var_os("UMR_GPU_QDLDL_CUBIN").is_some() &&
       unsafe { clarabel::umr_gpu_probe::umr_qdldl_probe_finish() } != 0 {
        return Err("CUDA QDLDL bitwise gate failed or no QDLDL work observed".into());
    }
""" + anchor)
    (out / "provenance.json").write_text(json.dumps({
        "archive_sha256": expected, "verified_archive_files": checked,
        "changed_source_sha256": {
            str(p.relative_to(out)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (solve, adapter, direct, helper, crate / "src/lib.rs", replay / "src/main.rs")
        },
    }, indent=2) + "\n")
    print(replay / "Cargo.toml")


if __name__ == "__main__":
    main()
