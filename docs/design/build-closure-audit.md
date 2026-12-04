# Local native build closure audit

Audit host: Apple Silicon macOS, AppleClang 21. Local execution only.

## Changes

The repository root now owns top-level options, third-party registration and test
policy. EMR module ordering belongs to `native/emr/CMakeLists.txt`. No source or
arithmetic was changed. UMR Clarabel's default library suffix uses CMake's host
suffix; ELF-specific `--disable-new-dtags` is limited to non-Apple Unix.

`UMR_REQUIRE_RETARGET_PIPELINE=ON` is an explicit deployment gate. It fails unless
`umr-pipeline` exists. Each configure writes `native/capabilities.txt` in the build
tree, so a successful minimal build cannot be reported as a complete UMR runtime.
This gate only covers retarget/export, not every optional viewer or asset workflow.

## Evidence

- Root configure and build succeed after ownership cleanup.
- CTest: 49 tests, 47 pass. `elastiqp.solvers` and `elastiqp.bcl_creep` still fail;
  they were not suppressed or modified.
- `otool -L` on `umr-native` and `htmr-emr-pipeline-replay` shows native compression,
  YAML, C++ and system libraries, no Python or Torch runtime. This is a direct
  dependency inspection, not proof covering all dynamically loaded branches.
- Repository Python-artifact check passes in the suite.
- Explicit full configure with solver/numerics/sparse/body-model enabled stops at
  the required pinned `UMR_BLAS_LIBRARY` (OpenBLAS ILP64). No alternate BLAS was
  substituted. Full inherited UMR is therefore not built or regression-accepted.

## Remaining portability/dependency work

Native ATen configuration still assumes Linux `.so` CUDA libraries and
`--no-as-needed`; its CPU/CUDA probe also requires CUDA. macOS CPU-only linking
needs a separately verified path, preserving CUDA behavior on Linux. Pinned
MuJoCo, ILP64 NumPy-compatible and LP64 SciPy-compatible OpenBLAS, Clarabel runtime,
ATen and optional USD assets must be supplied before full validation. The default
build currently disables solver/numerics/sparse/body-model, so its successful
`umr-native` target is not evidence that motion retargeting works.

The inherited 1100-line native build file remains a restructuring task. Splitting
it without a full dependency build would give weaker assurance than retaining
its current target/dependency order. EMR's module ownership has been cleaned up;
no broad unverified source moves were performed in this audit.
