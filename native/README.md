# Native Runtime Architecture (`native/`)

`native/` implements the pure C++20 and Rust runtime engines of **HT-MR** in symmetric, strictly layered directories:

1. **Unified CLI Facade (`native/app/`)**: Thin `htmr` executable dispatching `htmr <spark|emr|umr> ...` via `execv` to keep each domain's BLAS/LAPACK/ATen/Pinocchio providers isolated in separate address spaces.
2. **Shared Foundation (`native/common/`)**: Cross-platform `executable_path()` and `HTMR_*` environment resolution (`htmr-common-platform`), pure-Eigen BVH skeleton/animation parser (`htmr-common-io`), and Linux `.htmr_sha` ELF runtime manifest verification (`htmr-runtime`).
3. **Optimization Solvers (`native/solvers/`, `native/third_party/elastiqp/`)**: Rust Clarabel conic QP C-ABI crates (`htmr-clarabel-runtime` and `htmr-clarabel-legacy`) and vendored C++20 ElastiQP Dual Active-Set / PDAL / IPM solver.
4. **UMR Engine (`native/umr/`)**: `umr-native` modular CMake build (`cmake/`), dense surface-correspondence & interaction-mesh conic QP, MuJoCo kinematics, SuperLU LQR smoothing, multi-worker batch execution, and Viser/EGL rendering.
5. **EMR Engine (`native/emr/`)**: `emr-native` differential-IK locomotion, dexterous hand, and HOI retargeting, evaluation, setup, and CPU software visualization, with all test/replay executables isolated under `<module>/tests/`.
6. **SPARK Engine (`native/spark/`)**: `spark-native` 5-layer unidirectional skeleton-parameter alignment and full-dynamics kinodynamic trajectory optimization (`contracts` $\to$ `math` $\to$ `core` / `io` $\to$ `service` $\to$ `cli`).
7. **Runtime Sealing & Relocatable Packaging (`native/packaging/`)**: Linux ELF `.htmr_sha` manifest sealing, `$ORIGIN` relative RPATH closure, license provenance verification, and `strace` runtime isolation auditing.

## Dependency & Hygiene Contract

- All first-party C++ headers inside `native/` use target-rooted includes (`"common/..."`, `"umr/..."`, `"emr/..."`, `"spark/..."`) with zero cross-directory relative `../` paths and zero global-scope namespace aliases in headers.
- Floating-point determinism is enforced via `-ffp-contract=off -fno-fast-math` on UMR and default EMR targets, with opt-in `-O3 -ffp-contract=fast` isolated to dedicated high-throughput solver targets (`htmr-emr-fast-backend` and `htmr-spark-*`).
- The two Rust Clarabel FFI crates (`native/solvers/clarabel_runtime` and `native/solvers/clarabel_legacy`) are managed by the repository-root Cargo workspace ([`../Cargo.toml`](../Cargo.toml)) with `#![deny(unsafe_op_in_unsafe_fn)]` and documented `// SAFETY:` invariants.
- Large binary and JSON regression fixtures live outside `native/` under [`../tests/fixtures/`](../tests/fixtures/).
- No binary links `libpython` or invokes a Python interpreter at build time or runtime.

## Further Documentation

- System overview, benchmarks, and quickstart: [`../README.md`](../README.md)
- Cross-subsystem architecture & `.npz` contracts: [`../docs/architecture/README.md`](../docs/architecture/README.md)
- EMR module guide: [`emr/README.md`](emr/README.md)
- SPARK manual & mathematical specification: [`../docs/spark/README.md`](../docs/spark/README.md)
- Linux ELF runtime sealing & bundle assembly: [`packaging/README.md`](packaging/README.md)
