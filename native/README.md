# Native Runtime Architecture (`native/`)

`native/` implements the pure C++20 and Rust runtime engines of **HT-MR**:

1. **`umr-native`** (`native/src/`, `native/include/umr/`, `native/clarabel_runtime/`, `native/rust/clarabel_core/`): Dense surface-correspondence, interaction-mesh conic QP (Clarabel via Rust FFI), MuJoCo kinematics, SuperLU LQR smoothing, multi-worker batch execution, and Viser/EGL rendering.
2. **`emr-native`** (`native/emr/`, `native/vendor/elastiqp/`): High-throughput differential IK & ElastiQP Dual Active-Set locomotion, dexterous hand, and HOI retargeting, evaluation, setup, and CPU visualization.
3. **`spark-native`** (`native/spark/`): Strictly layered skeleton-parameter alignment and full-dynamics kinodynamic trajectory optimization (`contracts` $\to$ `math` $\to$ `core` / `io` $\to$ `service` $\to$ `cli`).
4. **Runtime Sealing & Relocatable Packaging** (`native/packaging/`): Linux ELF `.htmr_sha` manifest sealing, `$ORIGIN` relative RPATH closure, license provenance verification, and `strace` runtime isolation auditing.

## Dependency & Include Contract

- All C++ headers inside `native/` use target-rooted includes (`"umr/..."`, `"emr/..."`, `"spark/..."`) rather than cross-directory relative `../` paths.
- Floating-point determinism is enforced via `-ffp-contract=off -fno-fast-math` on UMR and default EMR targets, with opt-in `-O3 -ffp-contract=fast` isolated to dedicated high-throughput solver targets (`htmr-emr-fast-backend` and `htmr-spark-*`).
- The two Rust Clarabel FFI crates (`native/clarabel_runtime` and `native/rust/clarabel_core`) are managed by the repository-root Cargo workspace ([`../Cargo.toml`](../Cargo.toml)) with `#![deny(unsafe_op_in_unsafe_fn)]` and documented `// SAFETY:` invariants.
- No binary links `libpython` or invokes a Python interpreter at build time or runtime.

## Further Documentation

- System overview, benchmarks, and quickstart: [`../README.md`](../README.md)
- EMR module guide: [`emr/README.md`](emr/README.md)
- SPARK manual & mathematical specification: [`../docs/spark/README.md`](../docs/spark/README.md)
- Linux ELF runtime sealing & bundle assembly: [`packaging/README.md`](packaging/README.md)
