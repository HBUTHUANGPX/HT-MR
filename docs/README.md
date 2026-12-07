# HT-MR Documentation Index & Governance

This directory strictly separates **evergreen canonical documentation** from **historical archives and frozen measurement records**.

## Documentation Contract

Evergreen documents and source-code comments describe **only what the current codebase is, what its contracts are, how to use it, and how to extend it**. They never contain refactoring logs, comparisons against deleted implementations, obsolete experiment IDs, or stale cross-references.

## 1. Evergreen Canonical Documentation

- **[Repository Overview & Quickstart (`../README.md`)](../README.md)**: Unified system architecture (`umr-native`, `emr-native`, `spark-native`), visual demonstrations, performance & physical-fidelity benchmarks, CLI usage, build/packaging instructions, and extension guide.
- **[Native Subsystems & Cargo Workspace (`../native/README.md`)](../native/README.md)**: CMake/Cargo workspace boundaries, C-ABI FFI solver contracts (`umr-clarabel-runtime`, `hpx_clarabel_core`), header hygiene, and subsystem layout.
- **[EMR Native Architecture (`../native/emr/README.md`)](../native/emr/README.md)**: Modular target graph, command families (`locomotion`, `dexterous`, `hoi`, `eval`, `vis`, `setup`), and registry/config resolution for `emr-native`.
- **[SPARK Architecture & User Manual (`spark/README.md`)](spark/README.md)**: 5-layer unidirectional target graph, pipeline stages, `RobotRegistry` / `StageObserver` extension points, `spark-native` CLI reference, `.npz` output specification, and downstream RL integration contract.
- **[SPARK Mathematical & Numerical Specification (`spark/mathematical-specification.md`)](spark/mathematical-specification.md)**: Exact equations, coordinate frames, Lie-group/RNEA analytical derivatives, 17-row Contact Wrench Cone (CWC), dimensionless KDTO formulation, and motion-editing algorithms implemented in `native/spark/`.
- **[SPARK Robot Config Schema (`../configs/spark/README.md`)](../configs/spark/README.md)**: Field-by-field JSON specification for onboarding new humanoid robots.
- **[Native Runtime Packaging & Sealing (`../native/packaging/README.md`)](../native/packaging/README.md)**: Linux ELF runtime sealing (`.htmr_sha`), relative `$ORIGIN` RPATH closure, license provenance, and `strace` isolation verification contracts.

## 2. Frozen Evidence & Historical Archive (Read-Only Reference)

Do **not** infer current API or CLI behavior from archived documents; always consult the evergreen documents above.

- **[`evidence/`](evidence/)**: Measured JSON verification reports for current and past releases (including [`htmr-v3.0-release-verification.json`](evidence/htmr-v3.0-release-verification.json)).
- **[`archive/`](archive/)**: Historical release notes ([`release-history-v2.0-to-v3.0.md`](archive/release-history-v2.0-to-v3.0.md)), completed engineering plans, migration logs, and historical optimization studies.
- **[`design/`](design/)** & **[`native_full_evidence/`](native_full_evidence/)**: Frozen parity datasets, SHA-256 manifests, and historical kernel-level verification artifacts referenced by regression fixtures.
