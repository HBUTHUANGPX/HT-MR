# HT-MR Implementation Plan

Goal: a Python-free native UMR/EMR repository with reference-equivalent behavior.
Architecture: reusable C++ runtime, UMR Rust Clarabel, separate native EMR/ElastiQP.
Tech stack: C++20, Rust, CMake; original pinned native dependencies.
Spec: ../design/ht-mr.md

## Global constraints
Local execution only; preserve baseline commit and original repository.
Do not change numerical semantics or relax equality to conceal drift.

## Tasks
- [x] Verify baseline and isolate HT-MR; pin external EMR reference.
- [ ] Review paper/source and design; map every algorithm stage to native ownership.
- [ ] Preserve script-resident C++/Rust kernels, remove Python and obsolete entrypoints.
- [ ] Add root build and repository structure checks; organize runtime sources.
- [ ] Make local CPU build usable without replacing numerical dependencies.
- [ ] Pin native ElastiQP; port frax kinematics/IK and EMR locomotion stages.
- [ ] Port dexterous geometry/contact/solve/smoothing and HOI orchestration.
- [ ] Port required data/model preparation, export and batch interfaces.
- [ ] Run stage differential and complete-motion comparisons with external originals.
- [ ] Audit runtime closure, review changes and publish local evidence/report.

## Review focus
Empty clips and block padding; state resets between clips; quaternion conventions;
contact thresholds and ties; failure status and stopping behavior. Each must have
native tests and external reference fixtures before acceptance.

## Initial self review
Scope includes all three EMR tasks, not only G1 locomotion. Existing UMR exactness
reports from Linux do not establish macOS parity. No inferred success from imported
source. Retain string/pickle compatibility C++ code even if its filenames say Python.
