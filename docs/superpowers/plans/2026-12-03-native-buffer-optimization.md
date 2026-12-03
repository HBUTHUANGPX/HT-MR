# Native Exact Optimization Experiments

> **For agentic workers:** Use superpowers:subagent-driven-development. Execute the already approved sequence without additional approval gates.

**Goal:** Attempt allocation, Clarabel and Warp optimizations while preserving the original computation and complete-trajectory results.

**Architecture:** Keep an immutable ecc04e3 baseline binary and original Rust solver library. Compare candidates with identical compilation, thread limits, input, timing boundaries, warmup and alternating trials. Only exact and faster candidates enter the default native path; retain rejected experiments as offline evidence.

**Tech Stack:** C++20, pinned MuJoCo/OpenBLAS, Clarabel 0.11.1 Rust, optional offline Warp FP64 experiment.

**Spec:** `docs/native_deep_breakdown.md`, approved by the user's request to implement the stated sequence.

## Global Constraints

- Preserve objectives, hard constraints, SOC limits, precision, arithmetic order, warm-start order, integration and filters.
- Full G1 dance3945: 12 fields must match original Python golden exactly, without normalization or tolerance relaxation.
- Time warmed pure retarget only; exclude preparation/render/save. No concurrent heavy jobs during measurements.
- No solver tolerance/iteration reductions and no direct Newton IK substitution.
- Diagnostics disabled for performance comparisons. No main merge/PR; work on `codex/native-buffer-optimization`.

## Review Focus

- Pose changes must invalidate all cached values, even while buffers survive.
- Duplicate/unordered IDs and z-before-full-point queries must retain behavior.
- Legacy geometry and normal caches must retain their distinct normalization rules.
- Buffer reuse must retain BLAS dispatch and initialization, including degenerate matrix shapes.
- GPU reduction/FMA changes must be detected, not hidden behind float tolerances.

## Task 1: Native buffer/cache candidate

- [x] Freeze and compile clean baseline; preserve runtime fingerprints.
- [x] Add focused tests proving reset semantics and exact reuse versus fresh caches; record failure before implementation.
- [x] Implement reusable cache storage / matmul output storage in `native/include/umr/kinematics.hpp`, `native/src/kinematics.cpp`, `native/include/umr/numerics.hpp`, `native/src/numerics.cpp`; reuse cache only with explicit invalidation in `native/src/frame.cpp`.
- [x] Preserve original math and iteration order. Validate intermediate kinematics and complete output, including legacy cases.
- [x] Run alternating full-motion baseline/candidate timing, reject regressions or drift; review before retaining.

## Task 2: Clarabel refinement/backsolve attempt

- [x] Inspect pinned implementation for avoidable work and buffers, including measured residual/correction costs.
- [x] Prepare isolated patch/replay only if a concrete semantics-preserving candidate exists; no registry mutation.
- [x] Compare captured QP outputs/status/iterations and full trajectory before accepting; measure with Task 1 accepted result as control.
- [x] Record negative results or already-reused storage explicitly; do not manufacture an optimization.

## Task 3: Warp FP64 isolated experiment

- [x] Implement an offline representative normal-Jacobian kernel, with FP64 and explicit FMA/fast-math settings.
- [x] Validate against pinned native BLAS data; include cold compilation separately and warmed kernel plus transfer/synchronization costs.
- [x] Test one-iteration-sized and independent-batch workloads. Never batch dependent trajectory frames as independent solves.
- [x] Do not integrate into default runtime if exact equality or end-to-end benefit is unproven.

## Delivery

- [x] Run applicable CTest and original parity checks, then independent review.
- [x] Document accepted changes, rejected candidates, exact boundaries, full-motion speed and remaining risks.
- [x] Commit and push isolated branch under existing authorization; no PR/main merge.

## Decisions / Ledger

- 2026-12-03: Fresh branch in the clean existing checkout; no extra linked checkout needed. Agents own disjoint files and root controls all remote builds/timed runs.
- 2026-12-03: Use original production Rust runtime for allocation comparisons, with deep diagnostics compiled OFF for both versions.
- 2026-12-03: Cache candidate accepted: G1 full trajectory 17.316317 s -> 12.862575 s median, all fields exact; PiPlus 5771 frames exact. Reviewer-found final-pose invalidation fixed with remote red/green test. 60 kinematics, 64 frame cases, 15 CTests, five workflow modes pass.
- 2026-12-03: QDLDL copy elision exact in 3964 QPs and full five-pair benchmark; all pairs slightly faster, median reduction 0.20%. Keep isolated due small benefit and upstream-patch maintenance; default solver unchanged.
- 2026-12-03: Warp FP64 operator failed bit-exact gate (max absolute difference 1.11e-16) and both transfer-inclusive workloads slower than CPU. No default integration.
- 2026-12-03: Independent final review found no blockers; checked arithmetic, source fingerprints, default original runtime and all evidence boundaries.
