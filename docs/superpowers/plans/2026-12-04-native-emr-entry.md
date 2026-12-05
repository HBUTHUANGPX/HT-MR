# Native EMR Locomotion Entry Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Expose the existing native locomotion solver through the original input/options, output metadata, batching and sanity-check contracts.

**Architecture:** A small runner owns resolved robot/config assets; a batch layer prepares clips and executes the existing engine; a CLI handles paths and output files. Numerical kernels remain shared with the differential replay, and strict trajectory failures remain visible.

**Tech Stack:** C++20, Eigen, existing native NPZ/Value/config/body-model libraries.

**Spec:** `docs/design/current-acceptance.md`, `native/emr/locomotion/REMAINING.md`, and original EMR 67ad41c `scripts/retarget/locomotion.py` / `tasks/locomotion/engine.py` (external checkout `/home/ubuntu/HPX_LOCO_2/htmr-reference-emr`).

## Global Constraints

- No Python production dependency or Python files in the repository.
- Preserve original numeric output, metadata names and semantics; timing values reflect native execution.
- Ubuntu CPU execution; do not claim CUDA or complete EMR acceptance.
- Preserve existing shared changes and frozen failure evidence; no implicit push/merge.

## Review Focus

- Relative input/config/output paths must follow original roots and yield portable metadata (Task 1/3).
- Empty directories or mixed human-model batches must fail before writing misleading results (Task 2/3).
- Short clips, mixed fps, and multiple workers must preserve ordering and per-fps batch indices (Task 2).
- Floor/collision overrides must alter actual constraints and reported metadata together (Task 1/2).
- Duplicate output stems and failed clips must not silently overwrite another result (Task 3).

### Task 1: Resolved runner and metadata

**Files:** Create `native/emr/locomotion/runner.hpp`, `runner.cpp`, `test_runner.cpp`; modify module CMake and pipeline interfaces only as needed.

**Interfaces:** `RunnerOptions` carries config/assets roots, robot, config, sphere set, floor and self-collision overrides. `LocomotionRunner` owns RobotKinematics, normalized configs and resolved geometry, and supplies metadata for a HumanMotion/ClipParams pair.

- [ ] Add failing tests for registry G1 config/URDF resolution, alternate spheres, unknown robot and relative metadata.
- [ ] Implement options resolution using the original robot/config names, asset-root environment variables and installed repository assets; missing required assets fail with their resolved paths.
- [ ] Build native tests and compare produced metadata against original `_result` for a fixed short clip, including all six clip parameters and floor link lists.

### Task 2: Batch execution and sanity

**Files:** Create `native/emr/locomotion/batch.hpp`, `batch.cpp`, `sanity.hpp`, `sanity.cpp`, corresponding tests; reuse runner and existing engine.

**Interfaces:** `retarget_many(const LocomotionRunner&, const std::vector<HumanMotion>&, int workers, int bucket)` returns results in input order. `trajectory_sanity(...)` returns original sanity field names.

- [ ] Test fps grouping/order, positive workers/bucket, empty/mixed-model rejection and actual constraint overrides.
- [ ] Prepare frames once; group by fps in insertion order; execute descending-length groups with original last-frame padding; crop returned q to original lengths. Report actual solve time, compile time zero, and original batch timing fields.
- [ ] Implement original feet/floor/collision and joint-limit sanity semantics; freeze original numerical references outside checkout and retain native fixtures only.
- [ ] Verify serial/multi-worker result identity, metadata/timing schema, and original sanity references. Do not hide preexisting q differences.

### Task 3: User-facing CLI and input adapters

**Files:** Create `native/emr/locomotion/retarget_cli.cpp`, CLI tests; update module CMake and usage documentation.

**Interfaces:** `htmr-emr-retarget` exposes original --robot, --motion, --grab, --grab-root, --grab-fps, --config, --out-dir, --[no-]self-collision, --no-floor, --spheres, --devices, --bucket, --max-frames and --body-models flags. GRAB uses the native dataset adapter under concurrent HOI work, never a Python fallback.

- [ ] Add failing CLI tests for help, missing inputs, directory ordering/exclusion, output names, max-frames, mixed body models and duplicate stems.
- [ ] Implement original path fallback rules and output defaults; run native loaders, batch API, save NPZ and summary.json. Copy a custom config alongside results as original CLI does.
- [ ] Verify actual SMPL-X and prepared SOMA short runs, multi-clip directories and GRAB when adapter/assets exist; unsupported/incomplete branches remain explicitly open until implemented.
- [ ] Run appropriate integrated CTests and no-Python checks, record command/binary/input hashes and update acceptance status without claiming complete trajectories.

## Execution and review

This continues the user's explicitly authorized end-to-end migration; no new approval is required. Main implements the shared runner/CLI while separate agents continue numerical, hand and HOI work. Request an independent review after the entry contracts and tests are complete. Commit/integration decisions follow the complete branch review, not these partial gates.
