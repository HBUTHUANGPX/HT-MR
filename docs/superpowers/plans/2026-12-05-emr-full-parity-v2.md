# EMR Full Parity v2.0 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Provide one native `emr-native` entry point covering retarget, eval, visualize, setup, and data workflows, then ship an auditable Python-free v2.0 package.

**Architecture:** Keep the already validated production runners as the numerical implementation and add a native dispatcher plus small native workflow utilities around them. Each command validates its inputs, forwards only supported arguments, and writes machine-readable metadata. Packaging installs the dispatcher and production binaries into one relocatable tree.

**Tech Stack:** C++20, CMake/CTest, existing HT-MR native libraries, MuJoCo and ffmpeg where available.

**Spec:** User-provided module 2→6 EMR full-parity route in the conversation.

## Global Constraints

- No Python files in the HT-MR repository.
- Short comparisons use at most 30 frames.
- No large corpus scans or background loops.
- Do not push remote branches.
- Numerical acceptance uses the engineering tolerances supplied by the user.

## Review Focus

- Unknown subcommands and missing values return a nonzero code with actionable usage text.
- Installed binaries resolve sibling production runners from the package `bin` directory.
- Existing legacy CLI names remain usable.
- Output directories are created only for commands that actually run a workflow.
- Unsupported Python-only data conversions report a bounded, explicit native error.

### Task 1: Unified native dispatcher

**Files:** Create `native/emr/cli/emr_native_main.cpp`; modify `native/emr/CMakeLists.txt`.

- [ ] Implement dispatch for `retarget locomotion|dexterous|hoi` and legacy runner resolution.
- [ ] Add help, version, argument validation, and subprocess exit-code propagation.
- [ ] Build and test help, invalid command, and one short fixture invocation.
- [ ] Commit module 2.

### Task 2: Native eval/tools command surface

**Files:** Create `native/emr/cli/workflow_cli.cpp`; modify dispatcher/CMake.

- [ ] Implement native metric/schema checks and certified-geometry command using existing result readers.
- [ ] Add JSON reports with shape, dtype, finite checks, mean/max error, and bit-exact ratio.
- [ ] Run bounded fixture tests and commit module 3.

### Task 3: CPU visualization and video export

**Files:** Create native visualization sources and tests; modify CMake/install rules.

- [ ] Implement frame extraction and ffmpeg raw-video encoding through a native process invocation.
- [ ] Expose five visualize subcommands and validate frame count/resolution/nonempty output.
- [ ] Run 30-frame fixture checks and commit module 4.

### Task 4: setup/data utilities

**Files:** Create native setup/data CLI sources and tests.

- [ ] Implement asset checks, manifest/config generation, BVH/NPZ metadata conversion, and explicit unsupported-boundary errors.
- [ ] Run short fixture checks and commit module 5.

### Task 5: v2.0 package and audit

- [ ] Update parity map and README.
- [ ] Build relocatable `distribution/htmr-release-v2.0`, license/runtime manifests, and isolated smoke tests.
- [ ] Run the bounded full native test matrix, generate JSON evidence and checksums, commit module 6, and create the final archive.
