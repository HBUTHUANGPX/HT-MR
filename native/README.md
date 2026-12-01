# Native UMR workflow migration — in progress

`umr-native` is a C++20 executable. It owns the migrated stages directly; Rust
Clarabel is called through a C ABI. It does not launch or embed Python.
The governing contract is
[`2026-12-01-full-native-workflow.md`](../docs/superpowers/plans/2026-12-01-full-native-workflow.md).
The complete existing workflow remains the target. This checkpoint is **not**
a complete production replacement.

## Implemented paths and measured equivalence

Validation uses the pinned Ubuntu / RTX 4060 host and the unchanged original
Python implementation as an **offline oracle**. Exact below means matching
array dtype, shape and bytes, and matching semantic metadata/checkpoint state.
It does not mean identical ZIP timestamps or pickle encoding bytes.

- Ordered JSON/YAML config, inheritance, argument conversion, native NPY/NPZ,
  chunk caches and the tested legacy pickle schemas. Result writes preserve
  the original direct-write/link behavior; internal caches retain staged atomic
  publication. Less common input/error cases remain in the compatibility work.
- Native SMPL-X asset loading, CPU/CUDA body forward pass, template/robot mesh
  binding, source contacts, source feature preparation and motion selection.
  Full 3945-frame body vertices/joints and 21 source-cache fields match.
- Native sequential forward/reverse retargeting, QP assembly, Rust Clarabel,
  MuJoCo integration, DP merge and SuperLU LQR. All 7890 directional frame states
  and costs match, followed by all 12 final G1 result fields.
- PiPlus prepared local-region integration: all 5771 soccer frame states/costs,
  audit fields and 12 final fields match. The separate dance case preserves the
  original failure at zero-based frame 2080 (`PrimalInfeasible`) and all preceding
  states. Preparing the local regions themselves still needs migration.
- Native correspondence trainer: normalization, sorting, Euclidean/geodesic
  neighbors, NumPy/Python RNG-compatible augmentation, Torch epoch ordering,
  model/loss/backprop, AdamW, scheduling, periodic/final checkpoints and 24 slots
  fields. CPU/CUDA differential cases include single/multiple samples and dynamic
  surface resampling. The real 4096-point dataset, 1024/512 network and 500 CUDA
  epochs match checkpoints and exports exactly. These explicit test settings
  are a correctness fixture, not a production-default or speed claim.
- Native SMPL-X/robot cold dataset builder: G1 and PiPlus at 4096 points match
  all 31 fields, including full meshes and sampled face IDs. Surface sampling
  preserves weighted sampling/FPS and uses the pinned native Embree 4.4.0 for
  exterior filtering. Other human model/source branches remain unfinished.
- ELF-only filesystem checks ran G1 source/retarget, GPU training and cold G1
  dataset construction without an available Python interpreter, module or
  extension. The tested output fields match their original references. This
  deployment check has not yet covered every workflow branch.

Evidence JSON is in [`docs/native_full_evidence`](../docs/native_full_evidence).
The plan records test scope, review corrections and the unexplained transient
exterior-filter mismatch observed during integration. No new speedup is claimed.

## Native entrypoints

```sh
umr-native inspect-config --root ROOT CONFIG
umr-native build-correspondence --root ROOT --config CONFIG --out DATASET.npz
umr-native train-correspondence --data DATASET.npz --out-dir TRAIN_DIR --device cuda
umr-native prepare-source-cache --root ROOT --config CONFIG --source-feature-cache CACHE
umr-native retarget --root ROOT --config CONFIG --out RESULT.npz
```

The trainer accepts the original training CLI options. Retarget supports the
migrated original retarget options and optional `--source-feature-cache`.
PiPlus prepared-region runs additionally use `--local-region-prepared` and
`--local-region-audit-dir`; `--trajectory-trace` records differential diagnostics.
Cold building and training are native stages; automatic cold orchestration and
cache compatibility/reuse are still being migrated.

## Building and native dependencies

CMake >=3.22, C++20, Rust, Boost, libyaml, minizip/zlib, libxml2 and OpenSSL are
required, plus the pinned native numerical libraries for the enabled stages.
See `CMakeLists.txt`, `dependencies.json`, and the plan for options and ABI gates.
`UMR_EMBREE_LIBRARY` selects native Embree 4.4.0; vendored headers match the
verified official Linux release ABI. Full training deployment must include
cuDNN component libraries loaded by `dlopen`, not just libraries listed by ldd.
No Python interpreter is required for native compilation or execution.

The `.py` files under `scripts/benchmarks/native_workflow` are offline tests and
schema-generation tools. They execute the original implementation for comparison;
they are not runtime adapters, callbacks or prerequisite user-data converters.
The original Python workflow is retained as the reference during migration.

## Remaining acceptance work

All original source/model formats, shared-beta transfer, complete CLI/error
compatibility, PiPlus preparation, automatic stage orchestration/reuse, batch
workers/admission/retry/resume/storage lifecycle, rendering, clean deployment of
all branches and the final full-trajectory timing matrix remain in scope.
Complete workflow groups accepted: **0/10**. A passing default path does not
accept an unimplemented branch. Keep initialization/JIT separate, warm each
algorithm and exclude rendering when the final performance comparison is run.
