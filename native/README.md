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
  the full-frame entrypoint's direct-write/link behavior; batch results and
  internal caches use the original staged atomic publication. Less common input/error cases remain in the compatibility work.
- Native SMPL-X asset loading, CPU/CUDA body forward pass, template/robot mesh
  binding, source contacts, source feature preparation and motion selection.
  Full 3945-frame body vertices/joints and 21 source-cache fields match.
- Native sequential forward/reverse retargeting, QP assembly, Rust Clarabel,
  MuJoCo integration, DP merge and SuperLU LQR. All 7890 directional frame states
  and costs match, followed by all 12 final G1 result fields.
- PiPlus prepared local-region integration: all 5771 soccer frame states/costs,
  audit fields and 12 final fields match. The separate dance case preserves the
  original failure at zero-based frame 2080 (`PrimalInfeasible`) and all preceding
  states. Native SMPL-X mapping capture and PiPlus region preparation now match
  all 29 arrays and both reports in a chained 4096-slot run; each stage also
  executes in an ELF-only filesystem without Python. SOMA capture remains pending.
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
- Native pipeline orchestration includes default merging/path ownership, cold
  build/train/retarget, explicit force flags and cache compatibility/reuse. A
  256-point, three-epoch, 12-frame cold pipeline matches dataset, checkpoints,
  slots and result, including a run with no Python or prepared slots available.
- `retarget-batch` preserves the uncached streaming arithmetic separately from
  source-cache arithmetic: ground subtraction/scaling order, float64 normal
  transport before float32 output, and forward/reverse chunk membership. The
  full 3945-frame uncached oracle matches all 7890 float64 directional states and
  costs, plus all 12 output fields. Cached and uncached baseline paths must not
  be silently interchanged: the original itself can produce different last bits.
- Native batch discovery, template deduplication, inventory reuse, configuration
  generation, CPU workers, GPU feeders, bounded cache admission, journals,
  summaries and cache cleanup are implemented for the tested SMPL-X paths.
  Mixed 12/7/9/5-frame fixtures pass for direct 2-worker, NPZ 1-worker and NPY
  persistent 2/4-worker modes. A failed source task does not stop later tasks.
  These are functional fixtures, not full-trajectory batch speed measurements.
- Stage profiling preserves original stage names, call counts and statuses in
  five tested cache/stream/error paths. Timings remain measured values; nested
  stages overlap. Set `UMR_BATCH_PROFILE=1` to emit structured reports.
- ELF-only filesystem checks now cover the cold build/train/retarget pipeline
  and a GPU feeder with four persistent CPU workers, alongside the earlier
  isolated stages. Outputs/checkpoints match. Rendering, other input/model
  branches and packaged clean deployment remain unfinished.

- BONES-SEED MHR mid/low/XLO body and source wrappers now run natively:
  raw vendor TorchScript, USD rig, tetra/Laplacian shape transfer, native Warp
  skeleton fitting, procedural twist transforms and dense skinning. CPU
  37-frame source fixtures and all 12 G1 retarget fields match. Cold
  correspondence construction matches 31 fields. An isolated raw retarget
  run, including cold native Warp compilation, matches without Python visible.
  These are scoped functional checks, not full-workflow or speed acceptance.
  Original CUDA atomic reductions and sparse regression self-vary; GPU
  shared-fit/deterministic diagnostics are not accepted production equivalence.

Evidence JSON is in [`docs/native_full_evidence`](../docs/native_full_evidence).
The plan records test scope, review corrections and the unexplained transient
exterior-filter mismatch observed during integration. No new speedup is claimed.

## Native entrypoints

```sh
umr-native capture-regions --root ROOT --config CONFIG --slots SLOTS --out CAPTURE
umr-native prepare-regions --root ROOT --mapping CAPTURE/mapping.npz --mapping-report CAPTURE/mapping.json --slots SLOTS --out PREPARED
umr-native inspect-config --root ROOT CONFIG
umr-native build-correspondence --root ROOT --config CONFIG --out DATASET.npz
umr-native train-correspondence --data DATASET.npz --out-dir TRAIN_DIR --device cuda
umr-native prepare-source-cache --root ROOT --config CONFIG --source-feature-cache CACHE
umr-native retarget --root ROOT --config CONFIG --out RESULT.npz
umr-native retarget-batch --root ROOT --config CONFIG --stream-chunk-frames 300
umr-native pipeline --root ROOT --config CONFIG --stage all --skip-view
umr-native batch --root ROOT --config CONFIG --batch-config BATCH_CONFIG
umr-native inspect-pipeline --root ROOT --config CONFIG
umr-native inspect-batch --root ROOT --config CONFIG --batch-config BATCH_CONFIG
```

The trainer accepts the original training CLI options. Retarget supports the
migrated original retarget options and optional `--source-feature-cache`.
PiPlus prepared-region runs additionally use `--local-region-prepared` and
`--local-region-audit-dir`; `--trajectory-trace` records differential diagnostics.
The pipeline and batch commands consume existing JSON configurations. Native
`view` supports recording, passive/GLFW windows, Viser single/all scenes and result
folders. See `../docs/native_viser_migration.md` for tested behavior and boundaries.
Worker subprocesses are the same native executable, never Python. The cold
training fixture uses `--skip-view` so that it can finish unattended.

## Building and native dependencies

CMake >=3.22, C++20, Rust, Boost, libyaml, minizip/zlib, libxml2 and OpenSSL are
required, plus the pinned native numerical libraries for the enabled stages.
See `CMakeLists.txt`, `dependencies.json`, and the plan for options and ABI gates.
`UMR_EMBREE_LIBRARY` selects native Embree 4.4.0; vendored headers match the
verified official Linux release ABI. Full training deployment must include
cuDNN component libraries loaded by `dlopen`, not just libraries listed by ldd.
`UMR_SPATIALINDEX_LIBRARY` selects native libspatialindex 2.1.0 for region
preparation; its C API preserves original RTree bulk-load and intersection order.
No Python interpreter is required for native compilation or execution.

The `.py` files under `scripts/benchmarks/native_workflow` are offline tests and
schema-generation tools. They execute the original implementation for comparison;
they are not runtime adapters, callbacks or prerequisite user-data converters.
The original Python workflow is retained as the reference during migration.

## Remaining acceptance work

Remaining source/model branches, default GPU SOMA repeatability, complete CLI/error
compatibility, PiPlus identity-SOMA capture/configuration and full preparation error envelope, remaining batch branches and failure/cancellation
coverage, rendering, clean deployment of
all branches and the final full-trajectory timing matrix remain in scope.
Complete workflow groups accepted: **0/10**. A passing default path does not
accept an unimplemented branch. Keep initialization/JIT separate, warm each
algorithm and exclude rendering when the final performance comparison is run.

## Fixed SOMA and shared SMPL-X checkpoint

Native BVH/USD parsing, fixed SOMA bind/T-pose reconstruction, float64 FK and
float32 skinning now feed the native source, dataset, training, retarget and batch
paths. Both nearest-joint and optional SMPL-X wrap surface labels are implemented.
Official wrap asset vertex/face ordering, labels and projection errors match the
reference. The 37-frame perturbed SOMA fixture matches all 12 final fields; this
is functional coverage, not a production motion benchmark.

SOMA direct 2-worker, NPZ 1-worker and NPY persistent 4-worker fixtures match
results and semantic summaries, including cache cleanup and warm reuse. An
ELF/assets-only cold SOMA build/train/retarget run has no Python executable or
modules available; all six generated artifacts match the reference (one-frame
source, 256-point dataset, three training epochs).

Shared SMPL-X beta transfer now reads/builds/reuses surface bindings natively.
Cold/warm transfer matches 4096 points and five cache fields; the full 3945-frame
trajectory matches all 12 result fields. Tests also cover mismatched-name scalar
cache IDs and NumPy's automatic `.npz` output suffix behavior.

The fixed-SOMA checkpoint above predates the MHR implementation. Native MHR
identity, procedural transforms and cold Warp compilation now pass the scoped
CPU fixtures recorded in `docs/native_full_evidence/soma_mhr_native.json`.
Default GPU end-to-end equality remains gated by measured reference self-variance.

## Native SOMA dependencies

Supply official `SOMA_neutral.npz`, `SOMA_template_rig.usda`, procedural JSON and
MHR model/OBJ assets. Vendor `.pt` files load directly in C++; there is no
prerequisite model conversion. `UMR_SOMA_ASSETS_PATH` and original BoneSeed
shape discovery retain their meaning. The native Warp bundle contains only
`bin/warp.so`, `bin/warp-clang.so` and `native/` headers/resources.
`UMR_WARP_ROOT` selects that bundle, `UMR_WARP_SOURCES` selects
`native/reference/soma_warp`, and `UMR_WARP_CACHE` selects the native artifact
cache. Without overrides, bundle/sources are resolved from `../share/umr`
relative to the executable, and cache from `$HOME/.cache/umr/warp`.
This dependency layout is tested in isolated fixtures; packaging all workflow
libraries/assets is still part of the remaining deployment work.

## Object interaction and HSI input progress

Native object contact/collision loading now feeds full and streaming retargeting.
Three 37-frame interaction fixtures and a complete 3945-frame soft-contact case
match all 12 final fields. This is correctness evidence, not a speed benchmark.
Native Joblib compression/payload decoding, HSI/HiPHI/GRAIL motion reading, object
discovery and standard motion export pass their component fixtures. HSI/HiPHI
entrypoint orchestration and automatic HiPHI/GRAIL assets now pass 37-frame
end-to-end and ELF-only cold-start tests (18 final fields exact). GRAIL supports
raw Joblib plus textual/binary USD using native OpenUSD 26.11 with Python disabled.
The original missing-UV-attribute failure is preserved. See
`docs/native_full_evidence/grail/` for the scoped evidence.

```sh
umr-native hsi-pipeline --root ROOT --config CONFIG --stage all --skip-view
umr-native hiphi-pipeline --root ROOT --config CONFIG --stage all --skip-view
umr-native prepare-hiphi-object --root ROOT --data SEQUENCE --object-id OBJECT
umr-native prepare-grail-objects --root ROOT --data-root DATASET --workers 4
umr-native hiphi-batch --root ROOT --config CONFIG --batch-config BATCH_CONFIG
```

GRAIL asset conversion uses persistent native processes and preserves sequence
locks, geometry-cache locks, manifest recovery and original fail-fast behavior.
Normal 1/2/4-worker fixtures and worker-death/blocked-sibling injection pass.
HiPHI batch integration and its broader failure/CLI envelope remain under test.

Build OpenUSD with `native/deps/build_openusd.sh`, supplying the pinned source,
matching oneTBB headers/library and CMake >=3.27 (tested 3.31.6). Configure UMR
with `-DUMR_USD_ROOT=PREFIX -DUMR_TBB_INCLUDE_DIR=HEADERS`. Runtime needs
`libusd_ms.so`, the native TBB library and USD schema/plugin resources; Python
bindings and schema-generation templates are not runtime dependencies. A normal
Python-enabled usd-core wheel library is **not** a valid substitute.

Standalone asset CLI launchers replace the old Python executable selector with
the native executable. Computational parameters, ordering and caches retain the
original contract; this is an implementation-language change, not an algorithm
change. Remaining formats, rendering, broad malformed-input
compatibility and full deployment/benchmark acceptance are still unfinished.
Evidence: `docs/native_full_evidence/object_hsi/`.

## HSI/HiPHI entrypoint progress

`umr-native hsi-pipeline --root ROOT ...` and `hiphi-pipeline` now execute native
prepare/build/train/retarget orchestration, metadata patching and result reuse.
HiPHI automatically creates missing object collision assets with native mesh
processing and the pinned CoACD C ABI. `UMR_COACD_LIBRARY` selects `lib_coacd.so`;
its default deployment location is `../lib/lib_coacd.so` beside the executable.
No Python wrapper is loaded. Whole entrypoint and cold-object fixtures match 18
final fields for 37 frames, including an ELF-only isolated run.
GRAIL USD asset preparation now has native end-to-end coverage above; interactive
visualization remains unfinished. The complete workflow has not passed final acceptance.


## AdaPT composite workflow checkpoint

`umr-native adapt-pipeline --root ROOT --config CONFIG --stage all --skip-view`
runs synchronized raw NPZ preparation, native composite dataset construction,
CUDA correspondence training, retargeting and the original static correspondence
viewer export. Component commands are `adapt-prepare`,
`build-adapt-correspondence`, and `adapt-viewer`. The runtime invokes no Python.

Full retargeting includes racket classification, rigid tracked positions/normals,
normal-target transport and robot-slot contact mapping. Self-contact enumeration
uses the configured segment count, including racket part 20. The original fixed
racket costs and rejection of explicit racket cost overrides are retained. The original **batch entrypoint rejects the
AdaPT module**; this rejection remains explicit. To use the supported original
full entrypoint, both paired configs set `stream_chunk_frames: 0`; this is not an
automatic fallback from the original positive default.

Cold 256-point/3-epoch CUDA training and 13-frame G1-racket integration matches
25 artifacts, including model checkpoints, dataset, result and static viewer.
An ELF/assets-only cold run matches those same artifacts. A 3945-frame G1
retarget fixture matches all 12 final fields. These use existing body motion and
synthetic racket tracks for equivalence, not production motion-quality or speed
claims. Viewer binary/analysis arrays match exactly; JSON formatting is not
byte-identical but parsed metadata matches. Interactive rendering, complete
legacy/error envelopes and final distribution/timing acceptance remain open.
Evidence: `docs/native_full_evidence/adapt/`.

## NR raw-source checkpoint (migration continues)

The native `pipeline` and full `retarget` entries now consume an NR root containing
its original FBX and `motion_actor_retarget_205_with_ids/*.bvh`. Native readers
cover binary 7400/7500 and ASCII FBX, Three transform/skin arithmetic, BVH Euler
tracks, bone FK, selected-vertex skinning, uniform correspondence selection,
normal transport and NR correspondence mesh welding/sampling. No Python or Node
is invoked by these paths. Python/Node scripts under `scripts/benchmarks` are
strictly offline reference comparisons, not deployment prerequisites.

On the pinned Linux host, the existing 5509-frame NR/G1 trajectory matches all
12 final fields exactly. Cold 128-point/3-epoch CUDA training plus 13-frame
retarget matches six artifacts, including full checkpoints. The same cold run
passes in an ELF/assets-only filesystem with no Python or Node available.
Module-specific HSI normal-cost defaults are now applied before user overrides;
12 default/schema/override cases match the original modules.

The dedicated `nr-pipeline` wrapper now covers config merge, stages, force and
reuse behavior: cold and isolated workflows match six artifacts; 17 stage/error
cases pass. Streaming follows the original legacy semantic-label path rather
than substituting uniform full-source behavior. Its missing-model failure is
preserved; valid streaming topology coverage remains unfinished. Sparse transfer
reads raw ZIP/CSR/CSC/COO with 21 differential cases.

This does **not** accept the entire NR workflow. Broader streaming topology,
FBX/error cases and interactive rendering still require migration/verification. Whole-workflow acceptance and final speed
comparison remain open. Evidence: `docs/native_full_evidence/nr/`.


## Raw SMPL-family model checkpoint

Native correspondence construction now reads original SMPL PKL (including bare
Chumpy array state and CSC regressors), SMPLH NPZ and SMPL-X PKL. Model tests
match 12 CPU and 12 CUDA cases exactly. Eleven dataset cases match all 31 fields;
one preserves the original SMPLH 16-versus-10-beta failure without publishing a
result. Each model also passes cold construction in an ELF/assets-only root.

The SMPL diagnostic oracle has separate Chumpy/six compatibility dependencies;
the frozen baseline environment itself still lacks Chumpy. No such dependency
is required by native execution. This is model/dataset evidence, not complete
workflow or performance acceptance. See `docs/native_full_evidence/smpl_family/`.

## Relocatable native runtime bundle

See [packaging/README.md](packaging/README.md). The bundle includes the native
dependency closure, FFmpeg, Viser frontend, Warp compiler resources and OpenUSD
plugins. Models, robot assets and inputs remain external. On the pinned 4060,
relocation to `/opt/umr` inside an isolated filesystem passes cold CUDA training
and retargeting, all 12 fields of the full 3945-frame G1 result, browser capture,
and EGL video export without Python or venv files available. Broader deployment
coverage and the final timed matrix remain pending; this is not full acceptance.
