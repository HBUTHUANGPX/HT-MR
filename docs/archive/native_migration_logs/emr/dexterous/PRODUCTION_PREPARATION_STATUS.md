# Native hand production preparation — 2026-12-04

This extends the prepared solver/raw hand path; it is **not complete hand acceptance**. Original pinned source: `67ad41c3997b810b0a6b779155f7d9dd57928074`. Only `native/emr/dexterous` was edited. All builds/tests in this task use `build/ubuntu-dexterous`; neither main-owned build directory was written. No commit or push.

## Implemented boundary

`derive_hand_production_geometry(HandRobotSpec)` consumes original robot JSON, raw URDF and STL/triangular OBJ meshes. It derives pad frames, NumPy-PCG64 area samples, voxel representatives, winding-number mesh unions, geometric/tactile palmar masks, piecewise-linear centerlines, apex/belly, PCA capsules, shape operators, full collision surfaces/normals, Qhull palm planes/coarse subset and palm tests. Shape-neighbour selection uses the pinned NumPy x86-simd-sort AVX-512 implementation when configured and supported, with the existing portable NumPy quicksort on other builds. The portable path is **not** interchangeable with this oracle's SIMD path for equal-distance neighbours: the curved kernel fixture detects eight changed values (max 0.00826015). The profile-specific path restores the unchanged tolerance gate. Full byte parity still remains a strict failing gate.

`prepare_human_hand(HumanMotion, HumanHandSurface, HumanHandKeypointMap, side)` consumes native body FK and a raw hand surface in the same world frame. It computes normals if absent, palm frames, bone/region axes, source palmar directions, fixed frame-zero apex and normal neighbourhoods. It rejects missing fingertip data. It does not extrapolate the SMPL-X 55-joint skeleton into missing tips/normals.

`extract_hand_anchors` implements App. A: per-region weighted chart centroids/normals, active-run interpolation, symmetric segment smoothing, exact triangle snap and normalized push directions. Raw patch weights remain raw; physical force balancing and activity cleanup are explicit boundaries.

`prepare_hand_clip` implements force/equal-weight region merging, source fractions and centerline interpolation, `rho/alpha/psi`, style targets/weights, literal/decomposed MCP branches, abduction signs, configured affine thumb map, clipped-joint FK before translation Eq. 9, continuous source rotation chart, and the free/prior/follow schedules. It exposes thumb training-domain flags.

`map_hand_motion` derives robot geometry, prepares the human/anchors/targets and calls real `dexterous_solve_hand_frame` across frames with native carry/rescue/QP. It accepts **no geometry/selection/solve callbacks**, and reads no frozen geometry or target tables. Raw object planes can be supplied through the existing `DexterousHandFrame` API. Empty object input explicitly means no-object mode.

`htmr-emr-hand-map robot.json assets thumb.json motion.npz surface.npz mapping.json output.txt` uses the shared native motion loader. SOMA dispatch is available in this build; SMPL-X parameter dispatch requires the main native ATen body-model options enabled in an independent build. This task tested both the seven-frame `HumanMotion` C++ input path and a three-frame synthetic prepared-SOMA NPZ CLI path. Neither is real SMPL-X surface extraction or an actual recording.

Surface NPZ schema: required `vertices[T,V,3]`, `faces[F,3]`, `vertex_region[V]`, `vertex_weights[T,V]`; optional `vertex_normals[T,V,3]`, `vertex_palmar[V]`, cleaned `active[T,18]`. Mapping JSON has `keypoint_joints[21]` (empty name means surface vertex), `keypoint_vertices[21]`, explicit `object_mode:"none"`, optional odd `anchor_window` and `max_iterations`. Mapping order is wrist, then thumb/index/middle/ring/pinky, four joints including each TIP. The CLI presently rejects object modes other than `none` instead of silently omitting collision objects. Output is a raw pose stream with iterations, merit, violation, rescue and thumb-domain diagnostics.

## Verification commands

```sh
# Native Qhull dependency in external /tmp only:
mkdir -p /tmp/htmr-dexterous-deps
cd /tmp/htmr-dexterous-deps
apt-get download libqhull-dev libqhull-r8.0
for deb in *.deb; do dpkg-deb -x "$deb" root; done
mkdir -p /tmp/htmr-dexterous-deps/sort
curl -fsSL https://codeload.github.com/intel/x86-simd-sort/tar.gz/fa944efbea1a33426b3f8a9a21e23794ab8aa300 -o /tmp/htmr-dexterous-deps/sort.tar.gz
tar -xzf /tmp/htmr-dexterous-deps/sort.tar.gz -C /tmp/htmr-dexterous-deps/sort --strip-components=1

cd /home/ubuntu/HPX_LOCO_2/HT-MR
cmake -S . -B build/ubuntu-dexterous \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr \
  -DHTMR_ENABLE_EMR=ON -DHTMR_ENABLE_EMR_HOI=OFF \
  -DHTMR_DEXTEROUS_QHULL_ROOT=/tmp/htmr-dexterous-deps/root/usr \
  -DHTMR_DEXTEROUS_SIMD_SORT_ROOT=/tmp/htmr-dexterous-deps/sort \
  -DHTMR_EMR_QP_EIGEN334_ROOT=/home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/alma/usr/include/eigen3 \
  -DHTMR_DEXTEROUS_ASSETS=/tmp/htmr-hand-assets \
  -DHTMR_DEXTEROUS_ROBOT_CONFIG=/home/ubuntu/HPX_LOCO_2/htmr-reference-emr/extreme_motion_retargeting/configs/robots/sharpa_wave.json
cmake --build build/ubuntu-dexterous --target \
  htmr-emr-hand-map htmr-test-emr-hand-production-geometry \
  htmr-test-emr-hand-geometry-reference htmr-test-emr-hand-production-robot \
  htmr-test-emr-hand-production-reference htmr-test-emr-hand-human-preparation \
  htmr-test-emr-hand-human-reference htmr-test-emr-clusters htmr-test-emr-bounds \
  htmr-test-emr-dexterous-converge htmr-test-emr-dexterous-schedule \
  htmr-test-emr-dexterous-cost-rows htmr-test-emr-dexterous-cost-geometry \
  htmr-test-emr-dexterous-cost-reference htmr-test-emr-dexterous-prepared-solver \
  htmr-test-emr-dexterous-prepared-reference htmr-test-emr-dexterous-hand-model \
  htmr-test-emr-dexterous-hand-sequence htmr-test-emr-dexterous-hand-reference \
  htmr-test-emr-qp-hand-profile htmr-emr-qp-replay -j2
ctest --test-dir build/ubuntu-dexterous \
  -R 'emr.dexterous_|emr.qp_hand_full_ffi_reference|emr.qp_identical_hand_jax_reference|repository.no_python' \
  --output-on-failure
```

Oracle generation commands (external Python only):

```sh
EMR_JAX_CACHE=0 /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /tmp/htmr-production-kernel-oracle.py
EMR_ASSETS_DIR=/tmp/htmr-hand-assets EMR_CACHE_DIR=/tmp/htmr-hand-cache EMR_JAX_CACHE=0 \
  /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /tmp/htmr-human-preparation-oracle.py
```

Provenance and hashes are in `fixtures/README.md`. Production geometry/whole preparation tests are registered when the explicit original asset/config paths are configured. The three new byte-exact gates are ordinary failing tests: no `WILL_FAIL`, threshold relaxation or signed-zero normalization.

## QP backend handoff

Existing identical-input case (files checked present this turn):

- `/tmp/htmr-hand-original-qp.txt`: original JIT Q,c,G,h,upper,lower, serialized with `.17g`.
- `/tmp/htmr-hand-first-original.npz`: original rows/QP/result/warm arrays.
- `/tmp/htmr-hand-identical-qp.cpp`: replaces all native QP arrays with those exact original arrays before calling the shared `solve_qp(...).tight`.
- `/tmp/htmr-hand-identical-qp.txt`: corresponding native output.
- `/tmp/htmr-hand-first-oracle.py`: external source generator.

Previously measured maximum errors on identical QP inputs: v/warmx `1.1363512908424411e-09`, warmz `1.1920928955078125e-07`. These are historical diagnostic measurements, not a new test of the main agent's current backend. The diagnostic uses `/tmp/htmr-real-hand/{geometry,frames}.txt` and `/tmp/htmr-hand-assets/robots/sharpa_wave/right_sharpa_wave.urdf`. Thread delivery was attempted under user authorization, but the destination thread was unavailable on this host; the concrete case is recorded here for the main agent. Public QP and diffik assembly were not modified.

**Resolved backend in the latest rebuild:** enabled the isolated Eigen 3.3.4
profile documented in `docs/design/ubuntu-qp-backend.md`. Both actual-hand shared
QP gates now pass in this independent build, including **1,294/1,294 doubles
bit-exact** for full FFI state. The remaining four-frame trajectory difference
is not evidence of an identical-input backend failure. Its native rows/geometry,
assembly and subsequent controller evaluations still require numerical parity.

## Remaining boundaries and next steps

1. Native SMPL-X/SOMA **surface** generation and hand extraction/labels/tip vertex bindings. The provided HumanMotion has joints/rotations, not the original raw human hand mesh. Current API consumes raw surface data and does all subsequent hand-derived preparation internally. A skeleton alone cannot reproduce the source mesh-dependent apex/normal/contact semantics.
2. Real motion/contact/mesh dataset adapters (MANO/GRAB/ARCTIC/OakInk2), activity cleanup and physical force balancing. Configured thumb JSON is supported; default synthetic-map fitting and optional per-frame thumb least squares are not implemented.
3. Raw object mesh/convex-parts and source pseudo-object construction; object-frame transforms/part schedules. Existing prepared-plane API remains, CLI explicitly exposes only no-object mode.
4. Source SG/object-frame smoothing, polish/window solves and coupled two-hand rounds; native raw output currently precedes all those stages.
5. Strict arithmetic/ordering parity. New geometry and preparation exact gates, old rows and original 4-frame SHARPA raw gate stay red where differences remain. Native mesh loader currently supports STL and triangular OBJ; URDF primitive tessellation, nontriangular OBJ triangulation, mimic joints and other robot/dataset branches are not validated and unsupported inputs fail explicitly. No cache is read: derivation is currently recomputed on each entry call.

## Changed files in this continuation

- Production: `production_geometry.hpp`, `geometry_kernels.cpp`, `geometry_sort_avx512.cpp`, `production_geometry.cpp`.
- Human/contact/initializer: `human_preparation.hpp`, `human_preparation.cpp`, `anchor_preparation.cpp`.
- Raw native entry: `hand_mapping.hpp`, `hand_mapping.cpp`, `hand_mapping_cli.cpp`.
- Tests: `test_production_geometry.cpp`, `test_geometry_reference.cpp`, `test_production_robot.cpp`, `test_production_geometry_reference.cpp`, `test_human_preparation.cpp`, `test_human_preparation_reference.cpp`.
- Fixtures: `fixtures/production_kernels_67ad41c.txt`, `fixtures/production_extra_67ad41c.txt`, `fixtures/human_preparation_67ad41c.txt`, `fixtures/sharpa_thumb_map.json`, `fixtures/soma_cli/motion.npz`, `fixtures/soma_cli/surface.npz`, `fixtures/soma_cli/mapping.json`.
- Build/docs: `CMakeLists.txt`, `fixtures/README.md`, `PRODUCTION_PREPARATION_PLAN.md`, `PRODUCTION_PREPARATION_STATUS.md`, `CONTROLLER_STATUS.md`.

Review: self-review against the requesting-code-review checklist (no subagent review tool available). Source inspection caught and corrected the original all-valid solver mask, BFS link ordering, quaternion small-angle branch and covariance recentering. Remaining strict differences are reported rather than silently changed. No all-hand acceptance claim.

## Latest verified results with original Eigen profile

All listed targets built successfully. Final selected CTest is **23/28 passed**:
**20/25 dexterous**, both shared actual-hand QP gates, and repository.no_python.
No failed test was disabled or marked WILL_FAIL. Existing tolerance tests and
strict tests are separate; the five remaining failures are exactly:

| Strict gate | Differing / compared doubles | Maximum absolute error |
|---|---:|---:|
| analytic rows | 3029 / 11560 | 2.27374e-12 |
| four-frame SHARPA poses | 108 / 112 | 3.97505e-7 |
| production kernels | 258 / 372 | 1.17595e-12 |
| full SHARPA production geometry | 206293 / 612678 | 3.1286617740988731e-10 (shape operators) |
| HumanHand/anchors/initializer/targets | 63 / 4326 | 3.3306690738754696e-16 |

Four-frame metrics additionally differ in 12/24 doubles, max 0.0550778. Sample
selection is 204/204 exact and active state 68/68 exact. Encoded iteration counts
remain 6008, 1006, 4004, 3008. This is control-flow evidence, not numerical acceptance.

Seven frames generated entirely through `map_hand_motion` from the raw synthetic
surface and native HumanMotion are finite, all observed violation=0. The three-frame
NPZ CLI also completes with all violation=0, encoded iterations 5008, 2007, 4.
Its raw input is loaded and production geometry is computed inside native code. Source
fixtures are used as test inputs only; no frozen target/robot table is loaded.
Neither episode has an original full-pipeline pose-parity assertion.

The negative parameter test first failed on an invalid capsule percentile (before
mesh loading), then passed after adding explicit entry validation. Source formula,
finite-difference, zero-force anchor merge, missing-tip, left/right-side, no-measured
activity-run, geometry and unchanged tolerance checks pass. Kernel argsort's
portable/SIMD distinction is documented above; no stable-sort approximation remains.

Commands/evidence:

- `/tmp/htmr-hand-eigen334-configure.log`, `/tmp/htmr-hand-eigen334-build.log`:
  successful isolated configure and target rebuild with the profile.
- `/tmp/htmr-hand-qp-replay-build.log`: additional successful replay build. The first
  selected CTest run lacked this executable and failed at launch; that was corrected
  before the final selected run, not relabeled as a numerical failure.
- `/tmp/htmr-hand-eigen334-final-ctest.log`: final 23/28 selected result.
- `/tmp/htmr-hand-eigen334-flow.log`: full FFI bit check and seven raw frame diagnostics.
- `/tmp/htmr-production-validation-red.log`: expected failing parameter test before fix.
- `/tmp/htmr-hand-cli-input.py`, `/tmp/htmr-hand-cli-input/run.log`,
  `/tmp/htmr-hand-cli-input/output.txt`: external generator and native CLI execution.
  Generation command: `EMR_JAX_CACHE=0 /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /tmp/htmr-hand-cli-input.py`.
  CTest `emr.dexterous_soma_raw_cli` repeats the same executable with frozen raw NPZ
  inputs in `fixtures/soma_cli` and output in the independent build directory.
- `ldd build/ubuntu-dexterous/native/emr/dexterous/htmr-emr-hand-map` has no Python/JAX
  dependency. `git diff --check -- native/emr/dexterous` passes.
- Earlier repository.no_python failure from concurrent out-of-scope evidence scripts
  is superseded by the final **pass**; this task did not edit those files.

Shared dependency source SHA256 at this verification snapshot (not modified here):
`robot.cpp` = `eb9b33394601d5a8c0fb4d5bb7df74cd896643903a02829331a59ce2ee120ef5`,
`solver/qp.cpp` = `02ebd75952e7fb02dabb8684502c89738ac8190e80d024bff6aca4e452c1afed`,
`profile_eigen334.cpp` = `4cc763ef7151686defe7dce2062db8402266dedbb74021a68da9b5ed74422530`.
The robot object is newer than the source and includes the shared Linux joint-offset
changes. No baseline/body build directory was used.

## Minimal next integration contract

The production/controller gap no longer requires externally prepared robot tables
or targets. The smallest remaining upstream contract is **raw human surface data**:
frame-aligned `HumanMotion`, `HumanHandSurface` (world-space vertices, faces,
18-region labels), an exact 21-point joint/vertex binding and per-vertex contact
weights. A native body/dataset adapter must supply these from the original body
model/labels, without inventing missing SMPL-X fingertips or skin geometry. Raw
object preparation can then supply actual per-frame planes through the existing
object input, followed by source force balancing/activity cleanup. After that,
port SG/object-frame filtering, polish and two-hand rounds, and validate an actual
recording against the pinned complete source trajectory. The current surface
companion is explicit and remains required until that upstream adapter exists.
