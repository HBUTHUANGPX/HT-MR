# EMR Full Parity Map

> Baseline: `htmr-reference-emr`; target: `HT-MR`; created 2026-12-05.
> This is an inventory and implementation ledger. “Partial” means native code exists but command-line, file-layout, or schema equivalence is not yet proven.

## Acceptance contract

- Production commands and test drivers run natively without a Python interpreter. Native tests compare fresh results against independently generated, SHA-verified frozen original-reference artifacts; preparing new original scenarios remains an external offline step.
- Preserve the reference command names, flags, environment variables, path derivation, output directory layout, file names, NPZ keys/shapes/dtypes, JSON/Markdown fields, and video outputs.
- Use engineering tolerances: joint angles max/mean `0.001/0.0001 deg`; positions/distances max/mean `0.01/0.001 mm`; rotation geodesic max/mean `0.001/0.0001 deg`; metrics error `1e-4`.
- Every comparison must record finite checks, shape/dtype, mean error, max error, and bit-exact ratio.

## Script-to-native inventory

| Reference script | Native target | Current state |
|---|---|---|
| `scripts/data/dexterous/oakink2_manifest.py` | `native/emr/data/manifest.cpp` | completed: in-process manifest selection; Step 5A isolated deterministic oracle |
| `scripts/data/hoi/humoto_object_parts.py` | `native/emr/data/humoto_object_parts.cpp` | completed: in-process standalone V-HACD 4.1, mesh hash and surface checks; Step 5A evidence |
| `scripts/data/hoi/humoto_to_smplx.py` | `native/emr/data/humoto_to_smplx.cpp + humoto_conversion.cpp` | completed: in-process character reuse, bind checks, atomic NPZ and merged summary; Step 5A evidence |
| `scripts/data/locomotion/100style_to_smplx.py` | `native/emr/data/style.cpp + smplx_fit.cpp` | completed: in-process SMPL-X shape fit, rotation transfer, windows, grounding and summaries; Step 5B evidence |
| `scripts/data/locomotion/100style_to_soma.py` | `native/emr/data/style_soma.cpp + soma_conversion.cpp + soma_model.cpp` | completed: in-process SOMA PCA/scales, motion transfer, windows, grounding and Kimodo BVH export; Step 5C evidence |
| `scripts/data/locomotion/bones_seed_splits.py` | `native/emr/data/splits.cpp` | completed: in-process metadata filtering and CPython integer-seeded shuffle; Step 5A deterministic oracle |
| `scripts/data/locomotion/bones_seed_to_smplx.py` | `native/emr/data/bones.cpp + smplx_fit.cpp` | completed: in-process SOMA77 transfer, float64 L-BFGS marker fit and AMASS outputs; Step 5B evidence |
| `scripts/data/locomotion/bones_seed_to_soma.py` | `native/emr/data/bones_soma.cpp + soma_bvh.cpp` | completed: in-process SOMA77 re-expression, rest/elevated detection, MHR metadata and batch/shard controls; Step 5C evidence |
| `scripts/data/locomotion/bvh_io.py` | `native/emr/data/bvh_io.cpp` | completed: native BVH parse, intrinsic Euler FK and slicing; Step 5A oracle |
| `scripts/data/locomotion/lafan1_to_smplx.py` | `native/emr/data/lafan.cpp` | completed: in-process conversion, ground alignment, aliases and merged summary; Step 5A short fixture evidence |
| `scripts/data/locomotion/lafan1_to_soma.py` | `native/emr/data/lafan_soma.cpp + soma_conversion.cpp + soma_model.cpp` | completed: in-process PCA/shoulder fit, sole constraint, toe lift, grounding and BVH export; Step 5C evidence |
| `scripts/data/locomotion/noisy_inputs.py` | `native/emr/data/noisy.cpp` | completed: in-process CRC32/PCG64 translation noise; Step 5A exact deterministic oracle |
| `scripts/data/locomotion/roots.py` | `native/emr/data/roots.cpp` | completed: native environment roots and relative-only output paths |
| `scripts/eval/compare_dexterous_runs.py` | `native/emr/eval/compare_dexterous.cpp` | completed: in-process aggregation, subsets, target consistency, feasible-box checks and independent Eq. 1/solver objective replay; Step 2A evidence below; active-contact/H2 extensions in Step 2B |
| `scripts/eval/hoi.py` | `native/emr/eval/hoi_{cli,metrics,geometry,reports,io}.cpp` | completed: in-process eight-group evaluation, MuJoCo hull sampling, part SDF/cavity/hand-pocket geometry, floating references, gates, cache, groups/tags and workers implemented; Step 2B evidence below |
| `scripts/eval/locomotion.py` | `native/emr/eval/{robot_model,locomotion,locomotion_cli}.cpp` | completed: in-process MuJoCo evaluation and collision-only geometry, SMPL-X/SOMA source reconstruction, shared result format, all summary/literature metrics and reports; Step 2A evidence below; active-contact/H2 extensions in Step 2B |
| `scripts/retarget/dexterous.py` | `native/emr/dexterous/retarget_cli.cpp` + shared static CLI library | completed: in-process standard/legacy CLI, manifests, multi-method/bimanual outputs, resume and worker claims implemented; short synthetic CLI comparisons in `docs/evidence/batch1b-dexterous-parity.json`; all tested NPZ keys/shapes/dtypes match; runtime/source fingerprint differences are recorded separately |
| `scripts/retarget/hoi.py` | `native/emr/hoi/retarget_cli.cpp` | completed: in-process hand_first/decoupled, clip expansion, environment paths and finite worker batching implemented; short same-argument comparisons in `docs/evidence/batch1a-locomotion-hoi-parity.json` |
| `scripts/retarget/locomotion.py` | `native/emr/locomotion/retarget_cli.cpp` | completed: in-process CLI; short same-argument numeric/schema comparison in `docs/evidence/batch1a-locomotion-hoi-parity.json`; runtime JSON string width differs |
| `scripts/setup/build_hoi_robot.py` | `native/emr/setup/build_hoi.cpp` | completed: in-process body-sphere reuse, stock-hand refit, palm slab grouping and composed collision pairs; Step 4A evidence below |
| `scripts/setup/derive_dex5.py` | `native/emr/setup/derive_dex5.cpp` | completed: in-process Qhull and Manifold derivation; Step 4B evidence and STL topology boundary below |
| `scripts/setup/fetch_assets.py` | `native/emr/setup/fetch_assets.cpp` | completed: native links/checks and pinned git retrieval; offline differential validation, online retrieval not exercised |
| `scripts/setup/fit_collision_capsules.py` | `native/emr/setup/capsules.cpp` | completed: in-process PCA/Nelder–Mead capsule fitting, two-means splits and sampled MuJoCo pair checks; Step 4A evidence below |
| `scripts/setup/fit_collision_spheres.py` | `native/emr/setup/spheres.cpp` | completed: in-process greedy sphere coverage, evaluation/collision geometry, sole supports and named config writes; Step 4A evidence below |
| `scripts/setup/fit_floor_points.py` | `native/emr/setup/floor.cpp` | completed: in-process render-geometry directional support selection; Step 4A evidence below |
| `scripts/setup/fit_thumb_map.py` | `native/emr/setup/fit_thumb_map.cpp`, `dexterous/bench_thumb.cpp` | completed: GRAB selection, bounded Eq. 8 targets, ridge fit, heldout and synthetic fitting; Step 4B evidence below |
| `scripts/tools/check_certified_geometry.py` | `native/emr/eval/certified_geometry.cpp` | completed: uncached exact/certified extraction and scoring, conservative bounds with exact fallback, directory/cache/run comparison; Step 2A evidence below; active-contact/H2 extensions in Step 2B |
| `scripts/visualize/dexterous.py` | `native/emr/vis/dexterous_cli.cpp` | completed: in-process episode/anchors/multi-method panels, metadata, skip, bounded jobs and concat; Step 3B short differential evidence below |
| `scripts/visualize/dexterous_bimanual.py` | `native/emr/vis/dexterous_cli.cpp` | completed: in-process world-space left reflection, face winding, two-hand panels, jobs and concat; Step 3B evidence below |
| `scripts/visualize/hoi.py` | `native/emr/vis/{cli,input,render,robot,video}.cpp` | completed: in-process CPU human/robot/object/table rendering, original flags/defaults, MP4 and PNG still; Step 3A short image/video comparison below; all-five-command dispatch regression extended in Step 3B |
| `scripts/visualize/hoi_compare.py` | `native/emr/vis/hoi_compare_cli.cpp` | completed: in-process tracked panels, anchors/SDF labels, eval overlays, sheets/stills and finite worker queue; Step 3B evidence below |
| `scripts/visualize/locomotion.py` | `native/emr/vis/{cli,input,render,robot,video}.cpp` | completed: in-process CPU visual/collision geometry and aligned source skeleton, streaming MP4; Step 3A short image/video comparison below; all-five-command dispatch regression extended in Step 3B |


## Reference package inventory

The reference package contains 102 Python modules outside its cache. The native implementation must be mapped by capability, not by file count.

| Reference area | Native destination | Status / required proof |
|---|---|---|
| `paths.py`, `params.py`, `array_cache.py` | `native/emr/config/`, shared path/cache runtime | registry and environment roots implemented and exercised by the retarget CLI tests; native cache/source hashes intentionally identify native code |
| `configs/datasets/*.json` (12) | `configs/emr/datasets/` | tracked native configs; used by clip expansion and manifest defaults |
| `configs/benchmarks/*.json` (10) | `configs/emr/benchmarks/` | tracked native configs; command-specific acceptance remains separate |
| `tasks/locomotion/*` | `native/emr/locomotion/` | native solver and CLI; Batch 1A short trajectory/schema acceptance |
| `tasks/dexterous/*` | `native/emr/dexterous/` | native solver, preparation and batch output layer; Batch 1B short two-robot/multi-method/bimanual acceptance; licensed long-capture coverage remains open |
| `tasks/hoi/*` | `native/emr/hoi/` | hand_first and decoupled plus standard/legacy CLI implemented; Batch 1A short acceptance |
| `eval/*` | `native/emr/eval/` | locomotion and dexterous comparison migrated in Step 2A; HOI evaluation migrated in Step 2B; acceptance is scoped to the recorded differential fixtures |
| `vis/*` | `native/emr/vis/` | CPU render/robot/video implemented; locomotion and HOI CLIs migrated in Step 3A; all five visualization CLIs migrated in Steps 3A/3B; differential acceptance is limited to the recorded synthetic fixtures |
| `datasets/*` | `native/emr/data/` | all eleven data commands and the two shared script helpers implemented in-process; differential acceptance is scoped to Steps 5A–5C fixtures |
| `geometry/*`, `robots/*`, `human/*` | existing native EMR geometry/kinematics/human libraries | partial; require API/output matrix |
| `prep.py`, `setup/*` | `native/emr/setup/` | all seven setup commands implemented in-process in Steps 4A/4B; prep remains separate work |

## Package module inventory

- `extreme_motion_retargeting/__init__.py`
- `extreme_motion_retargeting/array_cache.py`
- `extreme_motion_retargeting/contact/__init__.py`
- `extreme_motion_retargeting/contact/_segments.py`
- `extreme_motion_retargeting/contact/anchor_depth.py`
- `extreme_motion_retargeting/contact/anchors.py`
- `extreme_motion_retargeting/contact/force_balance.py`
- `extreme_motion_retargeting/contact/keypoint_anchors.py`
- `extreme_motion_retargeting/contact/pipeline.py`
- `extreme_motion_retargeting/contact/postprocess.py`
- `extreme_motion_retargeting/contact/sources.py`
- `extreme_motion_retargeting/datasets/__init__.py`
- `extreme_motion_retargeting/datasets/arctic.py`
- `extreme_motion_retargeting/datasets/arctic_hoi.py`
- `extreme_motion_retargeting/datasets/bodies.py`
- `extreme_motion_retargeting/datasets/gltf.py`
- `extreme_motion_retargeting/datasets/grab.py`
- `extreme_motion_retargeting/datasets/grab_hoi.py`
- `extreme_motion_retargeting/datasets/hoi_clips.py`
- `extreme_motion_retargeting/datasets/humoto.py`
- `extreme_motion_retargeting/datasets/humoto_hoi.py`
- `extreme_motion_retargeting/datasets/oakink2.py`
- `extreme_motion_retargeting/eval/__init__.py`
- `extreme_motion_retargeting/eval/bench.py`
- `extreme_motion_retargeting/eval/formats.py`
- `extreme_motion_retargeting/eval/grab_bench.py`
- `extreme_motion_retargeting/eval/hoi.py`
- `extreme_motion_retargeting/eval/locomotion.py`
- `extreme_motion_retargeting/eval/metrics.py`
- `extreme_motion_retargeting/eval/robot_model.py`
- `extreme_motion_retargeting/geometry/__init__.py`
- `extreme_motion_retargeting/geometry/cavity.py`
- `extreme_motion_retargeting/geometry/certified.py`
- `extreme_motion_retargeting/geometry/convex_sdf.py`
- `extreme_motion_retargeting/geometry/mesh.py`
- `extreme_motion_retargeting/geometry/rotations.py`
- `extreme_motion_retargeting/geometry/segments.py`
- `extreme_motion_retargeting/geometry/sphere_fit.py`
- `extreme_motion_retargeting/human/__init__.py`
- `extreme_motion_retargeting/human/body.py`
- `extreme_motion_retargeting/human/hand.py`
- `extreme_motion_retargeting/human/mano.py`
- `extreme_motion_retargeting/human/penetration_fix.py`
- `extreme_motion_retargeting/human/regions.py`
- `extreme_motion_retargeting/human/smplx.py`
- `extreme_motion_retargeting/human/soma.py`
- `extreme_motion_retargeting/human/synthetic.py`
- `extreme_motion_retargeting/params.py`
- `extreme_motion_retargeting/paths.py`
- `extreme_motion_retargeting/prep.py`
- `extreme_motion_retargeting/robots/__init__.py`
- `extreme_motion_retargeting/robots/config.py`
- `extreme_motion_retargeting/robots/hand_model.py`
- `extreme_motion_retargeting/robots/hoi_robot.py`
- `extreme_motion_retargeting/robots/humanoid.py`
- `extreme_motion_retargeting/robots/pad_geometry.py`
- `extreme_motion_retargeting/robots/urdf_fk.py`
- `extreme_motion_retargeting/solvers/__init__.py`
- `extreme_motion_retargeting/solvers/block_programs.py`
- `extreme_motion_retargeting/solvers/jax_setup.py`
- `extreme_motion_retargeting/tasks/__init__.py`
- `extreme_motion_retargeting/tasks/dexterous/__init__.py`
- `extreme_motion_retargeting/tasks/dexterous/bimanual.py`
- `extreme_motion_retargeting/tasks/dexterous/config.py`
- `extreme_motion_retargeting/tasks/dexterous/costs.py`
- `extreme_motion_retargeting/tasks/dexterous/filter.py`
- `extreme_motion_retargeting/tasks/dexterous/init.py`
- `extreme_motion_retargeting/tasks/dexterous/interaction_mesh.py`
- `extreme_motion_retargeting/tasks/dexterous/model.py`
- `extreme_motion_retargeting/tasks/dexterous/object_parts.py`
- `extreme_motion_retargeting/tasks/dexterous/pipeline.py`
- `extreme_motion_retargeting/tasks/dexterous/pseudo_object.py`
- `extreme_motion_retargeting/tasks/dexterous/result.py`
- `extreme_motion_retargeting/tasks/dexterous/setup.py`
- `extreme_motion_retargeting/tasks/dexterous/solver.py`
- `extreme_motion_retargeting/tasks/dexterous/surface_polish.py`
- `extreme_motion_retargeting/tasks/dexterous/thumb_map.py`
- `extreme_motion_retargeting/tasks/hoi/__init__.py`
- `extreme_motion_retargeting/tasks/hoi/body_stage.py`
- `extreme_motion_retargeting/tasks/hoi/config.py`
- `extreme_motion_retargeting/tasks/hoi/decoupled.py`
- `extreme_motion_retargeting/tasks/hoi/elbow_rows.py`
- `extreme_motion_retargeting/tasks/hoi/floating.py`
- `extreme_motion_retargeting/tasks/hoi/head_avoidance.py`
- `extreme_motion_retargeting/tasks/hoi/head_fit.py`
- `extreme_motion_retargeting/tasks/hoi/head_still.py`
- `extreme_motion_retargeting/tasks/hoi/leg_rows.py`
- `extreme_motion_retargeting/tasks/hoi/object_stage.py`
- `extreme_motion_retargeting/tasks/hoi/pipeline.py`
- `extreme_motion_retargeting/tasks/hoi/scene.py`
- `extreme_motion_retargeting/tasks/hoi/types.py`
- `extreme_motion_retargeting/tasks/locomotion/__init__.py`
- `extreme_motion_retargeting/tasks/locomotion/arms.py`
- `extreme_motion_retargeting/tasks/locomotion/config.py`
- `extreme_motion_retargeting/tasks/locomotion/constraints.py`
- `extreme_motion_retargeting/tasks/locomotion/engine.py`
- `extreme_motion_retargeting/tasks/locomotion/offsets.py`
- `extreme_motion_retargeting/tasks/locomotion/result.py`
- `extreme_motion_retargeting/vis/__init__.py`
- `extreme_motion_retargeting/vis/render.py`
- `extreme_motion_retargeting/vis/robot.py`
- `extreme_motion_retargeting/vis/video.py`

## Milestones

Batch 1A and 1B evidence is deliberately scoped to the recorded fixtures. The
GRAB CLI fixture has 13 source frames and four frames at 30 Hz, even with
`--max-frames 10`; it has no active mesh anchors. The additional ARCTIC standard
CLI comparison has nine frames per hand and
264 active anchor-frames; existing contact regressions and preparation
comparisons also exercise active contacts. These synthetic fixtures do not
establish production-dataset coverage. Runtime measurements and native source
fingerprints/resume keys differ from
Python by design. All Batch 1B tested NPZ dtypes match; Batch 1A locomotion
records its variable-width timing JSON string exception. Native paired resume
also corrects the
reference's left-template mismatch: both sides must match their own saved
template and the same settings key before the pair is skipped.

### Step 2A: native evaluation and geometry diagnostics

`eval locomotion`, `eval compare-dexterous` (including
`compare_dexterous_runs`) and `tools check-certified-geometry` now call the
shared C++ evaluation library in process. The old standalone
`htmr-emr-eval` array-difference utility is retained for internal compatibility;
it no longer implements these public commands.

The acceptance record is
[`batch2a-eval-tools-parity.json`](../evidence/batch2a-eval-tools-parity.json).
It records identical CLI arguments, source/input hashes, per-case schema and
numeric comparisons, and focused regression results. Coverage includes source
override, shared locomotion results, multiple runs, subsets, independent
objective replay, uncached exact/certified extraction and scoring, and
directory/cache/stored-run comparisons. Fresh wall-clock durations are excluded
from numeric equality; stored solver timings remain checked. Objective report
residuals are compared numerically, not replaced to force byte-identical text.
The recorded run passed 84/84 CTests and eight CLI oracle cases; its maximum
numeric error was `2.1848842179927885e-13`, below the `1e-4` acceptance threshold.
The independent robot-model comparison checked 684,396 scalars with maximum
error `2.2204460492503131e-16` and exact collision-pair counts/order.

The end-to-end fixtures comprise a 16-frame SMPL-X trajectory and a four-frame
GRAB hand clip with no active anchors. Separate analytical tests exercise active
contacts, objective state and geometry boundaries. MuJoCo geometry is also
compared against eight original-model oracles, including G1 and synthetic
MJCF/URDF geometry. That Step 2A record did not cover H2 geometry or licensed production captures;
the assets then available lacked `left_hand_link.stl`. Step 2B adds pinned H2
assets and short H2 evaluation coverage; licensed production captures remain
outside the acceptance scope.

Certified acceleration uses native-namespaced conservative caches and exact
fallbacks; internal geometry-cache bytes and timings are not claimed identical
to Python. An upper-grid query outside its covered box is rejected rather than
reproducing the reference's nonconservative extra-cell acceptance. These scope
limits remain part of the acceptance record, not a claim of universal parity.

### Step 2B: native HOI evaluation and active-contact/H2 coverage

`eval hoi` now calls the shared C++ evaluator in process. The implementation
includes all eight metric groups, config-driven gates, original report pooling,
per-clip caching, floating-hand references, scaled-object guards, group/tag
reports and finite CPU-affined workers. MuJoCo evaluation hulls are sampled at
3 mm for the body and 1.5 mm for the hands; per-part 1.5 mm SDF grids include
cavity filling and hand-free pockets. GRAB, multipart ARCTIC and converted
HUMOTO inputs feed native body/hand preparation. No Python interpreter is used
by the production command.

The acceptance record is
[`batch2b-eval-hoi-parity.json`](../evidence/batch2b-eval-hoi-parity.json).
The differential suite exercises overwrite/cache, `--no-f1`, scaled-object
rejection/opt-in, floating references, groups/tags, workers, active dexterous
comparison, exact/certified geometry and H2 locomotion. It compares artifact
inventories, JSON schemas, NPZ shapes/dtypes/nonfinite masks, gate verdicts and
Markdown structure; fresh wall-clock evaluation/extraction durations are
validated separately rather than required to match.
All 11 final CLI cases passed: 27,934 numeric values, maximum absolute error
`3.2352675029959365e-7`, mean finite error `1.367016209386637e-9`, no values
above `1e-4`, and matching schemas/gates/nonfinite masks. Active dexterous
comparison reached `2.9802322387695312e-8`; H2 locomotion reached
`4.226764771519953e-12`; exact/certified arrays matched exactly. The initial
94-test regression run passed 93 tests; its sole failure was the ambiguous
reference top-eight fixture described below. That CLI test passed on the
recorded constructed fixture in a targeted rerun. All 94 distinct tests now
have passing results. Two HUMOTO oracle tests cover six converted-input
cases at `1e-7`; hull/full-SDF reference and nonzero analytical metric tests
also passed.

The short fixtures are constructed inputs, not licensed motion captures.
The rigid fixture is a single convex object with both hands active in all four
frames; multipart ARCTIC remains a separate case. H2+Sharpa hand-first and
G1+Sharpa decoupled cover both methods: the original retargeter explicitly
rejects H2 decoupled. These runs do not establish long-capture acceptance or a
controlled same-robot method comparison. Nonzero F1/shape behavior also has
analytical regression coverage. An earlier overlapping-shell rigid fixture
was rejected because the original geometry's random ray retry made its anchor
counts nondeterministic; diagnostics are retained in the evidence workspace.
The reference also has hash-dependent selection when collision pairs tie at
the eighth-place cutoff; native output breaks those ties alphabetically.
Unambiguous fixtures use exact key comparisons, while the ambiguous original
pose and its mismatches remain recorded rather than claimed identical.
For strict rigid-H2 report comparison, the four-frame H2 posture is explicitly
constructed using the unchanged ARCTIC solved trajectory while retaining the
rigid object and human inputs. This is evaluator validation, not a claim that
the substituted posture is the rigid clip solver output.

### Step 3A: native CPU visualization and regression stability

`visualize locomotion` and `visualize hoi` call a shared native library directly.
The renderer uses float32 depth bits plus face order, perspective-correct
interpolation, two-sided lighting, one transparent layer, supersampling, native
bitmap text and panel composition. MuJoCo supplies visual meshes or evaluation
hulls with the reference colors. Source reconstruction draws the aligned human
skeleton and HOI hands, multipart objects and tables. MP4 encoding streams one
frame at a time into a shell-free ffmpeg pipe; PNG, GIF and odd-dimension edge
padding have decode/error-handling tests. Neither command forwards to
`umr-native view`, uses Python at runtime, nor requires OpenGL/EGL.

The Step 2B first failure was `emr.eval_hoi_cli_parity`: tied collision pairs at
the eighth-place cutoff were selected in Python hash/set iteration order.
It was not a native SDF cache race; that cache already uses unique temporary
files and atomic rename. The fixed acceptance fixture has no ambiguous cutoff.
The test now verifies its frozen hashes and cross-process reference pair keys
before execution, and takes an exclusive workspace lock before deleting shared
outputs/caches. The lock is additional protection, not a purported fix for the
reference's ranking behavior. Two consecutive complete 94-test runs with `-j4`
passed without retries (147.78 s and 147.36 s). Reference/native tie-breaking
remains explicitly different on the previously rejected ambiguous pose.

The acceptance record is
[`batch3a-vis-loco-hoi-parity.json`](../evidence/batch3a-vis-loco-hoi-parity.json).
Four same-argument six-frame cases cover default locomotion, locomotion with
`--human --collision`, default HOI, and HOI with `--collision --still 0`.
Twelve raster scenes, five text cases and two panel cases match uint8 pixels
exactly; 78 robot renders also match exactly. The camera product explicitly
reproduces the pinned Torch 2.15/MKL 2024.2 FP32 accumulation profile, covered
by 10/11-vertex boundary tests and a 600-matrix diagnostic. This arithmetic
profile is not a claim about arbitrary BLAS or GPU backends.
Frame count, FPS and even dimensions match; all MP4s decode. Direct RGB is
captured independently of canonical video encoding through a test-only driver.
Three raw CLI cases match exactly; the locomotion human/collision case differs
in one channel by one level out of 3,110,400 channels (mean absolute RGB error
`3.2150205761316875e-7`). All four final decoded MP4s and the HOI PNG still
match exactly. Encoder auto-thread selection follows the original; the initial
forced-single-thread HOI codec difference is retained as a diagnosed experiment.
The combined regression passed 105/105 with `-j4` in 159.08 s; after this final
encoder-only adjustment, all 11 affected visualization/registry tests passed
again in 28.99 s. Neither run used retries. The fixtures include synthetic MANO
and a constructed HOI trajectory, not licensed production capture acceptance.
Default 14/16-pixel text matches the pinned Pillow font exactly. Embedded glyphs
cover sizes 8–32, 48 and 64; other positive sizes use bitmap scaling, which is not
claimed identical to arbitrary-size FreeType rasterization.


### Step 3B: remaining native visualization commands

All five public visualization commands now call the native CPU rendering
library in process. The old `run_view` dispatcher and `umr-native view`
visualization forwarding have been removed. Dexterous single/bimanual paths
load dataset episodes and stored anchors/metrics, preserve float32 hand FK,
color contact vertices and pads, restore left-hand world geometry and winding,
and render the original two-row layouts. Finite `--jobs` workers own their
render state; concat uses the ffmpeg demuxer without re-encoding. HOI comparison
uses the shared evaluation SDF/context for signed distances, carries anchors
with their nearest rigid part, colors gate/hover frames, tracks object close-ups,
and emits the original worst-frame contact sheets and clamped stills. Its
finite subprocess queue polls every owned PID so a slow clip cannot hold up
reuse of another completed worker's CPU slot.

The acceptance record is
[`batch3b-vis-dex-hoi-compare-parity.json`](../evidence/batch3b-vis-dex-hoi-compare-parity.json).
Six same-argument cases cover single-hand three-method output, active anchors
and two-file concat, three-method bimanual mirroring/concat, normal and
annotated HOI comparison, and single-view sheet-only output. File inventories,
JSON metadata, concat manifests, dimensions, frame counts and FPS match.
Single-hand and bimanual three-method images/videos match exactly. Across the
inspected artifacts, raw RGB MAE is `1.4958345560154922e-6` (max 2), decoded
video MAE is `0.00318532964778874` (max 17), and sheet/still PNG MAE is
`1.5217085146454002e-5` (max 16). Concat frames are included again in the
aggregate inspected-video count. These are measured differences, not a claim
of whole-image equality. Active-contact raw hand renders differ in five
channels by one level per four-frame clip; encoding amplifies those sparse
differences. Both Python and native `--jobs 2` match their respective serial
outputs, and existing single-hand videos retain their timestamps and hashes
on the skip path.

The fixtures are synthetic, four-frame inputs. The paired fixture has empty
stored anchors; the separate active-contact fixture exercises nonempty anchors.
HOI gate/hover annotations deliberately mark normal, gate, hover and combined
frames to test visualization precedence; they do not claim evaluator quality.
This does not establish licensed GRAB/ARCTIC/OakInk2 long-capture acceptance or
universal pixel equality across hardware/BLAS/font environments.
The combined regression passed 111/111 with `-j4` in 284.02 seconds without
retries. Review then found and fixed explicit robot JSON path resolution
(the old code appended a second `.json`). Its dedicated regression first
reproduced the failure; final focused validation is recorded in the evidence.

1. Registry, paths, cache, and all reference configs.
2. Unified `emr-native retarget` with locomotion, dexterous, HOI including `decoupled`.
3. Native eval and certified-geometry tools.
4. CPU visualization and ffmpeg video outputs.
5. Native setup and data conversion commands.
6. Release packaging and per-command Python/native same-input/output matrix.

Each milestone requires a build, focused tests, same-input/output comparison evidence, and a local commit before the next milestone.


## Step 4A — collision geometry setup

All four public setup commands link `htmr-emr-setup` in-process, with hyphen and
underscore aliases. `geometry/sphere_fit` provides primitive/hull sampling,
50,000-direction support selection with 400,000-direction validation, greedy
sphere fitting and overlap checks. The setup library reuses the evaluation
MuJoCo model and exports collision or render geometry in link coordinates.
Capsules use pinned LAPACK PCA, the SciPy Nelder–Mead algorithm, two-means splits,
coverage correction, shrink controls and real MuJoCo pair-distance sampling.

Differential evidence: `docs/evidence/batch4a-setup-collision-parity.json`.
The isolated G1/G1-SHARPA comparisons produce 247 body spheres, 2,273 non-foot
support points, 36 capsules and 819 combined-robot spheres (571 hand spheres).
All parsed YAML scalar types, values, JSON structures and ordered pair lists
match the unmodified Python reference; 14,153 numeric values have maximum
absolute error zero. YAML serialization uses JSON syntax with YAML 1.1-compatible
exponential floats; file whitespace is not required to match Python's emitter.

Coverage limits: the whole-model capsule comparison uses eight joint samples
and split axis 0; focused kernel tests freeze the shoulder optimization and split.
H2 and the default 2,000-sample/three-axis whole-model capsule run are not claimed
validated here. Standard body sphere sources use `config:`; legacy `frax:` source
resolution remains unsupported. Exact numeric evidence applies to the pinned
NumPy 2.5.5 / SciPy 1.18.1 profile. Config tests use copies, including outside-root,
`..`, symlink, named-set/default and null-default fallback controls.


Regression follow-up: a fresh rebuild exposed a stale external render oracle
(`projection_small` mesh/vertex counts) plus a test-only `projection_fma` mesh
boundary mismatch. The original oracle remains preserved, a new Python oracle
was generated in the isolated Step 4A workspace, and the native test fixture now
matches its generator. Production rendering was unchanged. Batch 3B CTest
verification now writes external regression evidence instead of modifying the
committed historical report. Initial failures and post-fix tests are recorded
explicitly in the Step 4A evidence.

Final Step 4A parallel regression: **130/130 passed**, no test retries within
the final run (246.66 seconds); focused post-repair setup/render suite: 20/20.


## Step 4B — remaining setup workflows

All seven `setup` commands now enter the native setup library in-process,
including hyphen/underscore aliases. The remaining three implementations are
`fetch_assets.cpp`, `derive_dex5.cpp`, and `fit_thumb_map.cpp`; the thumb fitting
API lives in `dexterous/bench_thumb.cpp`. No production Python interpreter or
external EMR wrapper is used. Fetching upstream sources invokes native git.

The local reference is authoritative: missing sources with `--no-download`
are skipped with status 0; `--check` rejects missing or modified SHARPA URDFs
with status 1. Local links preserve source provenance files rather than
inventing new ones. Both upstream commit pins match the reference source.
The offline differential cases cover links, force replacement, checksum
failure, missing assets, repeated sources and partial groups. Network download
code is implemented but live GitHub retrieval was not part of this validation.

Dex5 derivation uses Qhull and Manifold 3.5.5, including deterministic surface
sampling, y-axis palm slabs/padding, right fingertip caps and both tip frames.
URDF and provenance content match the reference; exported triangle surfaces
match after cyclic vertex alignment. A reference limitation is retained:
pre-export Manifold palms are watertight, but welding the exported float32 STL
can create coincident non-manifold edges in both implementations. There are
no boundary edges in the palm comparison; contact caps are intentionally open.
This is not a claim that all reimported STL files are watertight.

Thumb fitting covers GRAB selection/exclusions, templates, heldout clips,
bounded per-frame Eq. 8 targets, ridge/intercept fitting, JSON/NPZ export and
the synthetic default. It uses the packaged SciPy LP64 SVD and NumPy ILP64
BLAS as native libraries, with NumPy-compatible GEMV layout, small-vector
reduction and the existing SVML power kernel; no Python execution is involved. Synthetic cache
keys intentionally use the native source/geometry identity, and elapsed times
are measured independently. The two frozen varied-hand fixtures exercise
rank-12 features and enforce an unchanged 5e-6 coefficient tolerance.

Detailed measured results, commands, thresholds and validation boundaries:
`docs/evidence/batch4b-setup-remaining-parity.json`. Tests use isolated outputs
and caches. The 21 pre-existing Python test helpers are preserved unchanged;
this step adds no tracked Python files.

Final official CLI differential: maximum coefficient error **3.71e-8**,
maximum angle-statistic error **2.86e-7 degrees** across both robots,
three templates, heldout/export controls and synthetic default fitting.
The rank-12 varied SHARPA coefficients differ by at most **1.14e-11**;
Dex5 differs by at most **8.42e-13**. Acceptance gates remain 5e-6 for
coefficients and 1e-4 degrees for angle statistics. This numerical validation
uses this host's AVX512 NumPy profile; scalar fallback accuracy was not compared.

Final Step 4B regression: **374/374 `emr.*` tests passed**, including 15 new
tests and 359 existing tests, in 652.83 seconds at `ctest -j4`, without retries.

## Step 5A — shared data preparation and first six commands

`htmr-emr-data` provides BVH parsing/FK, environment roots, and six in-process
commands. Flat and dexterous/hoi/locomotion grouped spellings accept hyphen and
underscore aliases. The LAFAN adapter no longer execs `umr-native`.

Isolated differential evidence is recorded in
`docs/evidence/batch5a-data-part1-parity.json`. OakInk selection, CPython-seeded
BONES splits (including positive/negative seeds above 32 bits), and CRC32/PCG64
noise match exactly. Short HUMOTO SMPL-X/MANO/object arrays and LAFAN arrays
match numerically with zero error. HUMOTO uses the standalone BSD-licensed
V-HACD 4.1 header, not a Python extension; generated part triangles match,
although some STL normal bytes differ. Bind mismatch, resume/skip, mesh hash
conflict and overwrite controls were exercised.

The LAFAN Python oracle requires an explicit supplied-beta-count compatibility
shim and a namespace-only GMR import for this host. Timing values are volatile;
converter Unicode string widths consequently can differ. These results cover
short isolated fixtures, not full production datasets. Existing tracked assets,
configs, and the 21 Python test helpers are preserved.

The first complete-suite attempt exposed the pre-existing `repository.no_python`
policy conflict with those explicitly retained test helpers (439/440 passed).
The repository gate now permits only the named legacy test sources and their
bytecode caches, rejects any new Python source, and has its own negative test.

Final Step 5A full regression: **444/444 passed**, including 26 new data/policy
tests and 418 baseline tests, in 716.03 seconds with `ctest -j4`, no retries.

## Step 5B — 100STYLE and BONES-SEED SMPL-X conversion

`data 100style-to-smplx` and `data bones-seed-to-smplx` enter the native data
library directly, including `data locomotion` and underscore aliases. Both
reuse `umr::SmplxModel` through a full-pose entry point; the historical
body-only entry point retains its operation sequence. The conversion adapter
adds learned hand means and fits 16 neutral shape coefficients with LibTorch
L-BFGS. A compatibility test checks identical legacy body output and verifies
that full-pose hand articulation changes the mesh without moving body joints.

100STYLE supports CSV cuts, both window keys (mapping or pair-list), config
names, source-frame indexing, root fitting, all grounding modes and shards.
BONES-SEED computes SOMA77 globals and attached markers, performs float64
L-BFGS with the reference prior and acceleration loss, and writes complete
AMASS/UMR aliases and per-move reports. Bare benchmark names honor
`EMR_CONFIG_DIR`. Each parity CTest writes to its own output directory.

The BONES optimizer is sensitive to rounding over 200 iterations. Native
initialization preserves the pinned NumPy dot/matmul/einsum arithmetic, and
the differentiable path preserves Python's unbind, indexing and autograd
node creation order. No Python interpreter or Python extension is invoked
by either production command. Reference scripts and diagnostic harnesses
remain outside the repository.

Measured acceptance, platform versions, source hashes, exclusions and scope
are recorded in `docs/evidence/batch5b-data-smplx-parity.json`. Timing fields
are measured independently and are excluded from equality; timing-dependent
converter Unicode widths can therefore differ. Bare-name oracle tests use
an isolated config-root mapping because the upstream scripts hardcode their
repository config directory rather than reading `EMR_CONFIG_DIR`.

Final Step 5B acceptance: **464/464 CTests passed**, including 20 new tests,
with `ctest -j4` and no retries (739.03 seconds). Across 12 public-CLI cases
and 19 NPZ outputs, numeric arrays are bit-exact: maximum rotation and
translation errors are **0 degrees / 0 mm**. Summary numeric error is
**6.68e-13** for 100STYLE and **0** for BONES-SEED. Coverage is CPU-only,
using short synthetic motion fixtures and the real neutral SMPL-X model;
CUDA and long production clips remain outside this measured acceptance.


## Step 5C — SOMA conversion and complete script coverage

The script inventory now has **32/32 native implementations**: 30 executable
scripts and the two shared `bvh_io`/`roots` helpers. All three remaining SOMA
converters call `htmr-emr-data` in process, including grouped and underscore
aliases. The central dispatcher also calls the three pre-existing UMR dataset
and training workflows directly; its external sibling-runner forwarding has
been removed. Native git provenance and ffmpeg encoding, and explicit finite
worker processes in the earlier batch commands, remain supported utilities.

The SOMA identity adapter reuses the native USD rig, PCA identity, RBF skeleton
transfer, and Warp alignment kernels. It implements the public 77-joint rig,
60 scales, optional low LOD, root pinning, and non-procedural skinning. Its LBS
matches SOMA-X's normalized top-eight weight order: the previously used dense
LBS changed small float32 differences that materially changed finite-difference
identity fitting. Low/mid LOD with both zero and nonzero identity/scales now
matches every tested joint and vertex bit-for-bit. The shared body adapter
supports 32-coefficient Gauss–Newton identity fitting, shoulder bounds and sole
constraints. Kimodo export preserves its float32 operation order, including
its original near-gimbal-lock behavior.

Measured evidence is recorded in
`docs/evidence/batch5c-data-soma-parity.json`. The main twelve same-argument
public-CLI cases cover missing-file continuation, elevated support detection,
overwrite/skip and sharding, both foot offsets/root-fit modes, optional BVH,
and all four LAFAN trunk-fit/toe-lift combinations. Seven additional STYLE
cases exercise windows/spans, filtering, shards, key precedence, and no ground
shift; two additional LAFAN cases cover bone offsets/all-root fitting with a
shard/no-BVH and an empty shard. Bare config-name oracle checks supply the same
JSON by explicit path because the original script hardcodes its config root;
that adaptation is recorded, not claimed to be identical command-line text.

This is CPU acceptance using short deterministic BVH fixtures and real SOMA-X
assets, not a claim of exhaustive licensed-capture or GPU coverage. The pinned
NumPy 1.26 oracle writes an `allow_pickle` boolean scalar through its older
`savez_compressed` API; native output deliberately preserves that field.
Elapsed `wall_s` values are independently measured and excluded from equality.
The original exporter has internal BVH readback error up to 0.4202 mm on these
fixtures; the cross-implementation differences are tested separately against
the unchanged 0.01/0.001 mm max/mean gates.

Across the twelve primary cases (25 NPZ files), NPZ position error is zero;
rotation geodesic differences are at most `2.04e-13 deg` for BONES and
`3.08e-15 deg` for LAFAN, with STYLE numeric fields bit-exact. Exported BVH
cross-implementation FK maximum errors are `0.0002993 mm` (STYLE) and
`0.0001051 mm` (LAFAN); maximum BVH rotation error is `0.00007735 deg`.
The C++ parity checker independently rejects ten dtype/key/NaN/physical-gate
mutations. Route contracts run with an unusable executable PATH, and an actual
STYLE conversion process trace contains only the initial executable launch.

Final Step 5C full regression: **490/490 CTests passed**, including 26 new
tests and all 464 baseline tests, in **819.15 seconds** with `ctest -j4` and
no retries. All existing build switches stayed unchanged; tracked assets,
configs and the 21 legacy Python test helpers retain their original hashes.
No tracked Python files were added.

## Step 6A — Native tests, installed config discovery and CUDA validation

The 21 legacy Python test helpers have been replaced with C++ implementations.
All 490 existing CTests are retained; the current test inventory contains
502 tests. The final complete run passed 502/502 in 830.05 seconds under
Python-denial PATH and invalid PYTHONHOME/PYTHONPATH, without retries.
An earlier diagnostic run with outer strace failed two internal-strace tests
because nested ptrace is unsupported; that run is recorded separately.

Installed config discovery is implemented through `/proc/self/exe` and the
executable-relative `../share/htmr/configs/emr` fallback. `EMR_CONFIG_DIR`
remains authoritative, and explicit package roots retain their existing
priority. The installation CTest copies a real executable, its sealed runtime
manifest and required resources into a temporary layout and launches it from
an unrelated working directory without disabling runtime verification.

The five tools described as oracle generators are actually import tools for
SHA-sealed bundles of outputs from the original implementation. They preserve
only the existing bundled scenarios; they cannot execute the original
implementation to generate arbitrary new oracles for new inputs or settings.
Their migration therefore preserves the existing reference evidence, not the
original generators' unrestricted oracle-generation capability. New scenarios
require separately generated original-reference evidence and a corresponding
sealed bundle before these import tools can supply them.

The source tree now contains zero `.py`, `.pyc` or `__pycache__` artifacts.
All existing CPU feature switches and protected asset/config hashes are unchanged.
A separate LibTorch 2.10.0+cu128 build ran BONES `--fit-iters 50` on the RTX 4090
and CPU: maximum rotation error `8.537201143582162e-7 deg`, translation error
`4.6566128730773926e-7 mm`, identical keys/shapes/dtypes. Six-frame process
wall times were CPU 2.43 s and GPU 3.00 s; fit phases 0.11 s and 0.46 s.
Native CPU/CUDA matrix self-tests passed 2/2; no libpython is linked.

The pinned Warp bundle uses CUDA 13.4 while this driver supports CUDA 12.4.
An added compatibility check rejects that combination before module loading,
preventing its observed SIGSEGV. Warp GPU stream operators are **not verified**
on this host; their explicit integration test is opt-in for a compatible bundle.
BONES GPU fitting is verified; identity fitting, mesh minima, Clarabel QP and
software rasterization retain their CPU roles. Full evidence and diagnostic
history: `docs/evidence/batch6a-zero-python-and-cuda.json`.

## Step 6B — Sealed v2.0 distribution

The CPU package includes both unified executables, compatibility commands,
sealed runtime/resource manifests, all 52 EMR configuration/support files plus
the registry checksum list, third-party notices and a separate FFmpeg closure.
It was copied to `/tmp` and exercised from an empty directory under `env -i`,
without `EMR_CONFIG_DIR`. Real short-fixture commands cover all six families;
trace evidence includes the bundled FFmpeg encoding MP4 and PNG artifacts.
The release verification JSON records final tests, hashes and scope boundaries.

Final Step 6B regression: **503/503 passed**, 834.85 seconds, Python-denial
PATH, no retry flag. Relocation traces: 28 execve, 5,083 successful openat,
zero Python exec and zero forbidden successful opens. The package has 1,082
files and zero forbidden Python artifacts. UMR cold smoke is ten fresh CPU
operator processes, not a 100-run/full-inference benchmark.
