# EMR Full Parity Map

> Baseline: `htmr-reference-emr`; target: `HT-MR`; created 2026-12-05.
> This is an inventory and implementation ledger. “Partial” means native code exists but command-line, file-layout, or schema equivalence is not yet proven.

## Acceptance contract

- Keep zero `.py` files in `HT-MR`.
- Preserve the reference command names, flags, environment variables, path derivation, output directory layout, file names, NPZ keys/shapes/dtypes, JSON/Markdown fields, and video outputs.
- Use engineering tolerances: joint angles max/mean `0.001/0.0001 deg`; positions/distances max/mean `0.01/0.001 mm`; rotation geodesic max/mean `0.001/0.0001 deg`; metrics error `1e-4`.
- Every comparison must record finite checks, shape/dtype, mean error, max error, and bit-exact ratio.

## Script-to-native inventory

| Reference script | Native target | Current state |
|---|---|---|
| `scripts/data/dexterous/oakink2_manifest.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/hoi/humoto_object_parts.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/hoi/humoto_to_smplx.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/100style_to_smplx.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/100style_to_soma.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/bones_seed_splits.py` | `emr-native data build-dataset` → `umr-native build-dataset` | native workflow forwarding added; dataset-specific schema parity pending |
| `scripts/data/locomotion/bones_seed_to_smplx.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/bones_seed_to_soma.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/bvh_io.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/lafan1_to_smplx.py` | `emr-native data lafan1-to-smplx` → `umr-native convert-lafan` | native adapter implemented; short CLI smoke verified |
| `scripts/data/locomotion/lafan1_to_soma.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/noisy_inputs.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/data/locomotion/roots.py` | `native/emr/data/ (to be added)` | missing |
| `scripts/eval/compare_dexterous_runs.py` | `emr-native eval compare-dexterous` → `htmr-emr-eval` | native q comparison implemented; short fixture verified; full schema parity pending |
| `scripts/eval/hoi.py` | `emr-native eval hoi` → `htmr-emr-eval` | native q comparison entry implemented; object/multi-stage metric parity pending |
| `scripts/eval/locomotion.py` | `emr-native eval locomotion` → `htmr-emr-eval` | native q comparison implemented; short fixture verified |
| `scripts/retarget/dexterous.py` | `native/emr/dexterous/hand_production_cli.cpp` | partial: CLI/output parity audit required |
| `scripts/retarget/hoi.py` | `native/emr/hoi/retarget_cli.cpp` | partial: CLI/output parity audit required |
| `scripts/retarget/locomotion.py` | `native/emr/locomotion/retarget_cli.cpp` | partial: CLI/output parity audit required |
| `scripts/setup/build_hoi_robot.py` | `native/emr/setup/ (to be added)` | missing |
| `scripts/setup/derive_dex5.py` | `native/emr/setup/ (to be added)` | missing |
| `scripts/setup/fetch_assets.py` | `emr-native setup fetch-assets --check` | bounded native config/asset check implemented; download parity pending |
| `scripts/setup/fit_collision_capsules.py` | `native/emr/setup/ (to be added)` | missing |
| `scripts/setup/fit_collision_spheres.py` | `native/emr/setup/ (to be added)` | missing |
| `scripts/setup/fit_floor_points.py` | `native/emr/setup/ (to be added)` | missing |
| `scripts/setup/fit_thumb_map.py` | `native/emr/setup/ (to be added)` | missing |
| `scripts/tools/check_certified_geometry.py` | `emr-native tools check-certified-geometry` | native file-level audit implemented; certified geometry schema parity pending |
| `scripts/visualize/dexterous.py` | `emr-native visualize dexterous` → `umr-native view` | native view/ffmpeg adapter implemented; EMR schema parity pending |
| `scripts/visualize/dexterous_bimanual.py` | `emr-native visualize dexterous-bimanual` → `umr-native view` | native adapter implemented; EMR schema parity pending |
| `scripts/visualize/hoi.py` | `emr-native visualize hoi` → `umr-native view` | native adapter implemented; EMR schema parity pending |
| `scripts/visualize/hoi_compare.py` | `emr-native visualize hoi-compare` → `umr-native view` | native adapter implemented; EMR schema parity pending |
| `scripts/visualize/locomotion.py` | `emr-native visualize locomotion` → `umr-native view` | native adapter implemented; EMR schema parity pending |

## Reference package inventory

The reference package contains 102 Python modules outside its cache. The native implementation must be mapped by capability, not by file count.

| Reference area | Native destination | Status / required proof |
|---|---|---|
| `paths.py`, `params.py`, `array_cache.py` | `native/emr/config/`, shared path/cache runtime | partial; add registry and environment-path contract tests |
| `configs/datasets/*.json` (12) | `configs/emr/datasets/` | missing in target; copy with hashes and schema tests |
| `configs/benchmarks/*.json` (10) | `configs/emr/benchmarks/` | missing in target; copy with schema tests |
| `tasks/locomotion/*` | `native/emr/locomotion/` | solver exists; CLI and output parity incomplete |
| `tasks/dexterous/*` | `native/emr/dexterous/` | substantial solver exists; multi-method/batch output parity incomplete |
| `tasks/hoi/*` | `native/emr/hoi/` | hand-first path exists; `decoupled` and full CLI parity incomplete |
| `eval/*` | `native/emr/eval/` | missing unified native commands |
| `vis/*` | `native/emr/vis/` | missing CPU rasterizer/video parity |
| `datasets/*` | `native/emr/data/` | partial dataset adapters; complete conversion command parity incomplete |
| `geometry/*`, `robots/*`, `human/*` | existing native EMR geometry/kinematics/human libraries | partial; require API/output matrix |
| `prep.py`, `setup/*` | `native/emr/setup/` | missing unified native setup commands |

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

1. Registry, paths, cache, and all reference configs.
2. Unified `emr-native retarget` with locomotion, dexterous, HOI including `decoupled`.
3. Native eval and certified-geometry tools.
4. CPU visualization and ffmpeg video outputs.
5. Native setup and data conversion commands.
6. Release packaging and per-command Python/native same-input/output matrix.

Each milestone requires a build, focused tests, same-input/output comparison evidence, and a local commit before the next milestone.
