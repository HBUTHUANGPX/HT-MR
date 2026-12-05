# Locomotion strict context closure — 2026-12-04

The assigned milestone-2 failures are fixed without changing the existing frozen fixtures or their bitwise comparisons. The stance fixture is now registered in the production locomotion CMake file. No runner.cpp, EngineProfile, solver profile, shared build, or reference source was changed by this task.

## Fresh acceptance

| Original check | Values | Bit differences |
| --- | ---: | ---: |
| targets standalone Linux vmap, 100 frames | 17,300 | 0 |
| targets original compiled retarget boundary | 12,900 | 0 |
| sphere eager rows, 27 cases | 316,716 | 0 |
| sphere compiled rows/full-QP slices, 43 cases | 335,148 | 0 |
| stance, 36 cases | 20,676 | 0 |
| supplementary original vmap batch sweep, 29 lengths | 422,352 | 0 |

The six target/collision/stance tests plus four adjacent engine/configure/contact/prepared-frame regressions pass **10/10** in the independent Release build, both with the inherited environment and with explicit `OMP_NUM_THREADS=16 MKL_NUM_THREADS=16`. No OMP/MKL single-thread setting was added to native CTest. This is not a claim that the parent task's full mixed-feature suite or complete 3945-frame solve was rerun here.

Evidence directory: `/home/ubuntu/HPX_LOCO_2/htmr-full-closure/locomotion-exact/`.
`result.json` records commands, unchanged fixture SHA256, current source and binary SHA256, exact counts, and logs. `implementation.diff` is relative to this task's starting dirty workspace, so it does not attribute earlier main-thread changes to this fix. This directory contains working evidence, not an audit archive.

## Root cause and implementation

### Targets

The failed double 2 was the root-Z update in `jit(vmap(preprocess))`, not a defect in the actual retarget init/scan arithmetic. Native previously implemented only the compiled retarget boundary. Fresh execution of the unchanged original source reproduces the old standalone fixture with zero differences.

`TargetContext::RetargetCompiled` remains the default. `PreparedOptions::target_context` can explicitly select `StandaloneVmapLinux`; `frames_from_poses` supplies frame index and batch length to `targets`. The existing standalone reference test selects that original boundary, while the compiled test still selects the production default. All prior values, dimension checks, EOF checks and memcmp comparisons remain intact.

On the pinned original Linux JAX 0.9.1 CPU lowering, vmap rotation dot has shape `[M,3*T,3]`. The four-row vector loop (profitable at 16 rows) leaves columns 0 and 1 uncontracted, while column 2 and the scalar tail use sequential FMA. The root-scatter loop starts vectorizing at 16 frames and retains a nonempty scalar epilogue: vector end `4*((T-1)/4)`. Only vector root-Z crosses a shuffle before addition and therefore rounds separately. The first implementation passed 100 frames but the independent length sweep exposed 85 residual differences; fixing both thresholds and the root epilogue removed them all. Original LLVM/object files are retained under `target-llvm/` and `target-sweep-llvm/`.

Lengths tested: 1,2,3,4,7,8,15,16,31,32,63,64,95,96,97,98,99,100,101,103,104,111,112,127,128,129,255,256,257. This is finite pinned-profile coverage, not a guarantee for every future JAX/compiler/ISA lowering.

### Sphere collision

Fresh original eager and compiled execution reproduces both existing fixtures exactly under their recorded XLA configuration. The original outputs themselves differ by **224 G + 68 h = 292** scalars. Replacing one expected output with the other would be incorrect; both strict gates remain.

`SphereCollisionContext::Compiled` remains the geometry default. Explicit `EagerLinux` materializes the original quaternion arithmetic before FK, uses scalar FMA norm reduction for eager `[N,3]` operands, and preserves successive radius/tolerance/margin subtractions instead of compiled constant folding. `sphere_collision_eager_pose` provides the matching pose boundary for direct row callers. In `linearize_frame`, only the collision pose/rows select this context; the default compiled path uses the existing pose without copying/recomputing it. EngineProfile and all runner/profile logic remain unchanged.

The strict test now chooses the call boundary matching its existing `--compiled` flag and original expected file. Its metadata, pair-order, signed-zero, nonfinite, scalar-bit and shape checks are not weakened. The geometry-level profile is copied through normal `configure_engine`, so the real `linearize_frame` collision slice is checked, not just a detached formula.

The first fresh Python verification used an unconfigured XLA environment and did not reproduce the historical fixture. Its failure log is retained as `sphere-original.log`. Restoring the **already recorded original-oracle** setting `XLA_FLAGS='--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1' PJRT_NPROC=32` reproduces all 27 cases for both boundaries with zero fixture differences (`sphere-original-pinned.log`, `sphere-original-verification.json`). This setting applies to reproduction of the original reference runtime, not to native CTest or the production native runtime. No oracle was regenerated or substituted.

### Stance registration

`htmr-test-emr-stance-reference` links the existing locomotion library and is registered as `emr.stance_linux_exact_reference` on Linux x86_64. It consumes the unchanged `fixtures/targets/stance-reference.bin`; 36 cases / 20,676 values pass bitwise. No stance implementation or frozen output changed.

## Re-run

Use the independent build path from `result.json`; do not rebuild the parent build without its lock.

```sh
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-full-closure/locomotion-exact/build \
  -R '^emr.(targets_.*exact_reference|sphere_collision.*reference|stance_linux_exact_reference|target_engine|configure_engine|prepared_frames|contact_targets)$' \
  --output-on-failure
```

Run the same command with `OMP_NUM_THREADS=16 MKL_NUM_THREADS=16` for the explicitly tested threaded environment. The original Python tooling lives only outside the repository and is not a native runtime dependency.
