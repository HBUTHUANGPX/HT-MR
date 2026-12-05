# Sphere/links compiled numerical rows — 2026-12-04

## Delivered result and acceptance boundary

The Linux compiled-row profile now passes **43 cases, 335,148 scalars / 2,681,184 bytes, zero scalar or byte differences, zero nonfinite values**. These comprise the existing 27 geometry/configuration cases plus 16 independent collision slices from the original full `jax.jit(engine.solver._qp)` (8 states per selection). Pair indices are also exact.

The original eager oracle was not replaced. It reproduces its frozen fixture exactly, but differs from its own compiled rows by **224 G values and 68 h values**. Native now matches the compiled reference and therefore the old eager `--exact` check still fails with **292 differences**, down from 8,058. This is explicitly retained, not marked WILL_FAIL or waived. Geometric tolerance, configure, and engine tests pass. The current shared CMake still invokes the old eager exact test; main integration must register the explicit compiled command below to expose this separate acceptance profile.

The two end-to-end 8-frame trajectories remain **not exact**: each has 230/288 differing q scalars, 245/2,304 differing bytes, maximum absolute error `7.729927808952652e-15`, with no nonfinite values. This includes main's new point-position and NoSlip/xla_exp changes in the independent binary. Passing collision rows does not establish whole-trajectory acceptance.

## Scope and source isolation

Production edits: `native/emr/locomotion/sphere_collision.cpp`. Test edits: `test_sphere_collision.cpp`, plus `fixtures/sphere-collision-compiled-rows.json`. Existing eager JSON is byte-for-byte unchanged. No shared CMake, assembly, robot, engine, capsules, or geometry.hpp was edited by this task.

Independent source: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-numerics/source`.
Independent build: `/home/ubuntu/HPX_LOCO_2/HT-MR/build/ubuntu-sphere-numerics`.
The starting copy contains 1,420 hashed files. Main's explicitly announced `robot.cpp/.hpp`, engine foot helper, sphere_floor, math xla_exp, math.hpp and no_slip updates were copied read-only into this snapshot at recorded checkpoints. The shared owned files were checked against their initial hashes before publishing exactly the three owned paths above. Later main changes cannot alter the frozen binary or copied runtime configurations.

Relevant configuration:

```sh
cmake -S /home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-numerics/source \
  -B build/ubuntu-sphere-numerics -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr \
  -DHTMR_EMR_XLA_AVX_GEMM=ON \
  -DHTMR_EMR_QP_EIGEN334_ROOT=/home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/alma/usr/include/eigen3 \
  -DHTMR_ENABLE_EMR_HOI=OFF
```

All original Python oracle and diagnostic scripts remain **outside the checkout** under `/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-numerics`. The evidence manifest records their absolute paths, sizes and SHA256, without copying or disguising scripts in the repository.

## Root causes and changes

Source inspected: original EMR commit `67ad41c3997b810b0a6b779155f7d9dd57928074`, `LinkPairSelfCollision.rows/closest_per_link_pair`; frax 0.2.0 `SelfCollisionConstraint.rows`, `Robot._self_collision_jacobian`, `_link_collision_jacobians`, `_joint_jacobians`, and `point_jacobians`. Original JAX/jaxlib is 0.9.1, float64 Linux CPU, pinned XLA `3cc8846c10052cc1c32c4db87866eac4e4cdbccd`.

1. **Negation belongs after the dot.** Original returns `-jac`; native previously multiplied a negated normal. That changes signed zeros. XLA's emitted dot initializes its vector columns with FMA against +0, but scalar column remainders start with multiplication, then fused accumulation. Disassembly confirms both paths; native preserves their distinction using the output width, not fixed G1 indices.
2. **Rotate local sphere offsets directly.** Frax uses `R @ local_center` in the Jacobian. Subtracting the world position and frame origin loses low bits. Offsets now use the original fused three-coordinate dot and its initial +0. The latter matters for a real G1 sphere with local center `[0,0,-0]`; an independently captured full-QP state exposed a one-byte sign error absent from the original 27 cases.
3. **Floating-root origin Jacobians retain masked signed zeros.** Manually filling the pelvis origin Jacobian lost non-ancestor zero signs. Rotational virtual frames use the main robot origin Jacobian before the point shift. Fixed-world spheres retain zero Jacobians and links still rejects them.
4. **World positions use main's point_position helper.** The original homogeneous `[local,1] @ transform.T` produces the same three-coordinate fused dot followed by translation on this profile. Actual moving point positions and intermediate frame transforms were compared against original compiled boundaries. Fixed-world positions remain unchanged.
5. **Norm arithmetic follows the emitted layout.** Contiguous `[N,1,3]` norms multiply interleaved coordinates before shuffling, so vector lanes use separate multiply/add; scalar lanes fuse. LLVM uses four-row vectors, with a 16-row profitability threshold when an epilogue is required; divisible-by-four counts need no epilogue. This rule was checked independently over 73 sizes and 3,520 fresh random norms, all bitwise exact. When sphere candidate gathers are fused into the norm, coordinate products do not cross the shuffle; both vector and scalar paths fuse. Original LLVM/object evidence distinguishes these contexts.
6. **Constant folding differs between spheres and links.** Spheres has static pair indices, so XLA folds the successive negative radii/tolerances before adding to distance, retaining a separate margin subtraction. Links dynamically gathers selected sphere radii, so those subtractions remain successive; its constant tolerance+margin table folds separately. Selected links h is still recomputed from the direct center distance. The dense distance expression remains only a selector.

`pairs_per_link`, `multi_links`, dense padding and pair order, duplicate/extra pair semantics, root restrictions, and zero-pose margins remain checked. No epsilon clamp or tolerance-based conversion to an exact pass was introduced. The existing zero-pose distance helper retains its separate eager geometry semantics.

These are pinned compiled-context semantics, not a promise about arbitrary LLVM/Eigen/compiler/ISA profiles. The 16-row norm rule describes the observed emitted code and independent size sweep on this runtime; it is not inferred from the 27 acceptance shapes alone. Near-tie dense selection on untested configurations remains subject to the stated profile boundary.

## Verification and reproducibility

The original 27-case eager JSON has SHA256 `8f297c4691f02dde7e0ca8d9b02a854b44e37f4b48f0681078564711833c84a3`. Original eager rows were regenerated without native substitutions and matched it at every G/h value. The new compiled fixture retains its source fixture hash and labels both contexts.

Run from repository root, with the independent executable:

```sh
PJRT_NPROC=32 build/ubuntu-sphere-numerics/native/emr/locomotion/htmr-test-emr-sphere-collision \
  /home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-numerics/source --exact --compiled
# 43 cases; 335148 scalars; zero differences and nonfinite values

build/ubuntu-sphere-numerics/native/emr/locomotion/htmr-test-emr-sphere-collision \
  /home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-numerics/source --exact
# Existing eager comparison: 292 differences, nonzero exit retained

ctest --test-dir build/ubuntu-sphere-numerics \
  -R '^emr.(sphere_collision_reference|sphere_collision_exact_reference|configure_engine|target_engine)$' \
  --output-on-failure
# Three pass; the existing eager exact check fails as described above
```

For main's shared test registration, use an independently named compiled CTest whose command is `htmr-test-emr-sphere-collision ${PROJECT_SOURCE_DIR} --exact --compiled`. No CMake edit was made here. Reports identify the oracle context and include scalar/byte counts, first mismatch, nonfinite counters, and per-case/per-field breakdowns.

The added full-QP signed-zero regression was tested red/green: reverting only the offset dot's initial FMA to a naked multiply produces exactly one difference at `full_qp/links/frame=1/G/15,33`, native +0 versus original -0. Restoring the source-grounded accumulator makes all 43 cases pass. The transient green build command initially had a misplaced target argument; its corrected invocation rebuilt successfully before final verification. No production source was left in the red state.

The standalone norm probe calls the actual private native helper from the frozen source. Sizes are 1..64, 95/96/97, 127/128/129, and 255/256/257, with random seed 4851. All **73 cases / 3,520 values** have zero byte differences/nonfinite values. HLO and object disassembly independently confirm the vector versus scalar paths.

Full-QP collision validation uses each original short trajectory's eight output configurations. Original `jax.jit(con.rows)` and the collision slice of `jax.jit(engine.solver._qp)` agree at all values. For each selection native matches **8,960 G plus 256 h values**, and the full fixture additionally verifies original selected pair indices. This is full-QP row evidence at specified states, not a trace of every intermediate retarget iteration.

## Short trajectories and remaining blocker

Each mode uses the original 8-frame synthetic SOMA clip and unchanged original solver bucket 1024, convergence maximum 300, two substeps, and floor/contact configuration. Only selection changes, plus `zero_pose_clearance=false` for spheres as required by the original schema. The original saved trajectory is retained; the new native binary loads the same raw motion/configuration and performs the public pipeline. Config trees and input/output/binary hashes are recorded.

| Selection | q scalar differences | q byte differences | Maximum absolute error | Native/oracle nonfinite |
|---|---:|---:|---:|---:|
| spheres | 230 / 288 | 245 / 2304 | 7.729927808952652e-15 | 0 / 0 |
| links | 230 / 288 | 245 / 2304 | 7.729927808952652e-15 | 0 / 0 |

First mismatch for both: frame 0, column 0, native `0x1.cb069d9410a0bp-3`, original `0x1.cb069d9410a2ap-3`. Earlier pre-profile runs had 243 differences and maximum error `5.08759701034478e-14`. Main's subsequent NoSlip update did not change these eight-frame outputs.

Both modes produce the same q values within each implementation. Prior branch inspection confirms distinct constraint classes and positive selected collision clearance at the output states. This clip does not establish an active-collision trajectory stress test. Remaining q differences are real; the exact collision rows alone do not identify their cause, nor exclude a collision mismatch at some untraced intermediate state. Main owns complete QP/trajectory integration and the 3945-frame baseline; this subtask did not alter assembly/solver code or run that shared validation.

Evidence lives in `docs/evidence/ubuntu-sphere-numerics/`; external-oracle and source/binary manifests distinguish the tested snapshot from ongoing main work. The earlier [functional report](ubuntu-sphere-links-collision.md) remains historical evidence; this report supersedes its numerical row status for the explicit compiled profile.
