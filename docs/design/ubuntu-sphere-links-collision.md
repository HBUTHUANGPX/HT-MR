# Ubuntu sphere/links self-collision implementation

2026-12-04. Implemented the normalized configuration → geometry → constraint-row
chain for `self_collision.selection = spheres | links`. The previous configure
throw and geometry early return are removed. Main QP, targets, and motion dispatcher
work was left to the main agent.

## Implemented behavior

- `sphere_collision.hpp/cpp` implements frax sphere rows and the original EMR
  dense link-pair selection. Link-pair blocks have the full padded K×K layout;
  only selection uses the dense squared-distance expression. Selected h is
  recomputed with direct sphere-center distance and successive radius, tolerance,
  and margin subtractions.
- Sphere flattening follows frax's virtual frames and explicit actuator ordering.
  Configured link-pair expansion preserves insertion order, per-pair alphabetical
  orientation, immediate mirrored entries, and extra-pair orientation/duplicates.
  Repeated dense entries retain the last original pair index, as NumPy assignment does.
- `max_rows`, `pairs_per_link`, and `multi_links` reproduce the source's distinct
  all/single and multi-pair ordering. Top-k ties retain the lower dense/row index.
  Requests reaching masked block padding retain the original index-0 behavior.
- Links zero-pose margin is `min(requested_margin, original_zero_pose_distance)`
  for each original sphere pair. Sphere geometry is independent of floor geometry
  replacement. Capsule behavior and its activity smoothing remain separate.
- Floating pelvis spheres are supported. Fixed-world root spheres are supported by
  spheres rows and rejected by links, matching the original class restriction.
  The virtual root is `x_link`, not the moving robot pelvis.
- Engine assembly adds sphere rows and includes their gain when computing convergence
  timestep. Only capsules enable capsule activity smoothing. The original engine's
  spheres branch ignores configured penalty and uses frax default 1e6; links honor it.
- `sphere_collision.cpp` is appended via `target_sources` in locomotion CMake.
  The main agent's `pipeline-replay` link to `htmr-emr-motion` is preserved.

## Verification

Original oracle generated and executed before implementation. The first native
regression failed with `sphere/link geometry must resolve`, establishing the missing
branch. A later expanded multiple-root-sphere test failed on pair ordering and
was fixed by expanding before reorienting each root/body pair. Final oracle fixtures cover 27 cases; native pair indices match exactly,
with G/h maximum absolute difference 3.552713678800501e-15 (test bound 2e-12).
Includes full G1 sphere/pair metadata, sparse and tied blocks, mirrored/extra pairs,
zero pose, fixed root, and deliberately inaccurate dense distance selection.
Fixture hashes, input counts, generator, and command are in
`native/emr/locomotion/fixtures/SPHERE_COLLISION_PROVENANCE.md`.

Commands from repository root:

```sh
cmake -S . -B build/ubuntu-baseline
cmake --build build/ubuntu-baseline -j4
ctest --test-dir build/ubuntu-baseline \
  -R '^emr.(sphere_collision_reference|configure_engine|target_engine)$' --output-on-failure
ctest --test-dir build/ubuntu-baseline --output-on-failure -j4
```

Full build succeeded, including `htmr-emr-pipeline-replay`. `nm -C` confirms defined
`sphere_collision_rows` and `prepare_sphere_collision_blocks` symbols in that executable.
The main agent's separate `build/ubuntu-emr-body` directory was not modified here;
reconfigure/rebuild it to pick up the appended source after the earlier in-progress
undefined-reference error.

Full CTest snapshot after rebuilding: **70/82 passed; 12 failed**:

- emr.primitives_exact_reference
- emr.qp_jax_reference
- emr.soma_exact_reference
- emr.soma_matrix_exact_reference
- emr.dexterous_cost_rows_byte_exact_reference
- emr.dexterous_sharpa_raw_byte_exact_reference
- emr.smoothing_exact_reference
- emr.arms_exact_reference
- emr.targets_exact_reference
- emr.targets_linux_exact_reference
- emr.kinematics_frax_exact_reference
- emr.hoi_original_exact_reference

These are failures in the concurrently changing shared workspace, not newly proven
regressions or waived acceptance checks. Their implementations are outside this
subtask's ownership. Logs:

- `/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/build-all.log`
- `/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/ctest-all-final.log`
- `/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/oracle.log`

## Remaining limits

This establishes the requested sphere/links row chain, not whole-engine bitwise
parity or complete trajectory acceptance. XLA contraction may still change last bits
and near-tie ranking across compiler/ISA contexts. All 27 fixture rankings match,
but no universal bitwise claim is made. Coincident sphere normals remain undefined
as in frax (no new epsilon clamp). Existing geometry asset resolution still accepts
`config:` sources only; `frax:` / `assets:` source-root plumbing is not added here.
No model downloads or production Python dependency were introduced.

The earlier independent XLA context investigation is recorded separately in
`docs/design/ubuntu-emr-xla-context.md`; it establishes that the actual compiled
retarget context differs from standalone preprocess vmap and should drive main-line
numerical fixes. That investigation does not remove the above acceptance failures.

## Strict 27-case acceptance (independent build)

Added `--exact` to `htmr-test-emr-sphere-collision` and CTest
`emr.sphere_collision_exact_reference` (labels `exact;acceptance`). It returns a
nonzero status on any IEEE-754 byte difference or any nonfinite actual/expected
value. **It is not marked WILL_FAIL and is not waived.** The existing
`emr.sphere_collision_reference` retains the geometric tolerance test.
Both modes emit JSON with totals, per-field/per-case counts, first mismatch with
hexadecimal bits and hexfloat values, and nonfinite counters. Integer selection
and geometry layout checks remain exact in both modes.

| Field | Compared scalars | Different scalars | Different bytes |
| --- | ---: | ---: | ---: |
| G | 9,100 | 8,029 | 13,719 |
| h | 260 | 29 | 31 |
| pair margins | 150,190 | 0 | 0 |
| pair tolerances | 150,190 | 0 | 0 |
| penalty | 260 | 0 | 0 |
| sphere centers | 5,037 | 0 | 0 |
| sphere radii | 1,679 | 0 | 0 |
| **Total** | **316,716** | **8,058** | **13,750** |

Geometry values are counted once per evaluated case, including reused G1 pairs.
Nonfinite actual and expected counts are both **0**. First mismatch:
`small/spheres/case=0/G/0,0`, native `0x0000000000000000` (+0), original
`0x8000000000000000` (-0). Nonzero differences also exist: G maximum absolute
error 1.623083081094414e-16; h maximum 3.552713678800501e-15.

Independent focused CTest: **3 passed, 1 failed**. Configure, engine, and geometric
collision tests pass; the strict collision test **fails**. The fixture compares
original row calls, not an extracted full-retarget collision kernel. Its
constructor/layout/index evidence is valid, but solving strict arithmetic parity
requires pinning the relevant compilation context, as the preprocess investigation
already demonstrated. This new branch has **not passed strict acceptance**.

Commands (no further use of the main agent's build directories):

```sh
cmake -S /home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/source-20261204-strict \
  -B build/ubuntu-sphere-collision -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr \
  -DHTMR_EMR_NUMPY_LAPACK_LIBRARY=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/oracle-numpy-2.5.5/numpy.libs/libscipy_openblas64_-4b78795a.so \
  -DHTMR_ENABLE_EMR_HOI=OFF
cmake --build build/ubuntu-sphere-collision --target \
  htmr-test-emr-sphere-collision htmr-emr-pipeline-replay \
  htmr-test-emr-engine htmr-test-emr-configure -j4
ctest --test-dir build/ubuntu-sphere-collision \
  -R '^emr.(sphere_collision_reference|sphere_collision_exact_reference|configure_engine|target_engine)$' \
  --output-on-failure
```

Evidence: `docs/evidence/ubuntu-sphere-links/rows-exact.json`,
`rows-tolerance.json`, and `strict-ctest.log`.

## Original-configuration short trajectory comparison

Completed one **8-frame, 36-column** public end-to-end run for each selection.
Input is the first eight frames of the existing synthetic `soma-random.npz`, not
recorded motion. The original `LocomotionRetargeter.retarget` uses the configuration's
unchanged bucket **1024**, convergence maximum **300**, original floor/contact,
damping, and two substeps. Only `selection` is changed; the spheres variant also
sets `zero_pose_clearance=false`, required by the original configuration schema.
The links variant retains `zero_pose_clearance=true`. Both retain the original
32-row cap and configured penalty (frax spheres uses its default 1e6; links 1e8).

Native execution uses `htmr-emr-pipeline-replay` from the independent frozen build,
including the main agent's motion dispatcher. It loads the same eight-frame NPZ,
loads each copied original configuration, runs preprocessing, resolves geometry,
configures/solves the trajectory, and exports NPZ. No prepared-target shortcut is
used. Original normalized configuration, full native command, elapsed times,
input/output hashes, q arrays, and comparison data are retained under
`docs/evidence/ubuntu-sphere-links/{spheres,links}/`.

| Selection | Different q scalars | Different bytes | Maximum absolute q error | Nonfinite (native/original) | Exact accepted |
| --- | ---: | ---: | ---: | ---: | --- |
| spheres | 243 / 288 | 266 / 2304 | 5.08759701034478e-14 | 0 / 0 | **No** |
| links | 243 / 288 | 266 / 2304 | 5.08759701034478e-14 | 0 / 0 | **No** |

First mismatch, both modes: frame 0, column 0; native
`0x1.cb069d94109f2p-3`, original `0x1.cb069d9410a2ap-3`.
Every frame has mismatches; no tolerance converts these into exact passes.

The two modes happened to produce identical q arrays to each other within each
implementation. Branch inspection confirms the original solver instantiates
`SelfCollisionConstraint` versus `LinkPairSelfCollision`, 32 collision rows and
372 total inequality rows. At all eight **output** configurations the selected
collision h values are positive (minimum 1.466446265285694). This is a short
pipeline comparison, not a demonstrated active-collision trajectory stress test;
intermediate QP activity was not traced. The 27-case fixtures independently cover
penetration/zero-clearance selection and row semantics.

## Frozen evidence and handoff boundary

The independent build reads a copied source tree at
`/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/source-20261204-strict`.
All **1,353** copied source/configuration files were hashed; the shared-source copy
was checked for concurrent changes at snapshot time. After the runs, all snapshot
hashes still match. Both runtime configuration trees (28 files each) also match
their pre-run hashes. Main-source edits after the copy cannot alter this binary or
its runtime configuration. See `source-strict-manifest.json`,
`snapshot-integrity.json`, and `tooling-manifest.json` in the evidence directory.
No production source was modified during the frozen build/run stage.

This patch is ready for main-line integration/review as a functional branch with
explicit strict failing tests and captured trajectory differences. The remaining
strict G/h and trajectory differences are real blockers to exact acceptance.
Main-line actual-context targets parity is now reported as fixed (12,900 original
object-kernel values exact); independent-vmap strict tests remain separate.

## Numerical follow-up

The follow-up [compiled-row investigation](ubuntu-sphere-numerics.md) adds an
explicit compiled profile: 43 cases / 335,148 scalar observations now pass
bitwise. The unchanged eager exact test still has 292 context differences;
short trajectories remain non-exact (230 q differences per selection). Refer to
that report for current evidence and boundaries; the counts above describe the
prior implementation checkpoint.
