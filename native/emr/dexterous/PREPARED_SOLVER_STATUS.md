# Prepared solver and native hand path — 2026-12-04

Scope: only `native/emr/dexterous`. No commits/pushes, no Python runtime/code added
to HT-MR, and no existing tolerances relaxed. Source: EMR
`67ad41c3997b810b0a6b779155f7d9dd57928074`, Frax
`f5e87ab59a0b82ba43095e882c1b88c9b0dacf07`.

## Implemented prepared solver

`prepared_solver.hpp/cpp` implements the original `make_engine.linearize`,
`merit_of`, projection/retraction, and option/bound assembly, and invokes the
existing native `dexterous_converge` and native ElastiQP backend.

- Residuals/Jacobians stack as [main; object]. Q = s J^T J +
  diag(regularization + damping*s*internal_cost), c = s J^T r, G = -Jh,
  h = hard. There is no extra factor of two.
- CARD feasible bounds use the existing exact-source feasible_box helper;
  translation and joints map to Frax x indices [0:3,7:nq]. Rotation step bounds
  remain +/-1000 until trust-region intersection. Hard and box elastic penalties
  are penalty*s and 1000*penalty*s, respectively.
- Retraction uses the source quaternion exp branch at theta^2 < 1e-8, RIGHT
  multiplication by the body rotation increment, normalization, world translation
  and joint advancement, followed by translation/joint-only clipping.
- True merit uses the complete surface barrier reduction, not near rows; true
  palm violation removes the QP margin. The last nv+3*F solver-only residuals
  are removed for the reported total, exactly as source merit_of. Optional
  other-hand rows retain the original source's treatment in this total.
- A fixed-frame instance owns exact-x prepared selection/rows and validates
  dimensions and full-evaluation identity before linearizing. Accepted/rejected
  trials cannot accidentally use another x's selection. Full analytic rows and
  QPs are computed natively; callbacks supply geometry only.
- Lazy lower-bound/placeholder semantics are implemented. The geometry callback
  remains eager and supplies full data before the lower-bound check: skipping
  expensive queries/analytic work is an unimplemented optimization, not a
  substitute objective. Recreate the solver for changed frame targets.

## Native real-hand path (not an external geometry callback)

`hand_model.hpp/cpp` loads an original derived geometry table plus URDF and
executes shared `RobotKinematics::forward/jacobian`, including fixed-child
ancestor origins. It implements active-pad selection and full valid-sample
Eq.2 search (the original exact pad-cluster fallback), convex-part union plane
values, link-sphere rejection, certified cluster/cull bucket ordering, full
fallback depth evaluation, near sample ordering and plane selection, and the
original global coarse/refined palm selection. Its prepared state feeds the
native rows/solver directly.

`hand_sequence.hpp/cpp` ports raw `solver.step`: previous state and anti-slip,
velocity boxes, chart-aware warm prior, contact/free weights, smooth-follow,
initializer step prediction, active/free iteration limits, initial CARD clipping,
cold first/previous/initializer rescue order, winning encoded iteration counters,
and the next q/selected-local/active carry. No previous solution is injected from
the oracle into the native trajectory.

`htmr-emr-hand-replay` loads geometry/URDF and a bundle of prepared human targets
and initializer poses and writes the complete raw solved trajectory. It performs
real native FK, selection, QP, acceptance, retraction, projection, carry and
rescue. It is not yet the public human-motion-to-hand pipeline.

## Source-generated evidence

### Prepared numerical adapter

External `/tmp/htmr-prepared-solver-oracle.py` extracts the UNCHANGED nested
`merit_of`, `linearize`, and `project` AST bodies from pinned solver.py. It uses
original row functions, `feasible_box`, and Frax `Robot.integrate` for 12 cases.
Frozen data: `fixtures/prepared_solver_67ad41c.txt`.

`emr.dexterous_prepared_solver` and `emr.dexterous_prepared_reference` pass.
The direct native-QP integration test accepts 3 steps and reaches merit
1.27393e-10. The original numerical adapter comparison checks 3,600 values;
max absolute error is 7.45058e-09 (large merit values); tolerance is
2e-9 + 1e-12*abs(reference). This is NOT byte acceptance.

### Strict original rows gate

`htmr-test-emr-dexterous-cost-reference <fixture> --byte-exact` compares each
IEEE-754 double's uint64 bit representation, including signed zero. CTest
`emr.dexterous_cost_rows_byte_exact_reference` is an ordinary failing gate,
NOT WILL_FAIL, disabled, skipped or tolerance-based.

Current result: **3,029 / 11,560 doubles differ**, max abs 2.27374e-12.
First difference: case 0 row 9 col 0, native 0x400647184be9e493 versus
reference 0x400647184be9e494. The existing tolerance/finite-difference test remains
separate and passes. The original row fixture executes the source functions
through eager JAX kernels; production whole-step JIT is tested separately below.

### Full native raw trajectory on real SHARPA Wave

Frozen `fixtures/sharpa` contains the pinned real 22-DoF hand URDF and complete
original geometry tables (33 links, 17 pads, 1,877 padded samples per pad,
9,099 hand-surface samples), source-generated prepared targets, and outputs of
`jax.jit(original_make_engine_step)` for four frames. The motion targets are
synthetic and derived from real robot poses; they are NOT a recorded human clip.
The four frames include changing active/free contact state and carry/prior/follow
updates. The original calls actual ElastiQP JAX FFI, not a mocked QP.

The native replay completes all frames. Source/native encoded counts match:
6008, 1006, 4004, 3008. Selected local samples match byte-for-byte (204 doubles),
as do active flags (68 doubles), feasibility and rescue flags.

The numerical trajectory is NOT byte-identical:

| Frame | max pose error | merit difference (native - source) |
|---|---:|---:|
| 0 | 3.9653152306140527e-7 | 0.0548641 |
| 1 | 2.480981207142463e-7 | 0.0199699 |
| 2 | 1.651039520655928e-7 | 0.00175198 |
| 3 | 1.6510394884594604e-7 | 0.00215244 |

`emr.dexterous_sharpa_raw_control_flow` checks ONLY discrete/control invariants;
it explicitly does not assert numerical parity. The separate ordinary CTest
`emr.dexterous_sharpa_raw_byte_exact_reference` remains **FAILED**: 106/112 pose
and 12/24 metric doubles differ. No epsilon was used to turn this into acceptance.

### First-divergence investigation

Using systematic boundary comparison on the first real frame:

- Initial x and selected indices numerically identical.
- Main residual max delta 4.17444e-14; main Jacobian 1.45519e-11.
- Q max delta 1.74623e-10; c max delta 5.68434e-13.
- Initial step velocity max delta 1.63106e-8.
- Feeding the native QP backend the EXACT original Q,c,G,h/step bounds still
  leaves velocity delta **1.1363512908424411e-9**, dual z delta 1.1920928955078125e-7.

Thus both row/reduction arithmetic and the shared native/JAX-FFI QP backend
need numerical work. No speculative FMA or threshold changes were made here.
The shared backend lives outside this subtask's write scope.
External reproductions: `/tmp/htmr-hand-first-oracle.py`,
`/tmp/htmr-hand-first-original.npz`, `/tmp/htmr-hand-first-native.cpp`,
`/tmp/htmr-hand-first-native.txt`, `/tmp/htmr-hand-original-qp.txt`,
`/tmp/htmr-hand-identical-qp.cpp`, `/tmp/htmr-hand-identical-qp.txt`.

## Commands / observed results

```sh
# external source-generated prepared fixture
EMR_JAX_CACHE=0 /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /tmp/htmr-prepared-solver-oracle.py
# pinned real assets and reference trajectory (outside HT-MR)
EMR_ASSETS_DIR=/tmp/htmr-hand-assets PYTHONPATH=/home/ubuntu/HPX_LOCO_2/htmr-reference-emr /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /home/ubuntu/HPX_LOCO_2/htmr-reference-emr/scripts/setup/fetch_assets.py --groups sharpa_wave --check
EMR_ASSETS_DIR=/tmp/htmr-hand-assets EMR_CACHE_DIR=/tmp/htmr-hand-cache EMR_JAX_CACHE=0 /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /tmp/htmr-real-hand-oracle.py
# native rebuild uses the main agent's updated shared kinematics
cmake -S . -B build/ubuntu-baseline
cmake --build build/ubuntu-baseline --target htmr-emr-hand-replay htmr-test-emr-dexterous-hand-reference htmr-test-emr-dexterous-hand-model htmr-test-emr-dexterous-hand-sequence htmr-test-emr-dexterous-prepared-solver htmr-test-emr-dexterous-prepared-reference htmr-test-emr-dexterous-cost-reference htmr-test-emr-dexterous-cost-rows htmr-test-emr-dexterous-cost-geometry -j2
ctest --test-dir build/ubuntu-baseline -R 'emr.dexterous_' --output-on-failure
ctest --test-dir build/ubuntu-baseline --output-on-failure
# actual native trajectory execution, no Python
build/ubuntu-baseline/native/emr/dexterous/htmr-emr-hand-replay native/emr/dexterous/fixtures/sharpa/geometry.txt native/emr/dexterous/fixtures/sharpa/right_sharpa_wave.urdf native/emr/dexterous/fixtures/sharpa/frames.txt /tmp/htmr-sharpa-native-trajectory.txt
ldd build/ubuntu-baseline/native/emr/dexterous/htmr-emr-hand-replay
git diff --check -- native/emr/dexterous
```

Build succeeds; replay exits 0. ldd shows only system C++/math/C libraries.
Test-first failures were observed for the empty merit adapter, empty native hand
selection, and absent CARD conversion, followed by passing implementation tests.
The strict byte modes intentionally expose still-unfixed real mismatches.

Latest full-suite observation during concurrent main-agent work: **69/81 pass**.
Twelve failures are retained in `/tmp/htmr-dexterous-final-ctest.log`:
primitives_exact_reference, qp_jax_reference, soma_exact_reference,
soma_matrix_exact_reference, dexterous_cost_rows_byte_exact_reference,
dexterous_sharpa_raw_byte_exact_reference, smoothing_exact_reference,
arms_exact_reference, targets_exact_reference, targets_linux_exact_reference,
kinematics_frax_exact_reference, hoi_original_exact_reference (all under emr).
The Linux SOMA integer and Linux kinematics exact tests PASS in this run.
The full suite is a concurrent checkout snapshot, not a claim that new shared
failures originated in this subtask. No out-of-scope code was edited.

## Next complete-hand milestones and missing boundaries

1. **Strict numerical core.** Reproduce the identical-QP discrepancy in the
   shared solver, and target original Linux whole-step JIT arithmetic for rows,
   reductions and quaternion operations. Keep both existing eager-row and
   whole-step trajectory gates visible; neither may be replaced by tolerances.
2. **Native geometry-table production.** The runtime now consumes original
   derived tables. Port `robots/pad_geometry.py`, relevant hand_model assembly,
   and model.pad_shape_operators from pinned source: deterministic mesh sampling,
   buried-sample masks, palmar directions, centerlines, capsule/hull construction,
   shape fits and exact cache semantics. No fitted geometry is approximated by
   the present runtime; it is explicitly provided by the original table cache.
3. **Human input -> frame preparation.** Port the remaining HumanHand/anchor
   merge/fraction/style preparation and `DexterousSetup` initializer (including
   configured thumb affine map and wrist frame), plus object/part geometry and
   per-frame schedules. The available sibling `umr_assets/smplx/SMPLX_NEUTRAL.npz`
   is a body model, not a motion/contact recording. It can feed SMPL-X motion
   evaluation once motion parameters and required object/contact observations
   are supplied through the native input branch. No MANO/GRAB/ARCTIC/OakInk2
   data or annotation equivalence is implied by that model asset.
4. **Postprocessing and orchestration.** Port original Savitzky-Golay,
   object-frame filtering, polish/surface polish, information smoothing, window
   re-solve and two-hand rounds, and result/config IO. Current other-hand capsule
   rows work when prepared, but coupled two-hand scheduling is not implemented.
5. **Dataset acceptance.** Use real motions through the complete native public
   path, freeze source per-stage values and full trajectories, compare every
   requested value/selection/counter/result, and retain every strict failure.
   This four-frame real-robot synthetic-target regression is an integration
   checkpoint, not the complete hand-mapping acceptance gate.

## Modified/added files in this continuation

- prepared_solver.hpp/cpp; test_prepared_solver.cpp; test_prepared_reference.cpp.
- hand_model.hpp/cpp; hand_sequence.hpp/cpp; hand_replay_io.hpp; hand_replay.cpp.
- test_hand_model.cpp; test_hand_sequence.cpp; test_hand_reference.cpp.
- cost_rows_fixture.hpp (test-only shared reader); test_cost_rows_reference.cpp
  (strict mode, original tolerance mode retained).
- fixtures/prepared_solver_67ad41c.txt; fixtures/selection_hand.urdf;
  fixtures/sharpa/{geometry.txt,frames.txt,reference.txt,right_sharpa_wave.urdf,
  LICENSE.txt,NOTICE.txt,SOURCE.txt,README.md}.
- CMakeLists.txt; CONTROLLER_STATUS.md; COST_ROWS_STATUS.md;
  PREPARED_SOLVER_STATUS.md; fixtures/README.md.

Author self-review checked source formulas, lifetime/cache state, selected-state
carry, index conventions, and strict-gate behavior. No independent reviewer tool
was available. Integration and full numerical acceptance remain open as above.
