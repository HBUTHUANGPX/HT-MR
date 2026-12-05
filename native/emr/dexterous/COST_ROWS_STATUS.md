# Prepared analytic cost rows — subtask handoff

Historical first-subtask record. The controller adapters and native raw-hand
path described below as missing have since been implemented; current evidence,
strict failing gates and remaining boundaries are in PREPARED_SOLVER_STATUS.md.

Implemented in C++ against EMR 67ad41c. This is a complete prepared-data
residual/analytic-row layer for the sliding-contact solver path, plus scalar
CARD cost aggregation. It is NOT complete hand retargeting acceptance.
No commits or pushes were made. Changes are confined to this directory.

## Public interface and semantics

`dexterous_cost_rows(input, config, margin_mm)` returns three vectors and three
Jacobians (`main`, `object`, `hard`, and their `*_jacobian` fields). `x` is Frax
`[world translation, wxyz quaternion, joints]`; Jacobian columns are
`[world linear velocity, body angular velocity, joint velocity]`. All arithmetic
uses double, with `-ffp-contract=off -fno-fast-math`.

`main` order is exactly: reach xyz by pad; cone xyz by pad; anti-slip xyz by pad;
tip xyz by finger; normal xyz by finger; bone xyz by region; smooth (nv);
self (one per finger-pair group); optional other-hand (one per own capsule);
orientation xyz by pad; prior (nv). `object` is the selected near-sample barrier.
`hard` is selected penetration rows followed by palm rows; feasibility is >=0.
Unused penetration rows are 100 with zero Jacobian.

The source's sliding-contact derivative is retained: local tangent projection,
blended-aim denominator 1+alpha, fitted shape operator, and local anti-slip
Jacobian. Sample values at the linearization point remain the discrete choice.
No approximate substitute for contact selection, FK, or collision queries is
provided. The caller supplies their exact results. Unit normal / tangent-fitted
shape invariants match FastModel's assumptions. The optional `slide=False`
diagnostic path in `merged_rows` is not exposed by this solver-row API.

Chart derivatives differentiate the source quaternion normalization and
small-angle branches analytically, including nearest-chart turns (ties-to-even).
Hard/soft collision derivatives use the original strict `>` activation, with
first argmin on equal capsule gaps. Self-pairs must be grouped contiguously and
uniformly by finger pair; malformed shape/index/group inputs throw.

`dexterous_card_costs(input, config, all_depths_mm)` reports the scalar CARD
terms using the original dot-product orientation costs, weights squared,
original has_previous/active factors, and full-surface collision sum. It excludes
solver-only orientation, prior, and other-hand terms. The supplied depths MUST
cover every surface sample and already include has_object; near-sample depths
alone would silently undercount the objective. For CARD scoring, input pads must
be selected with the full `pad_valid` mask; solver rows may use `solver_mask`.

## Files changed

- CMakeLists.txt: native library and three CTest executables.
- cost_rows.hpp / cost_rows.cpp: prepared inputs, exact formulas and analytic rows.
- test_cost_rows.cpp: hand-derived reach/cone/slip values and sliding derivatives.
- test_cost_rows_geometry.cpp: capsule/hh/object/palm signs, units, strict hinge,
  invalid row masking, first tied argmin, complete depth sum, group validation.
- test_cost_rows_reference.cpp: frozen original-function comparison and finite differences.
- fixtures/cost_rows_67ad41c.txt: 12 Linux reference cases.
- fixtures/README.md: provenance, source hashes, environment, schema, coverage.
- COST_ROWS_STATUS.md: this handoff.
- CONTROLLER_STATUS.md: distinguishes implemented rows from missing integration.

## Commands and actual results

Run from `/home/ubuntu/HPX_LOCO_2/HT-MR` unless a full path is given.

Initial test-first builds used:

```sh
c++ -std=c++20 -O2 -ffp-contract=off -fno-fast-math -I/usr/include/eigen3 native/emr/dexterous/cost_rows.cpp native/emr/dexterous/test_cost_rows.cpp -o /tmp/htmr-test-cost-rows
/tmp/htmr-test-cost-rows
c++ -std=c++20 -O2 -ffp-contract=off -fno-fast-math -I/usr/include/eigen3 native/emr/dexterous/cost_rows.cpp native/emr/dexterous/test_cost_rows_geometry.cpp -o /tmp/htmr-test-cost-geometry
/tmp/htmr-test-cost-geometry
```

Both tests failed on missing rows against the initial empty implementation.
After implementing, both passed (linking bounds.cpp as well).

Build and scoped verification:

```sh
cmake --build build/ubuntu-baseline --target htmr-test-emr-dexterous-cost-rows htmr-test-emr-dexterous-cost-geometry htmr-test-emr-dexterous-cost-reference -j2
ctest --test-dir build/ubuntu-baseline -R emr.dexterous_cost_rows --output-on-failure
ctest --test-dir build/ubuntu-baseline -R 'emr.dexterous_' --output-on-failure
build/ubuntu-baseline/native/emr/dexterous/htmr-test-emr-dexterous-cost-reference native/emr/dexterous/fixtures/cost_rows_67ad41c.txt
```

The first build began before the reference target was registered and reported
`No rule to make target`; rerunning after CMake regeneration built it successfully.
Final results: all three new tests pass; all seven dexterous tests pass.
Reference: 12 cases, 11,560 values, max absolute error 2.27374e-12,
max error/max(1,abs(reference)) 6.54649e-14.
Finite differences: 5 cases, 4,320 derivatives, max absolute error 8.58835e-08,
max scaled error 2.8221e-08. These are tolerance comparisons, NOT byte-exact.

Full suite:

```sh
ctest --test-dir build/ubuntu-baseline --output-on-failure
```

First full run: 53/59 passed, with the same six baseline failures:
`emr.primitives_exact_reference`, `emr.qp_jax_reference`,
`emr.soma_exact_reference`, `emr.soma_matrix_exact_reference`,
`emr.targets_exact_reference`, `emr.kinematics_frax_exact_reference`.
Log: `/tmp/htmr-cost-rows-full-ctest.log`.

Final full run after rebuilding all three new targets: **54/61 passed** (exit 8).
The same six failures remain, plus the concurrently added
`emr.soma_integer_linux_exact_reference`: `prepared SOMA fixture differs at joint
460`. The Linux axis-angle and matrix SOMA tests pass in that run. All three new
cost-row tests and all seven dexterous tests pass. Final full log:
`/tmp/htmr-cost-rows-full-ctest-final.log`. No old thresholds were changed.
Concurrent main-agent work accounts for additional non-dexterous test targets;
no out-of-scope SOMA edits were made here.

Memory/undefined-behavior validation:

```sh
c++ -std=c++20 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -ffp-contract=off -fno-fast-math -I/usr/include/eigen3 -Inative/emr/dexterous native/emr/dexterous/cost_rows.cpp native/emr/dexterous/bounds.cpp native/emr/dexterous/test_cost_rows_reference.cpp -o /tmp/htmr-cost-rows-sanitize
/tmp/htmr-cost-rows-sanitize native/emr/dexterous/fixtures/cost_rows_67ad41c.txt
ldd build/ubuntu-baseline/native/emr/dexterous/htmr-test-emr-dexterous-cost-reference
git diff --check -- native/emr/dexterous
```

ASan/UBSan passed with the same numerical results. Dynamic dependencies contain
only system C++/math/C libraries, no Python. Whitespace checks passed.
An isolated `/tmp/htmr-cost-rows-chart-mutant.cpp` removed the radial derivative
of nearest-chart turns. The unchanged frozen-reference test rejected it at case
0, row 54, column 3 (error 0.875969). The production source was never mutated.

## Smallest remaining interfaces to connect the existing controller

1. **Prepared model/frame and exact selection adapter.** Given x and frame state,
   provide these link poses, world Jv/Jw and their origins, selected pad sample /
   normal / fitted K, style mappings, capsule groups, selected object samples /
   binding planes / valid flags, selected palm rows, all-surface depth maximum
   and full barrier sum. Preserve `sel.idx` in `DexterousEvaluation.selected`.
   Cache the complete selection keyed to that exact x; `selected` alone does
   not contain object/palm choices. A new accepted x needs a new selection.

2. **Merit adapter.** Match `solver.py:merit_of`: sum(main^2) plus the FULL-surface
   weighted barrier, subtract the last `nv+3*F` solver-only rows for reported
   total, and add `penalty_true * (max(depth_max-delta_max,0) +
   max(m_mm-min_palm_gap,0))`. Do not substitute the selected object rows for the
   full barrier. Preserve the source's treatment of optional other-hand terms.
   Optional lazy merit must preserve rejected-trial placeholder semantics.

3. **QP adapter.** Stack r=[main;object], J=[main_jacobian;object_jacobian];
   Q=s*(J^T J)+diag(regularization+damping*s*internal_cost), c=s*(J^T r),
   G=-hard_jacobian, h=hard. Populate upper/lower in tangent order from
   feasible_box; rotational entries remain +/-1000 before trust intersection.
   No factor of two. This fits `DexterousLinearization` without controller edits.
   Dot/reduction ordering still requires a Linux full-QP numerical oracle.

4. **Retraction/project adapter.** Right-multiply the base quaternion by
   exp(body omega), advance world translation/joints, then clip ONLY translation
   and joints to the frame's feasible box. Preserve q_prev, previous selected
   local samples, active state and reference/prior/follow weights per frame.
   This supplies `DexterousProgram.integrate_project`.

## Not covered / review

Not covered: real-hand geometry extraction/shape fitting, discrete Eq.2/near/palm
selection, FK parity, full object/hull queries, frame preparation, QP assembly,
merit acceptance, integration/projection, trajectories, filter/polish, IO and
full-hand or two-hand end-to-end parity. The reference's whole-engine JIT and
bitwise reduction/AD equivalence are also not established.

Final review was an author self-review against the pinned original formulas,
row ordering, boundary signs, chart branches, fixture provenance and scope.
No subagent-review tool was available. Main-agent integration review remains
necessary; this subtask does not claim complete hand acceptance.
