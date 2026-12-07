# Local implementation status (2026-12-03)

Not complete. Do not treat imported code, component tests or previous UMR reports
as proof of native EMR full-workflow equivalence.

## Established
- Independent HT-MR branch feat/native-emr from requested baseline; source repository unchanged.
- 403 baseline Python files removed from working tree. Native C++/Rust kernels relocated.
- Root CMake, native ElastiQP 0.2.1 headers/C API and tests, original licenses/configs.
- Minimal UMR native build compiles on local macOS after platform fixes.
- Native EMR QP dispatch, explicit warm starts, tight/relaxed results, initial convergence
  accept/reject state machine, weighted QP assembly, base integration and joint limit rows.
- Source audit records differences between paper shorthand and pinned source semantics.

## Not established
- Full UMR build with pinned ATen/MuJoCo/BLAS/SuperLU/body-model assets on this host.
- EMR end-to-end loader, full FK/Jacobians/constraints integration and locomotion CLI.
- Complete dexterous/HOI, body preprocessing, dataset conversion, batch and export.
- Full trajectory parity or speedup; none has been measured in this checkout.
- Strict rotation helper parity: 183 of 2112 values differ, max 4.4408920985006262e-16.
- Original ElastiQP solver suite has local failures in cross-backend and iteration-budget
  checks. They remain visible; thresholds and solver settings have not been relaxed.

## Verification caveats
The early 21-test run passed 18. It is superseded by subsequent build/test logs as
code evolves. Release assertions are now explicitly enabled for test targets.
ElastiQP native-vs-native dispatch check is not JAX FFI differential proof.
External reference environments are outside HT-MR; they are development oracles only.

Latest integrated modules additionally include FrameTask quaternion-vector residual,
centroid no-slip/plant rows, elastic joint limits, same-substep velocity smoothing,
and URDF FK/analytic Jacobian. These are components, not a finished locomotion CLI.
A later 25-test run passed 21 and failed 4: ElastiQP solvers, bcl_creep, lp, plus
strict rotation parity. Changes to compile flags altered which upstream tests fail;
this reinforces the need for same-build oracle comparison before numerical acceptance.

## QP arithmetic diagnosis
The local native solver compiled with no contraction matched JAX iteration/status
but only 1/12 solution byte arrays. A controlled standalone build with
`-ffp-contract=on` matched all 12/12 JAX FFI cases exactly (primal and both duals).
The policy is now scoped to macOS ElastiQP targets, retaining UMR flags.
This fixture result is not proof for every QP or a complete trajectory.

FK investigation isolated a quaternion norm reduction order mismatch and fused
cross-product behavior in XLA. Matching those made all nonzero FK/Jacobian values
identical in four G1 poses. Ancestor masking also preserves signed zeros in the
original; zero-fill is not byte-identical. The latest fk-local-parity.json records
whether this remaining detail is resolved for the fixture. General input and
nonzero point-offset coverage remain pending.

Expanded FK test: 100 random G1 configurations with varying base quaternions.
Only 5/100 are byte-exact; maximum absolute difference 7.771561172376096e-16.
Thus the initial 4-case fix is insufficient for general acceptance. Do not present
it as full FK parity. See fk-extended-parity.json. This is a blocking numerical
coverage finding, not grounds for relaxing the equality requirement.

Repository restructuring is initial, not finished. Native source grouping beyond
kernels/EMR modules and complete default-build dependency closure remain pending.
No merge request, remote push or production release has been performed.

Latest 100-pose FK arithmetic alignment improves exact cases to 86/100, with
remaining maximum absolute error 7.771561172376096e-16. Equality remains failing.
The 12-QP exact result is unchanged. Current CTest matrix contains 32 tests,
with two upstream ElastiQP failures and one strict Torch-rotation mismatch.

## Continued local integration: link floor
Added native LinkPointFloorConstraint behavior in locomotion/link_floor.cpp:
common row count capped by the smallest link point array, stable tie handling,
link-major row ordering and world point Jacobians. Native structural test passes.
External pinned EMR/JAX comparison on 10 G1 random poses selects identical points
in every case; rows are not yet byte-exact (maximum error 2.220446049250313e-16).
Evidence: link-floor-parity.json. This remains a strict parity blocker, not accepted
numerical equivalence. No remote machine was used.

Native result serialization now supports the original locomotion NPZ fields,
Unicode joint names, scalar metadata, recursive absolute-path rejection and
upstream reload. External 37-frame serialization fixture compares every array's
shape, dtype and bytes exactly, including meta_json spacing/ASCII escaping.
This is serialization parity only, not a 37-frame retarget benchmark. See
result-parity.json. Config loader integration passes its CTest; four upstream
locomotion configs were compared by the implementation agent.

A new external differential probe of QP assembly found unresolved arithmetic
mismatches (assembly-parity.json): 3x6, 35x90 and 35x130 weighted systems have
5, 24 and 27 differing scalars respectively. Native DAS exactness with supplied
QP matrices does not imply assembled pipeline exactness. This needs separate
reduction-order diagnosis before complete-motion acceptance.

Connected a native target-frame engine (engine.hpp/cpp): robot FK/Jacobians,
frame tasks, optional no-slip, limits, body floor and capsules into QP assembly,
first-frame convergence and sequential substeps. A three-frame stationary G1
smoke test passes. This input boundary requires already-preprocessed targets;
it is not a raw SOMA/SMPL-X/LAFAN frontend and is not end-to-end acceptance.
Floor rows precede collision rows as in upstream engine.py. Remaining sphere
floor and alternate collision branches must be integrated before public CLI.

Independent source review identified and fixed engine defaults: derive initial
convergence dt from maximum active gain; fill zero acceleration weights for
unsmoothed execution; missing contact uses zero weights; unspecified plant sigma
inherits no-slip sigma. Result loading now numerically converts float32/int64/
big-endian values, verified against upstream on five dtype cases (including int64
fps). Prepared pose smoothing/stance/target/root-velocity wiring added, but its
quaternion conversion and combined arithmetic still require external parity.
Prepared SOMA loader integrated; random FK remains non-exact and matrix/identity
branches explicitly report unimplemented. These limitations are not hidden.

Dexterous migration started with recursive per-link sample clusters and feasible
boxes/segment parameters. Cluster output matches the source function exactly
on 1/31/255-point external fixtures. Hand SQP objective, analytic rows, rescue,
polish and HOI cascade remain absent; these primitives are not a hand retargeter.

Prepared SOMA random fixture now passes 100 frames / 7700 joint transforms
byte-for-byte in an integrated CTest. Human poses orthogonal matrix conversion
has a 1000-matrix SciPy external exact probe; nonorthogonal projection is pending.
A development pipeline replay now connects prepared SOMA -> human preprocessing
-> G1 configured constraints -> sequential solve -> native NPZ. It executes the
100-frame synthetic fixture, but output is marked development-unvalidated.
Original end-to-end replay is being run separately; no full-motion equivalence
or speed claim follows from successful execution.

Gaussian pose smoothing strict drift isolated and fixed: SciPy ni_filters.c
accumulates symmetric taps from the outer radius inward and the local wheel
contracts each multiply/add. Explicit scoped FMA plus matching tap order makes
all nine external 1/3/100-frame position/rotation combinations byte-exact.
Evidence: smoothing-parity.json. Kernel formula/tolerances remain unchanged.

First full 100-frame synthetic pipeline comparison ran against original EMR:
max q difference 2.892130979148533e-13, not byte-exact. Checkpoint replay localizes
existing differences before solve (targets/initial state/rows/assembly), so this
is explicitly failed acceptance. Gaussian filtering has since been fixed exactly;
arm reconstruction still differs (100 random arm samples max 3.8858e-15).
An attempted generic einsum/FMA replacement worsened arm equality and was reverted.
Geometry pair identities match all 545 G1 capsule pairs; zero-pose margins still
have 1.56e-17 arithmetic differences. See pipeline-checkpoint-parity.json and
geometry-assets-parity.json. No complete real-motion comparison yet.

Arm follow-up: source NumPy einsum uses distinct arithmetic for transposed
per-frame vectors and shared rest directions. A direct ctypes FMA probe isolated
both orders; scoped replacements reduced the 100-case difference to 203 scalar
values, max 1.1102230246251565e-16. Still failing strict acceptance; no general
FMA compiler switch was introduced. Current full CTest: 48 total, 46 pass,
remaining two are untouched ElastiQP upstream failures on this host.

Arm intermediates (rest directions, u/v, own, plane, hinge, reconstructed frames)
were verified exact against original NumPy. Remaining difference came entirely
from C-order frame @ F-order rest.T: local NumPy uses FMA for two output rows,
noncontracted scalar arithmetic for its final row. Matching this pinned kernel
layout makes the 100-case no-reference arm fixture exact. This is a local
architecture-specific compatibility path, not a universal NumPy guarantee.
Reference-calibration branch and full pipeline still require acceptance.

Preprocessing checkpoint now passes all target positions, rotations, contact
weights and root velocities for the 100-frame synthetic source. Important process
correction: root velocity is computed by upstream NumPy/SciPy root_targets, not
by reusing the fused JAX preprocess result; both paths now remain distinct.
Initial-state / QP and complete trajectory acceptance remain pending.

## Local continuation: matrix input, compiled context and hand controller

- Added frozen integrated batched target regression (100 x 173 doubles), exact.
- Added prepared orthogonal matrix SOMA input through the source's rotvec
  intermediate; 100 frames / 7700 transforms exact, original rotvec test retained.
- Reviewed actual offline HLO: standalone initial_q uses different root fusion;
  deliberately did not patch production initialization to that diagnostic context.
- Added native dexterous convergence/rescue controller and scheduling helpers,
  with scoped tests. Analytic hand rows and full pipeline are still missing.
- Build audit split EMR CMake registration, added platform linker handling,
  capabilities reporting and strict full-UMR configuration acceptance switch.
- Full current tests: 53 total, 51 pass, same two upstream ElastiQP failures.
- Refreshed synthetic full trajectory: max absolute q difference
  2.5174307083375425e-13, 3039 unequal scalars. NOT accepted.
- Original UMR full pipeline dependency closure still blocked by missing pinned
  OpenBLAS ILP64 and unported ATen platform assumptions. No remote execution.
