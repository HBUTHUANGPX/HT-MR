# Dexterous controller status

2026-12-04 continuation: the raw mapping result now retains its extracted
contact anchors. After rebuilding `htmr-test-emr-hand-human-reference`,
`emr.dexterous_human_motion_raw_mapping` passes with explicit checks for
frame count and bitwise equality of each region's point, direction, force,
and activity. This verifies propagation through the native mapping result;
it does not establish original full-hand trajectory parity. The fresh log is
`../../../docs/evidence/ubuntu-20261204/hand-mapping-anchors-fields-validation.log`.

Source: pinned EMR tasks/dexterous/solver.py make_engine.converge, solve_qp,
and the rescue scan in step. Local C++ port in converge.cpp.

The explicit EagerReference row profile now passes all 11560 frozen eager
values in a separate native CTest. It does not replace the Legacy production
profile: the complete four-frame hand trajectory still differs under both
profiles. Independent SG filtering (1295 values) and information smoothing
(909 values) now have passing strict native gates, but remain components to
integrate into the full hand postprocessing chain.

Implemented: elastic QP bounds intersected with trust radius, clipping the
returned velocity, predicted reduction, strict merit acceptance, acceptance-only
relinearization, warm state propagation within convergence, radius updates,
next-QP-before-termination behavior, relative stopping, and the original rescue
order. Both rescue attempts are conditioned on the first attempt's violation;
a successful first rescue does not cancel the initializer rescue. Encoded
iteration counts accumulate only for winning rescues, matching the source.

Original controller tests exercise accepted convergence, all-rejected radius termination, zero
iteration initialization and rescue ordering/counter behavior using a scalar
quadratic and the actual native DAS backend. They are controller tests, NOT an
external full-hand differential fixture. See the additional real-hand raw-step
fixture below; no full-hand parity claim is made.

Prepared analytic residual/cost and hard rows are now implemented separately in
cost_rows.hpp/cpp; see COST_ROWS_STATUS.md for the input boundary, frozen Linux
reference comparisons and finite differences. The prepared_solver adapter now
wires those rows to native merit, QP assembly, bounds and retract/project, using
this controller and the real native QP backend.

hand_model and hand_sequence additionally implement native URDF FK/Jacobian,
pad/object/palm selection, and original raw per-frame carry/prior/rescue. A real
22-DoF SHARPA four-frame prepared-target trajectory runs without external FK or
selection callbacks. Discrete control results match; numerical trajectory and
original rows byte-exact CTests remain FAILED, deliberately visible.

Production geometry now derives directly from robot JSON/URDF/raw meshes, including
samples, masks, centerlines, shape operators, capsules and palm hull tests.
HumanMotion plus its raw labelled surface/contact weights now feeds native human
geometry, App. A anchor extraction, merge/fractions/style/geometric initialization,
and the raw sequence solver through `map_hand_motion`. No externally generated
robot geometry or hand-target tables are required by this entry. See
PRODUCTION_PREPARATION_STATUS.md for commands, numerical gates and the exact input
contract. Seven synthetic-human frames reach real QP/carry/rescue, not only rows.
A three-frame prepared-SOMA NPZ CLI integration test also exercises native file
dispatch, geometry derivation, human preparation and raw solve.

Latest independent build enables the original Eigen 3.3.4 solver profile. Both
shared actual-hand identical-input QP gates pass (full FFI: 1294/1294 bit-exact).
The selected run is 23/28 passed: 20/25 dexterous, two QP gates, no-Python gate.
Five strict dexterous gates remain failed; four-frame poses differ in 108/112
values (max 3.97505e-7), despite exact selection/state and matching control flow.

Missing: strict row/QP-assembly/trajectory arithmetic parity; complete real
motion/contact dataset integration; raw object/pseudo-object production;
production filter/polish, windowed and coupled two-hand orchestration.
Native SMPL-X surface extraction, flat-hand labels, and contact source preparation
now have their own implementations and registered reference gates. The expanded
main build passes the surface/contact gates, but production robot geometry and
human hand preparation still fail strict parity. These modules do not yet form
the complete source hand pipeline. See the 168-test run in
`../../../docs/evidence/ubuntu-20261204/body-full-hand-enabled-ctest.log`.
The new CLI is explicitly raw/no-object, not the complete public hand pipeline.
PREPARED_SOLVER_STATUS.md retains the older solver and identical-QP diagnostics.

schedule.cpp ports prior_scale, follow_cap, free_weight, contact_joint_weight
and plane_bucket. Nearest anchor distance is evaluated with sorted anchor indices
instead of the dense distance temporary; integer distances and divisions are
unchanged. Tests cover no-anchor behavior, threshold boundaries and bucket edges.
These scheduling helpers do not establish end-to-end hand parity.

External schedule differential now passes byte-exact for 1, 31, 255 and 1000
frames (1/5/8/3 pads), including no contact and zero/negative ramp cases. Oracle
executes the pinned original NumPy helper bodies unchanged; report is
`docs/design/dexterous-schedule-parity.json`. This validates scheduling only.
