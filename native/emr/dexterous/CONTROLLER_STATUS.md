# Dexterous controller status

Source: pinned EMR tasks/dexterous/solver.py make_engine.converge, solve_qp,
and the rescue scan in step. Local C++ port in converge.cpp.

Implemented: elastic QP bounds intersected with trust radius, clipping the
returned velocity, predicted reduction, strict merit acceptance, acceptance-only
relinearization, warm state propagation within convergence, radius updates,
next-QP-before-termination behavior, relative stopping, and the original rescue
order. Both rescue attempts are conditioned on the first attempt's violation;
a successful first rescue does not cancel the initializer rescue. Encoded
iteration counts accumulate only for winning rescues, matching the source.

Tests exercise accepted convergence, all-rejected radius termination, zero
iteration initialization and rescue ordering/counter behavior using a scalar
quadratic and the actual native DAS backend. They are controller tests, NOT an
external full-hand differential fixture. No full-hand parity claim is made.

Missing: FastModel selection/analytic residual and hard rows, prepared reference
and state assembly, object geometry and hand data preparation, filter/polish,
windowed and two-hand orchestration, final result/diagnostic export. The callback
API exposes these dependencies rather than silently replacing them.

schedule.cpp ports prior_scale, follow_cap, free_weight, contact_joint_weight
and plane_bucket. Nearest anchor distance is evaluated with sorted anchor indices
instead of the dense distance temporary; integer distances and divisions are
unchanged. Tests cover no-anchor behavior, threshold boundaries and bucket edges.
These scheduling helpers do not establish end-to-end hand parity.

External schedule differential now passes byte-exact for 1, 31, 255 and 1000
frames (1/5/8/3 pads), including no contact and zero/negative ramp cases. Oracle
executes the pinned original NumPy helper bodies unchanged; report is
`docs/design/dexterous-schedule-parity.json`. This validates scheduling only.
