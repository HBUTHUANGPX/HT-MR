# Step2A review fixes

Objective replay preserves the raw axis-angle chart for the smoothness term.
Quaternion coordinates remain the FK input, but cannot recover winding near
full turns when the principal chart falls into the small-angle branch. The
comparison kernel test covers positive and negative full turns and the first
frame (no smoothness).

`UpperGrid` deliberately differs from the original `geometry/certified.py` for
queries beyond the covered box. The Python implementation floors coordinates
and maps index `shape` into the last cell, admitting an extra cell beyond each
upper face. Native queries first check the physical box
`[origin, origin + pitch * shape]`. Outside queries return infinity (no certified
upper bound, requiring exact fallback); points on the upper face remain valid.
Tests cover the former underbound, all six faces at the next representable
outside coordinate, and cache round trips. The ceiling-expanded grid box, rather
than the original mesh box, is the valid domain.

The certified checker explicitly requests `HandMetricsPrecision::CheckerFloat32`.
This rounds robot pad points/normals and surface samples to the robot dtype,
performs joint motion and FK in float32, then promotes poses for contact metrics.
Eq.18 surface points stay float32 through the world transform and are promoted
afterward, as in `metrics.py`. Rigid pad-component offsets use float32 FK with
the reference float32 attachment tolerance; visual triangle vertices and metric
distance calculations remain double. Existing consumers default to Float64.

Bounded tests reuse the existing selection-hand and hand-metrics URDF fixtures:
one active anchor crosses the 2 mm threshold after float32 translation rounding;
another checks nearest-sample distance and normal rounding; a one-sample convex
field checks the float32 world-transform depth against a literal expected value.

The final integration build and all 84 selected CTests passed, including these
regressions. Eight CLI oracle cases passed with maximum numeric error
2.1848842179927885e-13. The CLI hand fixture has no active anchors, so full
SHARPA active-contact oracle parity at 1e-4, including discrete decisions and
platform-dependent Torch reductions, remains unverified. No Python runtime was
added to production, and no timing equivalence is claimed. See
`docs/evidence/batch2a-eval-tools-parity.json` for the acceptance scope.
