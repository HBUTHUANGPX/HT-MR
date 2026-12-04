# Acceptance boundaries

Native component tests cover row weighting, quaternion-vector residual at pi,
centroid no-slip, stance anchors, elastic limit ordering, floor tie ordering,
segment degeneracy, full-dt substeps, first-frame acceptance, and 5000 scalar frames.
A stationary three-frame G1 target-engine smoke test connects the components;
it is not a recorded-motion parity test.

QP has a 12-case original JAX FFI exact fixture. FK origins have a frozen
100-pose native byte-comparison test. Rotation Torch fixtures pass using pinned
standalone SLEEF. Nonzero point Jacobians, complete floor rows and QP assembly
still have strict arithmetic differences. These are explicit release blockers.

Result serialization has an external original NPZ comparison, including Unicode
and metadata arrays; full-motion import, retarget and postprocess remain pending.
No fallback to UMR objectives, different limits, tolerances or solvers is allowed.
