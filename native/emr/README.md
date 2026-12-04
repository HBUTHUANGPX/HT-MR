# Native EMR — implementation in progress

Pinned upstream EMR: 67ad41c3997b810b0a6b779155f7d9dd57928074.
Pinned frax: f5e87ab59a0b82ba43095e882c1b88c9b0dacf07.
ElastiQP: 0.2.1, native upstream source retained under ../vendor/elastiqp.

- `solver`: DAS dispatch preserving explicit warm state and post-solve relaxation;
  QP text replay for differential validation.
- `diffik`: weighted row assembly, initial convergence state machine, integration.
- `kinematics`: URDF FK and analytic Jacobian component plus replay.
- `locomotion`: frame targets/tasks, elastic limits, floor/contact rows, substep state.
- `include`, `src`: common rotation, contact and preprocessing helpers.
- `tests`: native tests and externally generated reference fixtures.

No complete retargeting command is exposed yet. In particular these components
have not replaced all EMR data preparation, collision paths, dexterous SQP,
HOI stages, smoothing, evaluation or export. Strict reference mismatch tests remain
failing rather than silently accepting a numerical tolerance.

The original Python reference and development oracle environments are outside
HT-MR. This directory has no Python runtime dependency.

Additional modules now present: `config` (locomotion and hand config), `io`
(locomotion NPZ), `human` (motion container and partial prepared SOMA reader),
`dexterous` (clusters and feasible-box primitives only). Current strict passing
fixtures cover QP solves, G1 origin FK, Torch rotation primitives and NPZ fields.
QP assembly, nonzero-point fused rows and SOMA random-motion FK remain blockers.
