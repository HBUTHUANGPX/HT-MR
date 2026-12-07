# Design and implementation review

## Decisions upheld
- Separate native EMR/ElastiQP from UMR/Clarabel: objectives and state machines differ.
- Preserve source-defined quaternion-vector residual, full-dt substeps, elastic
  limits, explicit dual warm starts and the post-tight-solve relaxation.
- Keep original reference repositories external; Python source is absent from HT-MR.
- Local macOS evidence only; older Linux UMR reports are not current acceptance.

## Findings and action
- Global no-contraction policy introduced QP drift against original macOS FFI.
  Fixed by scoped ElastiQP contraction policy. 12 original JAX cases now exact.
- ElastiQP tests solvers/bcl_creep also fail from the untouched source distribution
  on this host. Retained as failing, recorded separately; no solver modifications.
- Rotation and FK numerical differences remain. Blocking strict acceptance.
- Analytic Jacobian finite differences do not prove source arithmetic equality.
- Full native model/data/CLI integration and dexterous/HOI remain incomplete.
- Existing UMR CMake is still too monolithic; only initial ownership cleanup has
  been performed. Comprehensive source grouping is not complete.
- No complete-motion benchmark can be reported from component/synthetic fixtures.

## Next acceptance order
1. Expand exact QP fixtures and align JAX FK/rotation arithmetic.
2. Finish all locomotion constraints, input/config pipeline and full G1 comparison.
3. Port dexterous and HOI stages against fixed original checkpoints.
4. Complete native data import/export, independent pipeline workers and structure.
5. Run full UMR regression plus all EMR trajectories and final source review.

## Expanded numerical review
The initially exact four-pose FK fixture did not generalize to 100 random base
orientations. Keep the 100-case result as the acceptance source, not the smaller
success. Global contraction on FK was tested and rejected: it worsened exact-case
count. Additional contact/smoothing/arm modules have only invariant checks and
must not be treated as full source parity.

## Follow-up verification and independent review
- Frozen 100-pose FK origin fixture now passes all 655400 double comparisons;
  standalone SLEEF rotation fixtures pass. Earlier failure statements above are
  historical; nonzero-point/fused-row arithmetic is still unresolved.
- Independent review found five process/IO mismatches: convergence dt, missing
  contact, inherited plant sigma, empty smoothing weights and integer fps reads.
  Fixed in engine/no_slip/result and added native or external regression checks.
- Original result NPZ arrays match the native save/reload fixture byte-for-byte;
  mixed dtype inputs also convert correctly in five external cases. Archive zip
  metadata itself is not asserted byte-identical.
- QP assembly remains non-exact even though supplied-QP solve fixtures pass.
  Do not count stationary target-engine tests as full-motion validation.

## Compiled-context caveat
A batched jit(vmap(preprocess)) can be byte-exact while the scalar fused
initial_q(preprocess(...)) has a different rounding path (observed one z value,
5.55e-17). Acceptance must compare the original actual scan/convergence program,
not assume independently jitted checkpoints predict its arithmetic. This is a
remaining blocker, not justification to change upstream or tolerance.
