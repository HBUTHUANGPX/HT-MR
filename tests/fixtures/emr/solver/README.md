# Actual-hand backend fixtures

Frozen original first-frame Sharpa QP from the independent JAX oracle. Input has
28 unknowns, zero equalities, 98 inequality rows, explicit zero warm start, and
1e-5 absolute convergence setting. This setting is input to the original solver,
not a comparison tolerance. Test comparisons are exact.

`hand-expected.txt`: tight iteration count, convergence, x/y/z.
`hand-full-expected.txt`: two cases, warm with kappa=1e-3 then cold with kappa=0;
each contains tight x/t/y/z_t/z, relaxed x/t/y/z_t/z, then FFI info.

Provenance, hashes, regeneration location, dependency profile and validation
limits: docs/design/ubuntu-qp-backend.md and docs/evidence/ubuntu-qp-backend/.
Expected values are from installed ElastiQP 0.2.1 JAX FFI, never native output.
