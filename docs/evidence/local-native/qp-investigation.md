# ElastiQP parity investigation

Original QP source is unchanged. Frozen 12-case CPU float64 fixture:

| build | exact x/y/z cases | iteration/status matches |
|---|---:|---:|
| native with inherited UMR `-ffp-contract=off` | 1/12 | 12/12 |
| native with original macOS FFI contraction policy | 12/12 | 12/12 |

Worst initial difference was 2.6542693376541138e-08. No tolerance, solver setting,
constraint or warm-start changes were used. The policy override is scoped to
ElastiQP on macOS and has a frozen native regression fixture.

The unmodified ElastiQP source-distribution tests also fail solvers and bcl_creep
on the local host. The unmodified test log is included. This establishes that
these failures are reproducible without HT-MR, not that they are safe to ignore.
Complete trajectory parity and other architectures remain unverified.
