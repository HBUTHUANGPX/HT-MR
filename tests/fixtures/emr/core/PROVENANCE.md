# External reference fixtures

QP: 12 deterministic cases from NumPy default_rng(42), n=8, 0/1/2 equality
rows, 12 inequalities, alternating explicit zero warm starts, feasible and
infeasible constraints, penalty 1e6. Reference: ElastiQP 0.2.1 JAX FFI,
JAX/jaxlib 0.9.1, NumPy 2.5.5, local macOS arm64, CPU float64.
`qp-expected.txt` is 17-digit roundtrip serialization of the replay outputs
that were verified byte-equal to reference x/y/z and identical iteration/status
for all 12 cases in docs/design/qp-local-parity.json. It is not a full-motion fixture.

Rotations/segments: original EMR geometry/rotations.py and contact/_segments.py,
Torch 2.15.0 / NumPy 2.5.5, local CPU. The rotation test is intentionally failing
until all values match; segment fixture currently matches.
