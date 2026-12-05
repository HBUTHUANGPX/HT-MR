# Linux input and matrix projection reference

Reference: unchanged EMR `67ad41c3997b810b0a6b779155f7d9dd57928074`,
NumPy 2.5.5, SciPy 1.18.1, float64, Linux x86_64. Input/output hashes and counts
are in `provenance.json`; the standalone projection sample has `projection.json`.
External oracle scripts live in sibling `htmr-oracle` (not production code).

The random/matrix 100-frame inputs remain in the parent directory. Integer and
nonorthogonal matrix samples are seven-frame variants. `soma-projection` applies
seeded small shears to the parent matrix input and then runs the original SOMA
loader, including SciPy projection, rotvec conversion, and all joint FK.
`projection.bin` contains 202 records of nine row-major matrix values followed
by four WXYZ quaternion values, all little-endian float64. Cases cover seeded
shears, scaled identity and a positive, ill-conditioned diagonal matrix.

Projection requires `HTMR_EMR_NUMPY_LAPACK_LIBRARY` to name the original
NumPy wheel's native ILP64 OpenBLAS library (SHA256 enforced at configure time).
The implementation calls the pinned native DGESDD symbol and never executes or
imports Python. Without this explicit backend, nonorthogonal input produces an
unsupported-backend error. Orthogonal input remains available without it.

This validates these input samples only, not raw SOMA identity evaluation,
SMPL-X loading, arbitrary URDF reduction, or full retarget trajectories.
