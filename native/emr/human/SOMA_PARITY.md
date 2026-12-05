# Prepared SOMA loading

## Current Linux extension (2026-12-04)

Linux x86_64 rotvec and matrix fixtures each match all 92400 output values.
Finite numeric input tests and external differential checks cover 21 dtype/endian
variants. Nonorthogonal positive-determinant matrices now use an explicitly
pinned native NumPy LAPACK backend: 202 matrix/quaternion cases and a seven-frame
SOMA projection/FK case (6468 values) match bytes. The backend is required for
nonorthogonal inputs; raw identity evaluation still requires implementation.
See fixtures/linux-x86_64/README.md and the Ubuntu evidence.

## Historical implementation evidence

Implemented native NPZ loading of T-pose-relative rotvec inputs with supplied
rest joints. Preserves canonical 77 names/parents, unit conversion of translation,
rest coordinates, z/y up conversion, source metadata and converter fields.
Missing rest identity evaluation and matrix rotation input are rejected explicitly;
these are incomplete branches, not silently replaced algorithms.

External pinned original EMR/SciPy probe uses five-frame synthetic inputs:
zero rotations are byte-exact; random rotations differ in 1610 values, maximum
1.3322676295501878e-15. Strict random-motion parity is NOT accepted.
The quaternion formula follows SciPy's rotvec conversion, but exact FK matmul,
rotation conversion and einsum arithmetic still need differential isolation.
Evidence: docs/design/soma-prepared-parity.json. No complete retarget benchmark.

Integration: add soma.cpp to htmr-emr-human, link umr-storage, optionally build
soma_replay.cpp against htmr-emr-human for external differential tests.
Source metadata roots are explicit parameters; caller must supply configured
EMR data/repository roots to reproduce default discovery semantics.

Follow-up: exactness repaired on the pinned Apple AArch64 SciPy/NumPy oracle.
Scoped Clang contraction inside rotvec matches SciPy's Cython build; independent
libm sin/cos calls avoid compiler paired-call substitution. Matrix-chain products
use sequential FMA; NumPy einsum uses fma(term2, term0) + term1 on this host.
100-frame random input (7700 joints) now compares byte-exact, including positions
and rotations. A frozen NPZ + binary fixture and test_soma_reference.cpp are added.
This does not validate matrix-input or missing-identity branches, or other hosts.

2026-12-03 continuation: prepared orthogonal matrix input is implemented through
SciPy-equivalent matrix-to-quaternion, canonical axis-angle and then the original
rotvec FK path. The matrix-to-rotvec vector norm follows y², FMA x², FMA z² on the
pinned local oracle, rather than a left-to-right vector sum. The frozen matrix
fixture covers 100 frames / 7700 joints and compares all output position and
rotation doubles bitwise. External generator: freeze_soma_matrix.py; input is
soma-random converted with the pinned SciPy Rotation.from_rotvec().as_matrix().
Nonorthogonal matrices still reject explicitly because SVD projection is not yet
ported. Identity evaluation without prepared rest joints remains unimplemented.
Additional external matrix probe (soma_matrix_extended.py) uses 7700 uniform
random rotations, identity and tiny/near-pi/2pi axis rotations; all global FK
outputs compare byte-exact. The temporary broad fixture is outside the product.

## Ubuntu exact-test root cause (2026-12-04)

The unqualified `emr.soma_exact_reference` and
`emr.soma_matrix_exact_reference` tests compare Ubuntu output to the historical
Apple AArch64/SciPy goldens. They fail due to platform floating-point profile
differences, not an Ubuntu SOMA regression. Against the unchanged original
EMR 67ad41c oracle (NumPy 2.5.5 / SciPy 1.18.1), Ubuntu native and the dedicated
`fixtures/linux-x86_64` goldens each match all 92,400 values for both inputs
bit-for-bit. The historical goldens differ from that Linux oracle in 11,039
random-input values and 27,380 matrix-input values (maximum absolute difference
1.7763568394002505e-15). No tolerance was changed and no golden was replaced.
Keep the historical and Linux platform paths; generic test registration needs
platform scoping by the main integration owner. Detailed hashes and evidence:
`docs/evidence/ubuntu-20261204/soma-platform-root-cause.md` and
`soma-platform-comparison.json`.
