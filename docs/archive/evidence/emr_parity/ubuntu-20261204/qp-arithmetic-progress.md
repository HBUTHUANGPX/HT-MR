# QP arithmetic investigation, 2026-12-04

The explicit `HTMR_EMR_XLA_AVX_GEMM=ON` profile is under verification. It is
not a declaration of whole-pipeline or arbitrary-shape equivalence.

Pinned source: OpenXLA `3cc8846c10052cc1c32c4db87866eac4e4cdbccd`, JAX 0.9.1,
Linux x86_64 single-thread CPU. `dot_op_emitter.cc` separates vector, small
LLVM and large Eigen runtime dots; `runtime/dot_lib.h` uses column-major Tensor
contraction and swaps operands/dimensions for row-major output. Native Eigen
3.4.0 is isolated in a private namespace to avoid mixing AVX and SSE template
ABIs. Only the Gram translation unit receives AVX/non-FMA compiler flags.

Observed checkpoints:

- Frozen 18 large Gram cases: original native arithmetic differed in 2409 of
  16876 values. The AVX Tensor implementation matches the first 17 cases;
  513-by-35 still differs in 1082 values. This strict test remains failing.
- Frozen six vector/matrix products: 157 of 179 values initially differed;
  ordered FMA accumulation of the negated vector now matches all 179.
- Actual first-frame FrameTask: all 2940 Jacobian and 84 weight values matched;
  15 of 84 desired velocities differed. Ordered FMA for the orientation-error
  three-term matrix dot removes those 15 differences. The frozen 84-value
  desired-velocity CTest passes.
- Actual `_qp` checkpoint using identical q/target bytes: P is now 1225/1225
  exact; c still differs in 25/35 values (max 3.637978807091713e-11), G in
  3815/13020, h in 8/372, and cost in 1/1. Separate compiled contexts can have
  different arithmetic; isolated task equality does not prove QP equality.

Commands use `build/ubuntu-emr-body`; external oracle generators and probes
are under `/home/ubuntu/HPX_LOCO_2/htmr-oracle`. Frozen input/output fixtures and
hash/provenance JSON are under `native/emr/tests/fixtures/linux-x86_64`.
Production code does not invoke those oracle scripts.

Full EMR trajectory acceptance remains open. No tolerances or disabled tests
were used to convert these discrepancies into passes.

## Fused-expression and point-offset follow-up

The independent naked-vector dot oracle was insufficient for weighted assembly:
XLA fuses the dynamic weight multiplies with the dot, then uses four four-lane
accumulators and one vector epilogue followed by scalar tails. The original
naked-dot inputs/results remain archived as `assembly-unweighted-vector.bin`.
The unit-weight assembly fixture now evaluates the actual weighted expression
with dynamically supplied ones (the inputs are unchanged); the added random-
weight fixture covers all tail residues tested at 80--87 rows. Both strict gates
pass: 20 cases, 638 values. Smaller fully unrolled 16--64-row kernels still need
a separate exact contraction schedule; this opt-in profile is not yet general.

With those changes, the actual first QP has P and c byte-exact. Preserving
negative zeros in the actuated lower-limit block also makes all JointLimits
rows exact. Linux point-Jacobian offsets require ordered FMA both for the
rotation dot and for the angular cross product; unlike the historical macOS
profile, all columns use the same cross contraction. At the controlled real
checkpoint, all 170 PointFloor G/h rows and all 112 LinkPointFloor G rows now
match. LinkPointFloor heights and capsule constraints remain under investigation.

### XLA exponential and recorded first QP

The remaining NoSlip differences came from two compiler semantics: static sigma
division becomes multiplication by its reciprocal, and XLA CPU f64 exponential
uses a rational polynomial with FMA, not libc `exp`. A separately named native
`xla_exp` now preserves that arithmetic, including underflow/overflow thresholds.
The original JAX oracle checks 10,015 inputs (10,000 seeded samples, boundary
neighbors, signed zero, infinities, and NaN); all finite/non-NaN outputs match
bitwise and NaN classification matches. The 2,516-value actual NoSlip fixture
also matches bitwise. Apache-2.0 attribution is under native/reference.

After this correction, `recorded-qp-checkpoint.json` reports zero differences
for P (1,225), c (35), G (13,020), h (372), cost (1), and every FrameTask and
NoSlip row at the recorded initial posture with identical supplied targets.
This is a checkpoint assertion, not complete trajectory acceptance: target
preparation and integration still require separate validation.

### Floating-base integration

A new independent `jax.jit(Robot.integrate)` probe uses seed 541, 1,000 random
normalized poses/velocities and time steps 0.02, 0.001, 1e-6, 0.1, and 1.0.
Before the change, 2,511 / 36,000 output doubles differed. The emitted XLA object
code showed fused position/joint updates, specific first-product choices in
quaternion multiplication and norm reductions, and reciprocal-multiply Taylor
coefficients. The native Linux implementation now spells out those contractions.
All 36,000 outputs match bitwise; the frozen integration CTest and state-machine
CTest pass. Original LLVM/object evidence remains outside the checkout at
`/tmp/htmr-integrate-xla`, with reproducible oracle script and input/output NPZ
under `/home/ubuntu/HPX_LOCO_2/htmr-oracle`.

This standalone integration result does not yet establish equivalence inside the
whole retarget init/scan compiler context or across the entire recorded motion.

### Across-frame smoothing and local collision activity

The original velocity penalty `c - lambda * v_ref` contracts into FMA on the
pinned Linux profile. A frozen 100-case/35-coordinate oracle originally showed
934 differing outputs out of 126,000 checked P/c entries; explicit FMA reduces
this to zero. Both the new strict test and existing full-dt substep test pass.
The shared augmentation helper now applies the same operation to global and
local velocity references.

For collision activity, the static `near` threshold is compiled as reciprocal
multiplication followed by FMA with 1.0. Of 10,000 seeded near-boundary samples,
3,070 differed with separate division/subtraction; all now match exactly.
The existing coordinate-mask/decay unit test also passes.
