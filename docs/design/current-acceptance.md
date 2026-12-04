# Current local acceptance

Baseline: 449a344689f32e5339ecd7dee1b9f6b9d73db4ca, independent HT-MR clone,
feat/native-emr. Original HT_UMR is untouched. No remote 4060 execution.

## Passing scoped evidence
- No Python files in repository working tree.
- Native ElastiQP DAS: 12 original JAX QP fixtures exact.
- G1 FK/origin Jacobians: 100 poses, 655400 doubles exact native fixture.
- Torch rotation primitives: independent pinned static SLEEF, exact fixtures.
- Prepared SOMA rotvec and orthogonal-matrix FK: each 100 frames / 7700 joint transforms exact fixtures.
- Integrated batched target preprocessing: 100 frames / 17300 doubles bitwise exact.
- Human orthogonal rotation matrices: 1000 SciPy quaternion conversions exact.
- Gaussian pose filtering: nine external combinations exact plus frozen CTest.
- Locomotion config: four official normalized configs equal.
- Locomotion NPZ: array shape/dtype/bytes equal in external fixture; five numeric
  input dtypes verified, including integer fps and big-endian arrays.
- Dexterous clusters: three external fixtures exact.

## Integrated but not accepted
Prepared SOMA -> configured G1 constraints -> sequential retarget -> NPZ runs
locally. Original same-input 100-frame synthetic comparison still fails exactness:
max q error 2.5174307083375425e-13, 3039 differing scalars. This is not recorded
motion, performance measurement or complete EMR acceptance. Batched target preprocessing now passes. Scalar initialization checkpoints
use a different compiled context; see compiled-context-review.md. QP assembly,
point/capsule rows and full trajectory acceptance remain outstanding.

Latest full CTest: 53 tests, 51 pass; elastiqp.solvers and elastiqp.bcl_creep fail
on both original untouched native source and local integration. Full UMR optional
workflow dependencies are not built or validated by this minimal build.
The strict UMR_REQUIRE_RETARGET_PIPELINE configure option now rejects an
incomplete build; capabilities.txt reports the enabled modules.

Dexterous trust-region convergence and rescue control now have native tests,
but exact hand rows and end-to-end hand parity are not implemented.

## Outstanding scope
Raw model identity/SMPL-X/LAFAN conversion; nonorthogonal matrix projection;
alternate collision modes; full source/output metadata and registry; dexterous
SQP and geometry/prior/filter/polish; HOI object/body/hand cascade; evaluation;
complete batch CLI; comprehensive source restructuring and original UMR regression.
No release or completion claim is justified.
