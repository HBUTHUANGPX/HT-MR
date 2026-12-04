# Remaining acceptance work

A development prepared-SOMA pipeline now connects native configuration, geometry,
human targets, solve and NPZ. Successful execution is not source equivalence.

- Original full-motion differential test and checkpoints at preprocessing,
  selected constraint rows, QP P/c, initialization and every integration step.
- QP assembly edge kernels, nonzero-point Jacobian signed zeros/JIT fusion,
  smoothing/arm/contact/target arithmetic under full compilation context.
- Raw SOMA identity, nonorthogonal matrix projection, SMPL-X loading, exact LAFAN1 fitting.
- General URDF fixed-frame/mimic reduction and nonorthogonal SciPy SVD projection.
- Sphere/link-pair alternate collision modes, geometry source variants and warnings.
- Full metadata, source registry, CLI, independent batch pipelines and evaluation.
- Dexterous objective, analytic rows, SQP/rescue/filter/polish; HOI complete cascade.
- Full inherited UMR dependency build/regression and final source layout cleanup.

Passing fixtures are described in TEST_STATUS.md and module parity documents.
The 5000-frame scalar and three-frame stationary G1 tests are not motion benchmarks.
