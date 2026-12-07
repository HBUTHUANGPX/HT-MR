# Remaining acceptance work

Second-review update (2026-12-04): explicit relative/absolute default configs
and byte-identical relocated assets now match the pinned whole-loop profile by
content identity, rather than whether CLI options were omitted. Fixed normalized
config/robot fingerprints and raw asset SHA256s prevent mutable repository
files from self-validating. Changed configuration/assets remain outside this
verified profile. Four geometry files (including the alternate collision set)
are conservatively treated as one identity bundle. Existing 30 Hz/shape guards
remain. The explicit-config dance3945 gate is now registered and passes; this
does not close standalone targets/sphere-collision failures or general configs.
See `docs/evidence/ubuntu-review-round2/` for red/green and full-motion evidence.

A development SMPL-X/prepared-SOMA pipeline connects native configuration,
geometry, human targets, solve and NPZ. Successful execution is not equivalence.
The latest 3945-frame run has zero differing q values across 142020 doubles,
zero differing frames and zero nonfinite values on the pinned Linux CPU profile.
The former frame-274 divergence was collision activity consuming distance-ranking
clearance rather than whole-Offline fused row clearance. The profile-specific
fix preserves standalone activity arithmetic. Evidence:
`docs/evidence/ubuntu-20261204/emr-recorded-dance3945-activity-context.json`.
Scan integration matches original objects on the recorded 24-boundary fixture.
This closes this motion's q trajectory, not all outputs or branches.
Recorded preparation, capsule rows, standalone
integration and all 44 native first-frame QPs at identical poses pass scoped
strict references. Other motion/configuration QP/warm-start arithmetic remains under audit.

- Original full-motion differential test and checkpoints at preprocessing,
  selected constraint rows, QP P/c, initialization and every integration step.
- QP assembly edge kernels, nonzero-point Jacobian signed zeros/JIT fusion,
  smoothing/arm/contact/target arithmetic under full compilation context.
- Raw SOMA identity and exact EMR LAFAN1 fitting. Native SMPL-X and nonorthogonal projection have scoped strict coverage.
- General URDF fixed-frame/mimic reduction and broader robot dimensions.
- Sphere/link-pair alternate collision modes, geometry source variants and warnings.
- Full metadata, source registry, CLI, independent batch pipelines and evaluation.
- Dexterous objective, analytic rows, SQP/rescue/filter/polish; HOI complete cascade.
- Remaining inherited UMR CPU combinations/USD full-chain, CUDA validation and final source layout cleanup; see expanded UMR acceptance report.

Passing fixtures are described in TEST_STATUS.md and module parity documents.
The 5000-frame scalar and three-frame stationary G1 tests are not motion benchmarks.
