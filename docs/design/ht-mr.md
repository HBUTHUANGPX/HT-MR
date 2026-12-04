# HT-MR native repository and faithful EMR migration

Baseline: HT_UMR 449a344689f32e5339ecd7dee1b9f6b9d73db4ca.
EMR reference: 67ad41c3997b810b0a6b779155f7d9dd57928074.
All work and validation are local. Never contact the 4060 host.

## Requirements
An independent HT-MR Git repository, with the original history retained for provenance;
no Python source, interpreter, callbacks, subprocesses or mandatory preprocessing in its
working tree or deliverable. The original HT_UMR and external EMR checkout remain
untouched reference implementations. Historical Git objects are not runtime files.
Preserve UMR behavior while restructuring; implement EMR locomotion, dexterous and HOI
from their original algorithms, not by substituting UMR objectives or solvers.
Data import, model preparation, retargeting, batch export and verification belong to
the native workflow. Keep model/configuration/license provenance.

## Approach
Retain the existing C++ runtime and Rust Clarabel for UMR. Move script-resident native
kernels into native ownership; group source by responsibilities without changing
arithmetic or public CLI compatibility. Add a top-level CMake entry and an EMR module
with separately pinned ElastiQP and frax-derived semantics. Python references and any
offline oracle tooling live outside HT-MR. Native tests consume frozen fixtures.

Rejected: merely deleting .py while leaving Python commands/dependency paths; replacing
EMR's solver with Clarabel; replacing JAX arithmetic with an approximate IK algorithm;
claiming exactness from visual similarity or small tests alone.

## Numerical contract
Same inputs, assets, configuration, ordering, initialization, contact rules, constraints,
solver options, stopping criteria, frame integration and output metadata. Compare shapes,
dtypes, discrete decisions and numerical bytes. Report maximum error as diagnostics,
never silently relax byte equality. Different CPU/compiler/XLA reduction order can block
exact acceptance; investigate and retain explicit failed gates. UMR and EMR have separate
reference baselines. Do not equate equal optimization problems with equal trajectories.

## Local host
Apple Silicon macOS. Existing UMR has Linux/CUDA-specific dependencies. Build portable
CPU components first, and explicitly track full-runtime dependencies. Do not replace
pinned numerical dependencies with Accelerate simply to make compilation succeed.

## Acceptance
1. No Python files or Python-required production commands; native-only configure/build.
2. Existing native unit and full UMR trajectory comparisons on this host.
3. EMR stage fixtures: preprocessing, FK/Jacobians, residual/QP assembly, ElastiQP,
   integration, contacts, smoothing, serialized output.
4. Full trajectories for supported locomotion, dexterous and HOI modes, plus empty,
   boundary-contact, collision, failed-solve and mixed-length batch cases.
5. Timing separates initialization/warmup from pure retargeting and export; no rendering.
6. No completion claim until implemented gates have evidence; unavailable assets are
   blockers, not passing tests. Independent source/design review before integration.
