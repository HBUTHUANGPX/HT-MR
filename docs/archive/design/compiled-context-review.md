# Review of initialization arithmetic contexts

Local investigation, 2026-12-03. Reference pins: source-pins.json.

The standalone `jax.jit(initial_q)` checkpoint is not the arithmetic program
executed by `LocomotionRetargeter.retarget(..., bucket=128)`. Comparing it directly
with native initialization is useful diagnosis but does not establish a defect
in the production initialization.

Evidence from unmodified upstream:

- `jit(preprocess)` versus `jit(vmap(preprocess))`: only root z differs in the
  100-frame synthetic fixture's first frame. Scalar is -0x1.48d1d884da916p-2;
  batched is -0x1.48d1d884da917p-2. Rotation/contact/root velocity agree.
- Standalone initial_q compiled HLO fuses root matrix-vector multiplication with
  addition of leg-scaled hips (`dot_add_fusion`, output fusion).
- The actual offline compiled `[1,128,...]` retarget program keeps the root
  matrix-vector product separate (`bitcast_dot_fusion.10`) and performs the root
  addition in `bitcast_dynamic-update-slice_fusion.495`.
- Thus changing native initialization to imitate the scalar checkpoint would
  target the wrong compilation context. No such numerical patch was made.

External reproducible scripts: `.references/oracle/initial_context.py` and
`.references/oracle/compiled_context.py`; local HLO dumps `/tmp/htmr-initial-hlo.txt`
and `/tmp/htmr-full-hlo.txt`. These paths are development evidence, not product
runtime dependencies. HLO evidence alone does not prove complete numerical
parity: actual solver/scan outputs still require matched comparisons.

A native frozen regression now verifies all 17,300 target/contact/root-velocity
values in the batched preprocessing context. This is intentionally separate
from the outstanding full-pipeline parity acceptance.
