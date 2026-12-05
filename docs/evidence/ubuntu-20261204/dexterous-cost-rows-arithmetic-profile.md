# Dexterous cost rows: frozen arithmetic-profile status (2026-12-04)

Status: **OPEN**, not byte-exact acceptance. Source is frozen for main-thread
anchors/full dexterous validation. No CMake, golden, production pipeline, or main
build directory was changed by this investigation. No commit/push.

## Stable implementation

`native/emr/dexterous/cost_rows.hpp` now exposes `ArithmeticProfile { Legacy,
EagerReference }` on the existing row and CARD functions, defaulting to Legacy.
The implementation shares formulas using `template<bool Eager>` and local
arithmetic dispatch; the temporary duplicated full implementation and dedicated
`*_eager_reference` public entry points were removed. Callers require recompilation
because the function signature includes the profile parameter.

Legacy preserves the pre-investigation Eigen expression evaluation. It is **not**
a claim of whole-JIT parity. EagerReference is explicitly marked strict parity
OPEN. The existing no-profile/`--byte-exact` test still checks Legacy and fails;
`--eager-reference` is an additional diagnostic invocation, not a substituted gate.
The explicit eager cone regression checks all 108 frozen cone doubles exactly.
No golden replacement or relaxed tolerance was made.

| Frozen repository source | SHA256 |
|---|---|
| native/emr/dexterous/cost_rows.cpp | `5be964498bf272c69639d1f60c3cff06cdc117a8739223707a7126eec93348f4` |
| native/emr/dexterous/cost_rows.hpp | `7a23bee0c1ef26936fb9cebda32be09737d795395ae207b8bebe245d62935421` |
| native/emr/dexterous/test_cost_rows_reference.cpp | `a65f4bbba3dbbe04ee6973951c232616c96233cf8d7b0bb05cc6ee19232a8236` |

During the initial duplicate-implementation edit the source was briefly invalid
and interfered with main's concurrent build. Subsequent publication used staged,
compiled files and atomic per-file replacement. No further source writes are
planned during main's validation window.

## Reproducible evidence and commands

Absolute evidence root:
`/home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-cost-regression/evidence/`.
This is outside the repository. Independent oracle Python remains outside HT-MR.

- `cost_rows.before.cpp`: original production snapshot, SHA256
  `fa65359be0fd8b8ebbcacc3222e7f7fc51a03a80ef99f13fc36f9f3d089d7790`.
- `cost_rows.pre-isolation.cpp`: intermediate global eager implementation,
  SHA256 `d452a0e35cbf1dcca762759259f32f36d6378d2fe4b7d2120cce66ac34163fd4`;
  this is **not** the published production implementation.
- `cost_rows.profile-final.cpp`, `cost_rows.profile-final.hpp`,
  `test_cost_rows_reference.profile-final.cpp`: frozen copies of the table above.
- `verify-frozen.sh`: full independent compile/link/test commands, SHA256
  `f0cfb59b66dca9972480f4e6994ae63c32f11dac6bd71fa2db11170e9eb79f3c`.
- `verify-frozen.command.log`: statuses and summaries, SHA256
  `6d6fd4b98fa12369d3283a558b8c5742233b2709dcf7b14efd692e4a2e2d2ff3`.
- `frozen-reference`: tested binary, SHA256
  `76704aee32bdc89e0bb3c649ce9a5dc36f823c819184d7ea0cab74e79164755f`.
- `frozen-hand`: tested independent hand binary, SHA256
  `3bb0a54d8665610c3927de2f4beaff06e2e4fec3fd2015acb27c8d44e70877c7`.

Run:

```sh
bash /home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-cost-regression/evidence/verify-frozen.sh
```

This script prints each strict gate's nonzero status; its own final status checks
only whether the hand log matches the pre-profile baseline. A script exit of zero
must **not** be interpreted as strict row or trajectory acceptance.

Independent compilation uses GCC, C++20, `-O3 -DNDEBUG -ffp-contract=off
-fno-fast-math`, the existing isolated geometry archive, and the Eigen sysroot.
The hand test links existing independent prepared-solver/controller/kinematics
archives through `profile-hand-bridge.cpp`, an external old-ABI adapter forwarding
to explicit Legacy. Main should rebuild all dependencies against the new header;
this local test does not stand in for that rebuild.

## Results at the frozen source hashes

| Invocation | Exit | Difference count |
|---|---|---|
| default `--byte-exact` (Legacy) | 1 | 3029 / 11560 |
| `--byte-exact --eager-reference` | 1 | 214 / 11560 |
| eager cone focused byte assertions | included above | 0 / 108 |
| independent four-frame hand, default Legacy | 1 | pose 108 / 112; metrics 12 / 24 |

Eager differences: main residual 4, main Jacobian 141, object Jacobian 9,
hard Jacobian 60. Thus the remaining 214 are **not all Jacobian values**.
Full diagnostics: `current-eager.log`; frozen summaries: `frozen-eager.log` and
`frozen-legacy.log`.

The four-frame Legacy output is identical to the pre-investigation independent
baseline (`hand-frozen-diff.log` is empty): pose max abs `3.97505e-7`, metrics max
abs `0.0550778`, selected_local 0/204 and active 0/68 differences. Logs are
`hand-original.log` and `frozen-hand.log`. Main reported the intermediate global
eager replacement worsened pose max abs to `5.13284e-7` and merit delta to
`0.0688838`; therefore that global replacement was withdrawn. No whole-solver
improvement is claimed. Main's separate full3945 q-exact result is user-reported
context, not a result established by this cost-row investigation.

## Root-cause evidence and limits

Pinned source checkout `/home/ubuntu/HPX_LOCO_2/htmr-reference-emr` is commit
`67ad41c3997b810b0a6b779155f7d9dd57928074`. The original external generator
`/tmp/htmr-cost-rows-oracle.py` has SHA256
`7ade3a22c7b288b9625a72ac22c70a12229a25e00f34223dd379835f25483d57`.
The safe replay script `replay.py` writes only `replayed.txt`; replay and untouched
repository golden both hash to
`7c4c86e5e73778a09c68cf13fe2f5cb5d43398c4d678fdaf69e3e4250c8ba438`.
This confirms the frozen Linux eager oracle is reproducible in the current
Python 3.12/JAX 0.9.1/NumPy 2.5.5 environment; it does not freeze whole-engine JIT.

1. First fixture0 main[9]: the JAX linalg.norm kernel rounds y*y then uses FMA
   for x*x and z*z before sqrt. `norm_probe.py`, `norm-hlo.txt`, and the `xla/`
   object/LLVM dumps capture it. The norm object hash is
   `a92bf65982f30e84fd0d4a73fb8721e32149ef7c87be39cbecaee37db27b872d`.
2. Batched 3x3-by-3x9 and 3x3-by-vector eager contractions: `dot_probe.py`,
   `vector_probe.py`, `dot-xla/`, and `vector-xla/` machine code show FMA from
   positive zero. The vector kernel object hash is
   `8aa04cbc441dd708e6046031a973ba430e2986820e6f20d65a330c58dd0abb7d`.
   This supports the observed eager point/contact contraction changes at these
   shapes, **not** a universal product rule for all shapes or JIT contexts.
3. `bool_probe.py` and `object_probe.py` distinguish scalar boolean multiplication
   from broadcast mask operations and signed-zero behavior. The attempted
   blanket select rule for hard rows was rejected and reverted.
4. `contractions.py`, `classification.log`, and `contractions.asm` show the
   unbatched-palm einsum `ji,cjk->cik` uses mixed fused/unfused accumulation lanes.
   Therefore its current general eager helper is incomplete. ASM SHA256:
   `46e5cdc09a72135d252af299c5c02e61fd91db23eb6c29d32016f3ed1798b284`.
5. `chart-jaxpr.txt` records the original `jax.jacfwd` primitive sequence;
   SHA256 `10f7972a8916221943c872dc26bba45f75e91ce65e82cf2ce91ed75886bb7d83`.
   The existing analytically simplified chart derivative does not preserve that
   sequence. No unverified chart rewrite was published. The exploratory
   `chart_reference.py` used an incorrect fixture token offset; its NPZ outputs
   are **not valid oracle evidence** and must not be used as goldens.

Remaining work: exact eager chart AD and shape-specific contraction provenance;
remaining collision residuals; independently establish whole-JIT arithmetic
before changing production Legacy. Neither strict gate is closed.
