# Narrow weighted-c and tiny-Gram profile — 2026-12-04

The remaining checkpoint gaps are repaired within the opt-in
`HTMR_EMR_XLA_AVX_GEMM` profile. There is no Python in production or native tests,
no tolerance, no modified existing golden values, and no QP-data-dependent
arithmetic dispatch. The Eigen runtime Gram branch and default assembly policy
are preserved. `default-policy.sha256` records identical preprocessed default
assembly before/after this work.

## Changes

- `assembly.cpp`: ordered FMA for tiny/naive Gram; elemental vector-dot profile
  for single-column Gram; scalar/rank-one diagonal fusion; weighted-c helper.
- `xla_small_dot.hpp`: source/LLVM-derived scalar unroll, vector interleave,
  outer/inner unroll, signed FMA-chain and epilogue schedules.
- `CMakeLists.txt`: six profile-gated native CTests (five original-QP fixtures
  and the 80-case standalone weighted-vector fixture).
- `fixtures/small-kernels/replay.cpp`: bitwise native comparison of original
  P/c/cost, strict fixture parsing, nonzero return on mismatch.
- New golden fixtures and this evidence directory.

No vendor, root CMake, solver, UMR, public API, integration, or main-build edits
were made in this task. Other agents' edits to step.cpp/step.hpp are not ours.

## Source and lowering evidence

Pinned XLA: `3cc8846c10052cc1c32c4db87866eac4e4cdbccd`.
Pinned LLVM: `d3081aafc47eccba242ffc3cc43ecfcb545a51bb`.

1. [XLA dot emitter](https://github.com/openxla/xla/blob/3cc8846c10052cc1c32c4db87866eac4e4cdbccd/xla/service/cpu/dot_op_emitter.cc):
   tiny matrix contractions use EmitNaiveLlvmIrGemm, with ordered multiply/add;
   tiled small Gram uses ordered MulAdd. Single-output dots instead fuse their
   producers into an elemental vector-dot kernel.
2. [LLVM LoopUnrollPass](https://github.com/llvm/llvm-project/blob/d3081aafc47eccba242ffc3cc43ecfcb545a51bb/llvm/lib/Transforms/Scalar/LoopUnrollPass.cpp):
   O3 threshold 300, back-edge cost 2, and loop-size times trip-count estimate.
   Saved early-unroll IR shows the output loop unrolled before vectorization.
   Scalar body costs specialize to square / contiguous weighted / strided
   weighted dots; the outer-loop cost is 16. The vector profile accounts for
   contiguous operations, strided shuffle spans and scalarized gathers.
3. [LLVM VectorUtils](https://github.com/llvm/llvm-project/blob/d3081aafc47eccba242ffc3cc43ecfcb545a51bb/llvm/lib/Analysis/VectorUtils.cpp):
   max interleave group factor 8; strided groups can require a scalar epilogue.
4. [LLVM LoopVectorize](https://github.com/llvm/llvm-project/blob/d3081aafc47eccba242ffc3cc43ecfcb545a51bb/llvm/lib/Transforms/Vectorize/LoopVectorize.cpp):
   selectInterleaveCount subtracts the required scalar iteration, computes
   power-of-two lower/upper factors, and selects the larger only for equal
   remainder. selectEpilogueVectorizationFactor uses TC modulo VF*IC, rather
   than the adjusted trip count; a zero remainder disables the vector epilogue.
   isMoreProfitable counts vector iterations plus scalar remainder, retaining
   the earlier/smaller width on a tie. This determines the short-tail schedule.
5. [X86 TTI](https://github.com/llvm/llvm-project/blob/d3081aafc47eccba242ffc3cc43ecfcb545a51bb/llvm/lib/Target/X86/X86TargetTransformInfo.cpp):
   code-size costs, shuffle legalization, and single/two-source permutations
   determine the bounded emitted-loop profile. The helper is a specialization
   for this emitter/target, not a replacement for LLVM's complete cost model.
6. [LLVM DAGCombiner](https://github.com/llvm/llvm-project/blob/d3081aafc47eccba242ffc3cc43ecfcb545a51bb/llvm/lib/CodeGen/SelectionDAG/DAGCombiner.cpp):
   visitFADDForFMACombine folds the first of two products and splices terminal
   multiplies into FMA chains. Materialized negation permits cross-group
   splicing; fully unrolled output kernels fold negation into FNMSUB and retain
   separate groups. Saved original 32x16 disassembly shows that distinction.
7. Unit contraction decomposes to multiply (preserving negative zero), and the
   scalar rank-one final fusion contains two FMAs. The saved 1x1 disassembly
   and separate failing edge fixture establish those changes.

`llvm/` contains representative original objects disassembled to text, early
unroll pass output and a 432-shape loop-structure classification. Full original
IR/object dumps, downloaded pinned sources, scripts and intermediate models
remain outside checkout in `/home/ubuntu/HPX_LOCO_2/htmr-oracle/assembly-small/`.
Their relevant hashes are in `oracle-and-source.sha256`. No shape lookup table
or recorded expected result is used by production.

## Independent goldens and results

Oracle calls the installed original `frax.ik.solver.DiffIKSolver._qp` with a task
whose linearize method returns the supplied J/desired/weight arrays. This is the
unmodified source branch, with per-variable regularization, damping=0.17 and
empty constraint/equality rows. JAX 0.9.1 x64, NumPy 2.5.5, single-thread Eigen
CPU dispatch. The native reader calls actual `assemble`; it does not reproduce
its implementation to calculate expectations.

| Fixture | Cases | P values | c values | Cost values | Differences |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original checkpoint | 136 | 43928 | 1700 | 136 | 0 |
| Fresh | 256 | 252544 | 7680 | 256 | 0 |
| Broad | 648 | 132435 | 7209 | 648 | 0 |
| Narrow | 432 | 194472 | 7992 | 432 | 0 |
| Edge / scalar | 58 | 8772 | 360 | 58 | 0 |
| Independent random-shape holdout | 191 | 80329 | 3121 | 191 | 0 |

Total: **1721 cases, 742263 doubles, zero bitwise differences**. The five native
CTest fixtures contain 1530 cases / 658622 doubles; the independent holdout is
external, with its absolute path and hash recorded. Standalone weighted-c adds
80 cases / 2800 exact values. Existing long-row vector (14 cases / 459 values),
Gram (18 cases / 16876 values), and recorded cost tests pass unchanged.

Coverage: rows 0..65, compiler boundaries through 512/513, all widths 1..36 at
selected boundaries, wider 41-column cases, separate seeds 936047 / 54763 /
91937 / 710093 / 41435, empty rows, all-zero inputs, signed-zero output,
dyadic cancellation, and 32 independent scalar rank-one cases. Random holdout
shapes range through 289 rows and 41 columns. No full trajectory was rerun.

Red evidence is retained: the checkpoint executable has P/c/cost differences
1208/140/0 on 136 cases. The pre-edge fix has 4 scalar P differences and 2 signed
zero c differences. No failing expectation was normalized or replaced.

## Exact commands

From `/home/ubuntu/HPX_LOCO_2/HT-MR`, using the existing separate Release build
with the XLA profile ON and body-model/HOI optional features OFF:

```sh
cmake --build /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend --target htmr-test-emr-small-assembly-reference htmr-test-emr-vector-reference htmr-test-emr-gram-reference htmr-test-emr-cost-reference -j2
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend -R 'emr.qp_(small_original|short_weighted|weighted_vector|gram|cost)' -V
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend/native/emr/diffik/htmr-test-emr-small-assembly-reference /home/ubuntu/HPX_LOCO_2/htmr-oracle/assembly-small/holdout/full.bin
cmake --build /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend -j2
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend --output-on-failure -j2
```

Local selected CTests: **9/9 pass**. The attempted all-target build fails outside
this scope in locomotion/engine.cpp because forward_with_root_quaternion and
integrate_quaternion_base_context declarations were absent during concurrent
integration work. Full CTest on the available binaries: **91/116 pass**, 25
failures/not-run, all named in `full-ctest.txt`. Missing binaries and stale
unrelated binaries after that build failure limit this full-suite result; it
is not a clean project build or a project acceptance claim.

## Limits

This is the pinned Linux CPU lowering profile, with preferred vector width 256
on the oracle host (including its target shuffle cost model). It is not a
universal arithmetic contract for other JAX/LLVM versions, CPU targets, fusion
contexts, nonfinite/overflow inputs or arbitrary dimensions. Constraints and
whole-QP fusion context are covered by other agents; this suite establishes
assembly parity at identical input rows. Whole integration and trajectory
acceptance remain separate work.
