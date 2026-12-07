# Small assembly checkpoint (2026-12-04)

Historical checkpoint: the gaps below are repaired by the subsequent work; see
[the final bounded profile report](README.md). Original failures are retained.

Paused at the user's real G1 backend priority. Production change is confined to
`native/emr/diffik/assembly.cpp`, inside HTMR_EMR_XLA_AVX_GEMM. Default policy is
unchanged. No existing fixture expectations were altered.

- Small tiled Gram: ordered FMA from XLA TiledSmallGemmEmitter::EmitTiledGemm,
  not Eigen's default reduction. Existing runtime Gram branch is unchanged.
- Short squared error: LLVM DAGCombiner contracts the first product into the
  rounded second product; subsequent products accumulate by FMA.
- Short weighted c: LLVM LoopVectorize power-of-two interleave selection and
  DAGCombiner FMA-chain splicing for fully unrolled inner reductions. Existing
  r>=80 loop arithmetic is unchanged.

Sources: XLA 3cc8846c10052cc1c32c4db87866eac4e4cdbccd, LLVM
 d3081aafc47eccba242ffc3cc43ecfcb545a51bb. Local source/IR/object evidence and
oracle scripts: /home/ubuntu/HPX_LOCO_2/htmr-oracle/assembly-small/.
`LoopVectorize.cpp` selectInterleaveCount; `DAGCombiner.cpp`
visitFADDForFMACombine; `tiled_dot_emitter.cc` ordered MulAdd.
Oracle calls installed original frax.ik.solver.DiffIKSolver._qp with a task
returning frozen input rows, no inequalities/equalities, x64, single-thread
Eigen dispatch. NumPy RNG seeds 936047 (136 cases) and 54763 (256 fresh cases).

Evidence (bitwise, no tolerance): original 136-case red P/c/cost mismatches
9405/391/26; current 1208/140/0. Fresh 256 cases P=252544 values, zero mismatch;
c=7680 values, 316 mismatch; cost=256 values, zero mismatch. Standalone weighted
vector: all rows 1..80, width35, 2800 values exact. Fresh widths28/35/41 exact
for every row16..64 and boundary/long cases through513.

Open limitations: width16 short c uses a different LLVM schedule (shared
positive operands fold negation into FNMADD/FNMSUB and prevent cross-group
splicing); its correct offline schedule has been reproduced but the compiler
selection condition is not yet source-derived. No dimension-specific workaround
was added. Tiny Gram (r<=3 or n<=3) remains outside the repaired tiled region.
Exploratory failing fixtures are retained explicitly, not acceptance tests.
full-weighted-vector.bin is the weighted-vector-only projection of the 136
original QPs and is consumed by the vector reference executable, not replay.cpp.

Fixture directory: native/emr/diffik/fixtures/small-kernels. The existing
htmr-test-emr-vector-reference consumes w-weighted-vector.bin with `weighted`.
`replay.cpp` consumes original-qp.bin (136) or original-qp-fresh.bin
(256); compares P,c,cost bitwise and returns nonzero on any mismatch.
Build/replay workspace: /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend.
This checkpoint does not establish full assembly or trajectory parity.
