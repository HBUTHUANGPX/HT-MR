# Isolated CUDA QDLDL experiment

The experiment runs with the SHA-256-pinned Clarabel 0.11.1 source extracted into a new directory. The normal runtime and Cargo registry remain untouched. The staging script verifies every upstream archive file against the local source before adding diagnostic hooks. The stand-alone replay and optional runtime callback execute without Python. Python prepares and compares the frozen QP test cases offline.

The CUDA kernel assigns one serial thread to each independent job. Backsolve uses the original RHS permutation, forward substitution, combined diagonal and backward substitution, and inverse permutation in the same order as QDLDL. The residual kernel uses the original symmetric CSC traversal and update order. The numerical factorization kernel consumes the CPU-derived elimination tree, reordered CSC matrix, symbolic column counts and regularization settings. It reproduces the numeric fill traversal and IEEE binary64 add, subtract, multiply and divide. Compiler contraction is disabled. Numeric factorization emits CSC indices and values, diagonal and reciprocal, status, positive inertia and dynamic-regularization count. An unsuccessful factorization is compared by status because partial factors are unusable.

The shadow mode observes the actual factor arrays and RHS from every backsolve, the actual unregularized KKT and candidate solution from every residual computation, and the actual ordered input matrix for each numeric factorization. It checks GPU results in batches of up to 64 jobs while Clarabel consumes the genuine CPU results. In direct replacement mode Clarabel consumes the GPU results, with one synchronous GPU job per call. This establishes solver-level numerical equivalence only when the full QP replay passes. The diagnostic uses retained pinned host and device staging, but transfers factors and other operands on each request.

## Evidence on RTX 4060

The frozen corpus SHA-256 is `325727b5379aea1c8f78107e4cfa93b90f99225683527d64096fa82c8508efd2`. All 3,964 replay cases dispatched to QDLDL, including the five deterministic cases added by the parity harness. Every final QP status, iteration count, primal/dual/slack vector, objective and reported residual matched the Python oracle.

| Shadow check | Calls | Compared words | Differences |
| --- | ---: | ---: | ---: |
| QDLDL backsolve | 309,916 | 75,178,343 | 0 |
| Iterative-refinement residual | 309,916 | 75,178,343 | 0 |
| Numeric factorization | 53,535 | 233,041,931 | 0 |

The native C ABI callback test installed one thread-local callback per worker and ran four distinct QPs concurrently. All four exactly matched the isolated CPU runtime. The CUDA worker processed 170 actual backsolve callbacks in 48 launches, with four requests in the widest batch in that run. Batching size and launch count depend on request arrival. See `qdldl_callback_test.cpp`.

The callback offloads backsolves only. Callback callers stay blocked until their borrowed arrays and output are safe to release, and unrelated QP states never share factors or outputs. Symbolic ordering, numeric factorization, refinement control and residual, cone updates, and inner-point control remain on CPU in this callback mode. The replay can additionally exercise CUDA residual and numeric factorization. Neither mode migrates the complete solver into device-resident state. CPU-side stopping conditions, solver status and iteration ordering come from Clarabel. This is an isolated correctness experiment without timing or default solver changes.

## Build and replay

Paths below are relative to the HT_UMR checkout except for dependencies and the selected staging directories. Build the offline NVRTC helper as described in [Native CUDA normal Jacobian](gpu_native_implementation_notes.md). Set `CARGO_HOME` and `RUSTUP_HOME` for the existing Rust toolchain as needed.

```sh
exp=native/clarabel_runtime/experiments
output=/absolute/new/qdldl-factor-probe
gpu=/absolute/existing/qdldl-gpu-artifacts
registry=index.crates.io-1949cf8c6b5b557f
python3 "$exp/prepare_gpu_qdldl.py" \
  --clarabel-source "$CARGO_HOME/registry/src/$registry/clarabel-0.11.1" \
  --clarabel-archive "$CARGO_HOME/registry/cache/$registry/clarabel-0.11.1.crate" \
  --out "$output"
./build_cubin native/cuda/qdldl_solve.cu sm_89 "$gpu/qdldl_solve.cubin"
c++ -O2 -std=c++20 -Wall -Wextra -fPIC -shared -I/usr/local/cuda-11.7/include \
  "$exp/qdldl_probe.cpp" -lcuda -o "$gpu/libumr_qdldl_probe.so"
RUSTFLAGS="-L native=$gpu -l dylib=umr_qdldl_probe" \
  cargo build --offline --release --manifest-path "$output/replay/Cargo.toml" \
  --target-dir "$output/target"
LD_LIBRARY_PATH="$gpu" UMR_GPU_QDLDL_CUBIN="$gpu/qdldl_solve.cubin" \
  UMR_GPU_QDLDL_FACTOR=1 OPENBLAS_NUM_THREADS=1 \
  python3 scripts/benchmarks/native_workflow/check_solver.py \
  "$output/target/release/umr-clarabel-runtime" qdldl_factor_audit.json /trusted/qps.pkl
```

Add `UMR_GPU_QDLDL_REPLACE=1` for whole-corpus replacement of the audited primitives. Omit `UMR_GPU_QDLDL_FACTOR` for backsolve and residual only. With the C ABI callback, leave those diagnostic environment settings unset and link the application with the staged `libumr_clarabel_runtime.so` and `libumr_qdldl_probe.so`. Build `qdldl_coordinator.cpp` into the application, instantiate a coordinator once, and create `QdldlCallbackScope` on each worker once for the lifetime of its solver calls. The Rust callback symbol is exclusive to the staged runtime. A callback or GPU failure returns a solver error with no silent CPU fallback.

Logs and artifacts are staged on the RTX 4060 host under `/home/sunteng/HPXLoco_ht/gpu_parallel_20261203`, including `qdldl_factor_audit.log`, `qdldl_factor_audit.json`, `qdldl_factor_probe/provenance.json`, and `factor_artifacts/`.

For backsolve plus residual, live replacement passed all 3,964 cases and preserved every final QP field across 619,832 GPU launches. Its output is `qdldl_replace.json` and `qdldl_replace.log`.

| Verified all-stage shadow artifact | SHA-256 |
| --- | --- |
| Staged Clarabel provenance | `b3615953c833deaaf25a45e810dc3e6047ab551ee790adec8daddc620cb43c1d` |
| CUDA CUBIN, sm_89 | `cef842a5abb0cfb2cb0f91c73ac69ca8dd452632a5dd4214da5d95ed0b3a1eed` |
| Native probe shared library | `33029be6b17dc756e239a5a965219f00d5189e0456f3ab18b47c6d80627b5d4e` |
| Native replay executable | `19dec5c42dd60e9204e93887152664846af4ede7532d265e4424e9f735b2279f` |

Set `UMR_GPU_QDLDL_TRACE=/absolute/path.bin` in a shadow run to preserve a batch of observed ordered KKT matrices, factor arrays, RHS and expected/GPU intermediate values. Choose its zero-based CUDA batch via `UMR_GPU_QDLDL_TRACE_BATCH` (default 0). The binary starts with eight ASCII bytes `UMRQDL01` followed by three little-endian uint64 counts for jobs, arena words and CPU reference words. It then stores 14 uint64 words per job, the input arena, the packed CPU references, and the post-kernel arena. Descriptor entries address arena words. The kernel and native probe contain the field layouts. A five-QP smoke run verified that one captured batch contains all three operation kinds and has the expected binary length.

At batch 6 of the frozen corpus, the retained trace contains 29 backsolves, 30 refinement residuals, and five numeric factorizations for order-253 KKT systems. An independent decoder matched all 38,192 retained CPU result words against the GPU arena. The 6 MiB file is `trace_artifacts/qdldl_frozen_batch6.bin` with SHA-256 `7d2f5dd2d81e08b725c9cd72b0a4def896cc4d32d149a2953f85d53f78ae66e4`. The trace-enabled probe shared library SHA-256 is `4866a00bfd79ef0ab2e7ff69fcae10f48d3ccd9260ae9513b08d2585a9a8fcc5`. It repeated the full shadow gate with the same counts and zero differences.

Live replacement of all three v1 primitives also passed all 3,964 cases. The native solver used 673,367 CUDA launches, including 53,535 numeric factorizations, 309,916 backsolves, and 309,916 residuals. All cases returned Solved in 5–21 iterations. The retained complete per-case output is `qdldl_factor_replace_case_outputs.json` with SHA-256 `e3607ff47e030c406f7e3853c3381b4e72686426c57fc44292554794a9bfc4df`. The smaller `qdldl_factor_replace_case_metadata.json` retains status, iteration count, and both residual bit patterns for every case.

## Output-only transfer version

The current CUDA ABI uses a separate contiguous device output region. The v2 shim transfers only that region from GPU to host and copies the corresponding pinned slices directly into the caller's arrays. The callback coordinator blocks on stack-owned requests, avoiding the earlier per-request promise and shared pointer allocations. The input path still uploads complete factor arrays for each backsolve.

An order-253 replay batch with 64 jobs required 38,192 D2H words in v2 versus 369,606 in v1, an 89.67% transfer-size reduction for this recorded batch. All 38,192 retained results matched. The versioned trace has the magic `UMRQDL02` and four 64-bit counts for jobs, input words, CPU reference words and GPU output words. Descriptor entry 8 now addresses the GPU output region. The remaining field layouts are unchanged.

The v2 runtime, probe library, CUBIN and replay logs are in `qdldl_v2_artifacts/`. The staged replay source and executable are in `qdldl_v2_probe/`. The distinct runtime library basename is `libumr_clarabel_gpu_v2.so`, and its probe dependency comes from the same directory. The v2 kernel symbol prevents mixing it with the earlier CUBIN. Set `UMR_GPU_QDLDL_PROGRESS=1` to log replay progress every 100 QPs. The four-QP native callback and the five-QP all-stage shadow and replacement gates passed with v2.

The full v2 shadow replay passed all 3,964 QPs and repeated the v1 shadow operation counts with zero GPU differences. Its trace SHA-256 is `0cc58de476f07cc7f8bef6e8fca40c74ba8a8da39719970efccec92c1ba6a0ac`. The v2 CUBIN SHA-256 is `44004ebc630fe77dda804990cdf48f85a57aa025f2cdd079357924546887d3dc`, probe library `6dcaac81a8a45faa96a5167ff7cddc59e192909a038909461eb9f56ad0fcfe98`, and renamed Rust runtime `5fb57458409062af257376ac450653fc5848391e3f4143b083704db953e3767b`. Full live replacement was qualified with v1. V2 live replacement was exercised by the five-QP smoke and four-QP backsolve callback test.

## Full trajectory diagnostic and remaining residency work

The v1 callback path completed the entire 3,945-frame dance trajectory and matched
all 12 original-Python output fields. It issued 734,443 backsolve requests and
734,443 CUDA batches (maximum batch size one). The observed pure remapping time
was 468.305486334 seconds, but other correctness experiments were active: this is
**a concurrent correctness diagnostic, not a matched performance comparison**.
The invocation count demonstrates the frequency of CPU/GPU boundaries; it does
not by itself attribute a measured fraction of total time to transfers or launch.

The isolated [v3 candidate](../native/clarabel_runtime/experiments/v3/README.md)
adds a generation-keyed device factor cache and avoids the callback RHS clone.
Its source and CPU bookkeeping mock are reproducible locally. Real CUDA synthetic
and full 3,964-QP shadow/live replacement gates now pass. Each full replay used
673,367 GPU launches, with 256,381 factor-cache hits, 53,535 misses and no bypasses.
All primitive and final QP fields were exact. Standalone v3 full-trajectory timing
remains unmeasured; it is not enabled by default. See
`native_full_evidence/parallel_execution_20261203/qdldl_v3_cuda/`.

The complete mixed task chain presently covers CPU FK, GPU normal Jacobian,
CPU QP assembly/Clarabel and the original integration/filter/export. Three
planned device-residency substeps remain unimplemented:

1. **QP assembly.** `qp_step.cpp` currently obtains `JᵀJ` and `Jᵀr` through the
   pinned OpenBLAS path, adds damping, packs the upper triangular CSC objective,
   appends soft slacks and constructs the original ordered bounds and SOCs.
   A CUDA candidate must reproduce the actual long-dot accumulation order,
   including block/tail behavior, FMA, signed zeros and zero-elision. The verified
   3-term normal Jacobian operation does not prove this larger GEMM matches.
2. **Resident inner-point solver.** Factorization/residual/backsolve kernels alone
   do not implement Clarabel's equilibration, cone scaling, predictor/corrector,
   line search, refinement loop, termination and final unscaling. These states
   and branches must be migrated in order and compared against the frozen solver.
3. **CUDA Graph and multiple streams.** Neither is implemented for the QP state
   machine. Graph capture must not force uniform iteration counts, reorder lanes,
   change convergence tests, or introduce device-wide spin barriers.

Implementation order after the current measurements: qualify v3; fuse one
DirectLDL solve plus its residual/refinement loop into one device request while
retaining each iteration and stop decision; qualify objective assembly separately;
then migrate the full IPM state machine one branch at a time. Capture intermediate
state from all 3,964 QPs, not only final solutions. Only after state residency is
correct should graph replay and stream overlap be measured as independent toggles.
A candidate that changes any required result remains an explicit experiment and
cannot enter the equivalent production performance table. Completion of the
mixed workflow must not be described as completion of these resident substeps.


The independent [v4 fused-refinement candidate](../native/clarabel_runtime/experiments/v4/README.md)
now implements the proposed DirectLDL solve/residual/refinement loop as one CUDA
request, retaining original branch/order and exposing per-round state comparison.
The native C ABI batches independent Rust calls through one shared coordinator.
Local Rust plus CPU-driver mock validation passed five QPs and both final-state
and intermediate-state one-bit rejection tests. Subsequent real CUDA tests passed
the full 3,964-QP shadow and replacement gates. Complete-eight-trajectory qualification subsequently passed, as recorded below. Outer IPM,
QP assembly and factorization are still CPU in this candidate.


RTX 4060 v4 checkpoint: real-driver synthetic tests, five-QP gates and the complete
3,964-QP shadow and live-replacement gates have now passed. Each full replay made
156,641 fused requests with exact original-Python final fields; the shadow mode
also verified each original-Rust refinement state. The native two-frame explicit
`fused-v4` driver passed all 12 fields and checked noncumulative request counters.
Full-trajectory v4 acceptance subsequently passed (see the full-trajectory section).
Those runs overlapped other correctness work and provide no formal speed comparison.


### Independent launch and host-wait controls

The v4 scalar kernel originally launches every QP in a single CUDA block. A new
compile-only `UMR_V4_SCALAR_BLOCKS` control launches one scalar thread per block,
without changing the kernel body or arithmetic. The v5 cooperative kernel instead
uses 128 threads per QP. These are separate candidates, with separate artifact
hashes and parity gates; no performance improvement has yet been established.

Both experimental probes also accept a separate compile-only
`UMR_REFINE_BLOCKING_EVENT` control (`validate_remote.py build --blocking-event`).
It records a `CU_EVENT_BLOCKING_SYNC | CU_EVENT_DISABLE_TIMING` event after D2H on
the same stream and waits before publishing outputs. The [CUDA Driver API event
contract](https://docs.nvidia.com/cuda/cuda-driver-api/cuda_driver_api/group__CUDA__EVENT.html)
permits the waiting CPU thread to block. This leaves primary-context scheduling
flags and other libraries untouched. Default builds retain stream synchronization.
Mock acceptance proves ordering/API handling only, not real blocking behavior or
performance. CUDA gates and isolated CPU-time/wall-time comparisons are required.

## V4 mixed full-trajectory acceptance

The v4 fused replacement completed all eight different G1 motions (38,793 frames)
and matched all 12 original-Python fields, with unchanged binary/runtime/library
hashes. There were 3,536,989 real fused replacement requests, 1,037,684 CUDA batches,
2,332,056 factor-cache hits, zero shadow requests and zero failures. The coordinator
lifetime peak was eight requests per batch. Its 2,768.167-second compute observation
was recorded while source preparation and other correctness work were active;
**it is not an isolated performance comparison**. This establishes the complete
mixed trajectory path for v4, not GPU residency of factorization or outer IPM.
Evidence: `native_full_evidence/parallel_execution_20261203/qdldl_v4_native_mixed8/report.json`.

## V5 real CUDA corpus acceptance

V5 passed the real RTX 4060 synthetic and five-QP shadow/replacement gates, then all 3,964 corpus QPs in both shadow and live-replacement modes. Each full mode executed 156,641 fused refinement calls. Final QP fields and the shadow intermediate-state checks were exact. The fixed-log runner completed both corpus modes in 344.294 seconds within its 600-second bound; this is concurrent correctness timing, not a matched speed comparison. Evidence is in `native_full_evidence/parallel_execution_20261203/qdldl_v5_cuda/`. V5 full native trajectories and the scalar-block/blocking-event controls have not yet passed real-CUDA full-trajectory acceptance. No default backend is changed.


The remaining V5/scalar-block/blocking-event trajectory gates are queued by
`scripts/benchmarks/native_workflow/run_gpu_tail_validation.py`. It waits on the
same machine lock and requires a completed formal matrix before loading any CUDA
artifacts. Each complete 8-motion validation has a 600-second driver budget plus
15 seconds for final report/cleanup; timeout kills the process group and remains
failed evidence. The scalar and blocking controls first run real mixed-batch
synthetic and five-QP shadow/replacement gates. The queued runner is not evidence
that these gates passed. Its configuration and initial receipt are under
`native_full_evidence/parallel_execution_20261203/gpu_tail/`.


## Bounded final trajectory decision

After the formal matrix released the hardware lock, all three final candidates
were attempted on the same complete eight-trajectory workload. V5 cooperative,
v4 scalar-block launch, and v5 blocking-event each exceeded the 600-second driver
budget plus 15-second report/cleanup allowance. Each owned process group was
terminated; artifact hashes were unchanged. The scalar and blocking controls
passed their real mixed-batch synthetic/five-QP gates before the full attempt.
The final orchestration status is complete with `all_accepted=false`.

These are **failed acceptance gates**, not completed trajectory timings. They do
not establish full-eight output parity for these variants or a speedup, and the
available evidence does not distinguish every possible cause of the timeout.
No candidate is promoted to the production backend. Earlier v4-original full-eight
parity and v5 corpus parity remain valid, separately scoped results. Evidence:
`native_full_evidence/parallel_execution_20261203/gpu_tail/progress.json` and the
per-stage fixed logs in that directory. The production GPU normal path separately
passed full8/full32; its CPU Clarabel solve is unchanged. Full GPU-resident IPM,
GPU Gram assembly and graph replay remain unimplemented research items.
