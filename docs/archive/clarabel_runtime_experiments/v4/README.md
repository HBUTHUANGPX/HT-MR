# Fused DirectLDL solve and refinement candidate (v4)

**Experimental, not enabled in production. Real CUDA, full-QP and eight full-trajectory gates pass; no matched speedup established.**

The v4 kernel handles the initial QDLDL solve, unregularized KKT residual, infinity
norm, refinement solve, prospective update, acceptance and stopping loop in one
request. One GPU thread owns one independent problem; no cross-block barriers or
cross-trajectory shared state. The v3 factor-generation cache is retained. Each
request still uploads the KKT and RHS/work inputs; only factors are cached. Numeric
factorization and the outer Clarabel IPM remain on CPU. This is not device-resident
IPM, nor does it implement GPU QP objective assembly or CUDA Graphs.

## Exact state contract

The input contains regularized LDL factors/permutation, the *unregularized* upper
CSC KKT, RHS, original `work1/work2` contents, and unchanged refinement settings.
The output includes success, swap parity, `x`, `work1`, `work2` and optional trace.
It preserves initial residual even with zero allowed iterations, NaN propagation
in `norm_inf`, separate multiply/add for tolerance, `x + dx` operand order,
`lastnorme / norme`, strict versus non-strict comparisons, and conditional buffer
swaps. Disabled refinement leaves both work arrays untouched. All GPU arithmetic
uses explicit round-to-nearest operations. No settings are relaxed.

`refine_api.h` documents trace events and word layout. Each event records the
branch, error norm, improvement ratio (or initial RHS norm), and all three arrays.
The staged original Rust implementation emits the same trace *while executing its
original loop*. Shadow mode compares every valid word, final status and swap parity;
any discrepancy raises an error. Unused trace-capacity words are not compared.
Replacement mode consumes the fused output, bypassing the CPU refinement loop.
No silent CPU fallback is allowed when the fused backend is requested. Only QDLDL
is supported; other selected LDL implementations are rejected explicitly.

## Integration and execution

`prepare_fused_refine.py` first invokes the SHA-pinned v3 staging procedure, then
applies checked single-occurrence anchors to a fresh copy. It adds a default trait
hook, implements it only for QDLDL, and intercepts the DirectLDL outer solve.
The original crate/registry, v3 directory and default runtime stay unchanged.
`v4_provenance.json` records edited source hashes.

Build `qdldl_solve.cu` with the existing offline NVRTC helper (`sm_89`, no contraction,
no FTZ), and `qdldl_probe.cpp` as a CUDA-driver shared library. Build the newly
staged Rust runtime/replay against that same library. Use a unique v4 library
basename/directory to avoid the previous mixed-library link problem.

```sh
v4=native/clarabel_runtime/experiments/v4
python3 "$v4/prepare_fused_refine.py" --clarabel-source PRISTINE_SOURCE \
  --clarabel-archive PINNED_ARCHIVE --out NEW_STAGE
# Compile CUDA/probe/Rust as in ../v3/README.md, with all paths from v4.
UMR_GPU_REFINE_CUBIN=/absolute/v4/qdldl_solve.cubin \
UMR_GPU_REFINE_MODE=shadow /absolute/v4/umr-clarabel-runtime input.json output.json
# Repeat with MODE=replace only after shadow parity succeeds.
```

Leave `UMR_GPU_QDLDL_CUBIN`, `_REPLACE`, `_FACTOR` and primitive callbacks unset:
those are independent primitive experiments and would contaminate the CPU oracle.
The staged replay prints `fused_refinement_calls`; zero work fails its gate.
The live C ABI uses one shared coordinator/context across Rust caller threads.
It batches up to `UMR_GPU_REFINE_BATCH` independent jobs (default 8, maximum 64),
with a bounded 10-microsecond collection wait. Every caller remains blocked until
its borrowed arrays are no longer in use. A failed submission permanently fails
that coordinator; no replacement CPU answer is supplied. Real multi-trajectory
batching still requires hardware validation and nonzero request/batch evidence.

## Local checks and remaining gates

The host mock executes the actual kernel body as ordinary C++. Eight branch cases
pass two mixed batches against an independent host transcription of the original
Rust operations, including repeated factor reuse. Eight concurrent C ABI calls
also match, and malformed work permanently fails the coordinator. AddressSanitizer
and UBSan pass.

A temporary local Rust 1.90 toolchain compiled the actual staged runtime. Five
QP fixtures pass original Rust, shadow and replacement comparisons for every
returned QP bit field; each fused mode executes 85 C ABI requests. Deliberately
changing one final-output bit is rejected. Separately changing only one traced
intermediate residual-norm bit (without changing final state) is also rejected.
The replay exits nonzero and publishes no result file in both negative tests.
Evidence: `docs/native_full_evidence/parallel_execution_20261203/qdldl_v4_local/`.
This validates host control flow and Rust integration, **not CUDA arithmetic or
full-corpus/trajectory parity**. No real corpus was available locally.

```sh
v4=native/clarabel_runtime/experiments/v4
c++ -std=c++20 -O1 -g -fsanitize=address,undefined -ffp-contract=off \
  -I "$v4/tests/cuda" -I "$v4" "$v4/tests/refine_mock_test.cpp" \
  "$v4/tests/cuda_mock.cpp" "$v4/qdldl_probe.cpp" -o /tmp/umr-v4-refine-mock
/tmp/umr-v4-refine-mock
```

The 3,945-frame and mixed eight-trajectory all-field parity gates have passed.
Their concurrent diagnostic timings are not matched performance evidence; adoption
still requires a demonstrated benefit. Real-device synthetic tests, five-QP and complete
3,964-QP shadow/live replacement have passed; the mock corruption tests verify
that the final-state and intermediate-state rejection gates are active. Record fused calls versus old backsolve/residual calls. A reduction
in request count or transfer bytes is not a speedup claim. The formal timing lock
must be released before any remote build, CUDA validation or benchmark.

For the Rust mock replay, build `tests/cuda_mock.cpp` plus `qdldl_probe.cpp` as a
mock shared library, link the staged Rust replay to it, and compile/run
`tests/make_fixture.rs` as a staged Cargo example to obtain the fixture JSON.
Then run `tests/check_mock_replay.py BINARY FIXTURE MOCK_LIBRARY FRESH_OUTPUT_DIR`.
The test-only `UMR_MOCK_CORRUPT` switch exists solely in the mock driver, never in
the real CUDA probe. The local toolchain/cache live entirely under `/tmp`, with
`--no-modify-path`; no global Rust setup is required by this experiment.

## Reserved RTX 4060 validation commands

Only execute after the formal timing owner releases the machine. The staged source
root is `/home/sunteng/HPXLoco_ht/native_full_20261201/native`; use a *new* output
subdirectory under `/home/sunteng/HPXLoco_ht/gpu_parallel_20261203/` for each version.
The wrapper never contacts SSH or starts remote work by itself.

```sh
export CARGO_HOME=/home/sunteng/HPXLoco_ht/lafan-adapters/umr_engineering/phase3_research/toolchain/cargo
export PATH=/home/sunteng/HPXLoco_ht/lafan-adapters/umr_engineering/phase3_research/toolchain/rustup/toolchains/stable-x86_64-unknown-linux-gnu/bin:$PATH
native=/home/sunteng/HPXLoco_ht/native_full_20261201/native
py=/home/sunteng/HPXLoco_ht/UMR/.venv/bin/python
registry=index.crates.io-1949cf8c6b5b557f
nvrtc=/home/sunteng/HPXLoco_ht/UMR/.venv/lib/python3.12/site-packages/nvidia/cu13
# Select v3 and then v4, always separate fresh directories.
version=v4
out=/home/sunteng/HPXLoco_ht/gpu_parallel_20261203/v4_fused_validation
"$py" "$native/clarabel_runtime/experiments/v4/validate_remote.py" build \
  --version "$version" --native-source "$native" --out "$out" --python "$py" \
  --clarabel-source "$CARGO_HOME/registry/src/$registry/clarabel-0.11.1" \
  --archive "$CARGO_HOME/registry/cache/$registry/clarabel-0.11.1.crate" \
  --nvrtc-dir "$nvrtc"
```

Invoke the same wrapper with `smoke` and `corpus`, supplying the current copied
`check_solver.py` through `--oracle-script` and the frozen corpus through `--corpus`.
The corpus location must be found/verified on the machine; the wrapper verifies
its known SHA-256 rather than guessing an input. The `build` phase compiles the
real driver probe and links synthetic tests against it, **excluding mock driver
sources and mock CUDA headers**. The v4 synthetic test now accepts a CUBIN path.
`smoke` runs synthetic cases then five Python-oracle QPs in shadow and replacement;
`corpus` repeats both modes for all 3,964 QPs. Every command/log and artifact hash
is retained. A failing gate stops subsequent work.

### Isolated full-trajectory driver

The v4 hook is inside the staged Clarabel runtime, so the unchanged native parallel
driver can exercise it without modifying default production linkage. Use a copied
benchmark executable and process-local ELF interposition:

```sh
LD_PRELOAD="$out/artifacts/libumr_clarabel_gpu_v4.so" \
LD_LIBRARY_PATH="$out/artifacts:${LD_LIBRARY_PATH:-}" \
UMR_GPU_REFINE_CUBIN="$out/artifacts/qdldl_solve.cubin" \
UMR_GPU_REFINE_MODE=replace UMR_GPU_REFINE_BATCH=8 \
/absolute/experimental/umr-test-fused-v4-retarget /absolute/frozen/reference_repo
```

Build the opt-in `UMR_ENABLE_GPU_FUSED_V4_EXPERIMENT=ON` target
`umr-test-fused-v4-retarget`. Its JSON request must explicitly use
`backend="fused-v4"`, matching `cubin` and `batch_size`. The driver resolves the
versioned initializer/statistics getter with `dlsym`, initializes before compute,
and takes statistics before/after **each request**, including separate warmup and
timed requests. It rejects zero requests/batches, any shadow operation, failures,
or a mismatch between replacement count and total count. A CPU-labeled request
with the fused runtime mode enabled is rejected. The `fused_v4` report contains
request/batch/cache-hit/mode/failure deltas; only maximum batch is lifetime-wide.
Do not enable the older `qp-gpu` callback simultaneously.
First run a short binding diagnostic with `LD_DEBUG=bindings`, verify the solver
C ABI resolves to the v4 library, and require nonzero
`fused_coordinator_shutdown_calls`, batch counts and max batch in the log.
Then run full dance and full mixed-workload all-field comparisons. This leaves the
default runtime file and native executable untouched; removing the environment
restores the original implementation. Dynamic linking is a test deployment
mechanism, not a claim that this backend has passed production integration review.


## RTX 4060 checkpoint (2026-12-03)

The real CUDA build, eight synthetic branch cases, two concurrent waves and
request-delta tests passed. Both five-QP and full 3,964-QP shadow/replacement gates
passed. Each full replay issued 156,641 fused requests; all original Python QP
fields matched exactly. Shadow additionally checked every recorded inner-loop
state against the actual original Rust loop. Artifacts, corpus SHA, command logs
and reports are in `docs/native_full_evidence/parallel_execution_20261203/qdldl_v4_cuda/`.

The native two-frame driver gate passed twice: each request independently reports
1,447 replacement calls, 1,447 batches, 954 cache hits, zero shadow calls and zero
failures, with all 12 output fields equal to the CPU counterpart. Incorrect labels,
configuration mismatches and a request performing zero GPU work are rejected.
These are concurrent correctness runs; none of their times is a formal speed
comparison.

Full dance1_subject2 (3,945 frames) now passes all 12 original Python output fields
exactly, with 359,345 replacement calls, zero shadow calls/failures, and frozen
binary/library hashes unchanged. The initial wrapper exit was an assertion on
ASLR-dependent `ldd` address text, after writing a successful numerical report;
`native_dance/artifact_recheck.json` records the hash-only audit. The wrapper now
compares binary/library/preload hashes and keeps `ldd` only as diagnostic metadata.
Full mixed8 (38,793 frames) is still running; no mixed8 acceptance claim yet.


## Full trajectory checkpoint and launch-layout control

The complete dance trajectory (3,945 frames) passed all 12 original-Python fields,
with 359,345 replacement requests, 236,924 factor-cache hits and zero shadow calls
or failures. Its observed 697.114 seconds overlapped other correctness work and
is **not a performance comparison**. Mixed eight-trajectory validation remains
running. The original artifact check accidentally compared ASLR-dependent `ldd`
text; a separate retained recheck confirms identical binary/library/preload hashes.

An independent build-only switch, `UMR_V4_SCALAR_BLOCKS`, changes launch geometry
from one block of independent scalar QP threads to one block of one thread per QP.
The original kernel and arithmetic are unchanged. This isolates launch placement
from v5 cooperative arithmetic. `validate_remote.py build --version v4
--scalar-blocks` records the choice in `build_configuration.json`; always use a
new output directory. Default builds retain the original layout. The scalar-block
host mock passed all eight branch cases, concurrent requests and ASan/UBSan.
Real CUDA, full-QP and trajectory gates remain required for this layout candidate.
