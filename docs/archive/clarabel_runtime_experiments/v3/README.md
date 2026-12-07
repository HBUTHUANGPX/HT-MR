# QDLDL backsolve factor-cache experiment (v3)

This directory is an isolated candidate, **not a validated production backend**.
It retains v2 output-only transfers and adds a 32-entry device cache of numerical
factors. Each successful numerical factorization receives a runtime-wide generation
ID. Repeated right-hand sides reuse the same generation; no pointer identity or
floating-point hash is used. Each factor is at most 2 MiB (64 MiB total cache bound).
Entries referenced by the current batch cannot be evicted. Oversized factors and
batches exceeding cache capacity use the unchanged uncached operand path.

Uploads enter the existing pinned staging buffer and are promoted to a cache slot
with a device-to-device copy on the same stream before launch. The backsolve's
permutation, traversal, binary64 arithmetic and non-contracted operation order are
unchanged. The callback is installed at the Clarabel DirectLDL adapter, which owns
separate RHS and output arrays; this avoids a per-call RHS clone. It does not alter
warm start, solver settings, convergence tests, refinement order or QP construction.

The callback still offloads **only backsolve**. Numeric factorization, residual and
refinement control, cone operations and interior-point control stay on CPU. The
standalone replay can separately offload factorization and residual as in v2.
This is not a complete GPU-resident Clarabel implementation.

## Version and ownership

Use this directory's preparation script, probe, coordinator, header and CUDA file
together. The `_v3` callback/batch/record API and `qdldl_probe_v3` kernel symbol
reject incompatible v2 combinations. A failed batch handle must be destroyed;
the coordinator permanently fails subsequent requests after a CUDA submission
failure. Generation IDs are unique within one staged Rust runtime loaded by the
process; do not combine producers from separately loaded runtime copies in one
coordinator. The original Clarabel crate, default runtime and v2 code are untouched.

## Local validation completed

On 2026-12-03, preparation from the SHA-pinned Clarabel 0.11.1 archive succeeded.
The mock CUDA driver executed the actual kernel body as ordinary C++ and passed:
64 distinct generations in one launch (32 cached, 32 uncached), repeat hits,
eviction and reload, and oversized-factor bypass. This verifies host cache
bookkeeping and indexing only. It does **not** establish real CUDA arithmetic,
Rust build compatibility, full-QP or trajectory parity, or speed.

Run the host mock from the repository root:

```sh
v3=native/clarabel_runtime/experiments/v3
c++ -std=c++20 -O2 -ffp-contract=off -I "$v3/tests/cuda" -I "$v3" \
  "$v3/tests/cache_mock_test.cpp" "$v3/tests/cuda_mock.cpp" \
  "$v3/qdldl_probe.cpp" -o /tmp/umr-v3-cache-mock
/tmp/umr-v3-cache-mock
```

## GPU validation queue

Do not run concurrently with formal performance measurement. Use a fresh artifact
directory; keep all runtime dependencies from that directory. Steps:

1. Run `prepare_gpu_qdldl.py --clarabel-source ... --clarabel-archive ... --out ...`.
   It verifies the crate archive and every extracted upstream file against the
   pinned checksum and supplied pristine source before applying checked anchors.
2. Compile `qdldl_solve.cu` using the existing offline `native/cuda/build_cubin.cpp`
   helper for `sm_89`. Build `qdldl_probe.cpp` as a shared library using CUDA driver
   headers/library. Build the generated Rust replay/runtime with that probe linked.
3. Compile this directory's `qdldl_callback_test.cpp` and `qdldl_coordinator.cpp`
   against the generated runtime/probe and the original native dependencies.
   Require exact results and nonzero cache hits; run real CUDA mixed-generation
   cache eviction test included in that callback test.
4. Run five-QP shadow/live replay, then the full frozen 3,964-QP corpus with
   `UMR_GPU_QDLDL_CACHE=1`. Compare status, iterations, primal/dual/slack vectors,
   objectives and residual bit patterns. Cached portable trace output is forbidden;
   use uncached replay for portable traces containing no device pointers.
5. Integrate only in an alternative experimental native benchmark target. Run the
   full 3,945-frame dance and the eight-trajectory workload against original Python
   outputs (all 12 fields, metadata included). Keep the regular solver unchanged.
6. Only after parity passes, measure isolated matched warm runs. Report cache hit
   counts, launch counts, pure remapping time and initialization separately.

## RTX 4060 checkpoint (2026-12-03)

Real-driver synthetic tests, five-QP gates and both full 3,964-QP shadow and live
replacement passed. Each full run executed 309,916 backsolves, 309,916 residuals
and 53,535 numerical factorizations across 673,367 GPU launches. All QP fields
matched the original Python oracle bit for bit. The factor cache reported
256,381 hits, 53,535 misses and zero bypasses. Shadow additionally compared the
primitive output words with the original Rust operations; all differences were
zero. The default Clarabel runtime remained untouched.

Reports, logs and artifact SHA-256 values are retained in
`docs/native_full_evidence/parallel_execution_20261203/qdldl_v3_cuda/`.
These runs shared the machine with other correctness work. They establish
numerical behavior and cache operation, not a performance advantage. Full v4
trajectory qualification exercises the factor cache together with the fused
refinement path; standalone v3 native-trajectory timing remains unmeasured.
