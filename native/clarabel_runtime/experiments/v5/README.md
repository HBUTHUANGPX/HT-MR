# Cooperative QDLDL candidate (v5)

Experimental. Real CUDA synthetic and all 3,964 QP shadow/live gates pass. The
full-eight-trajectory attempt exceeded its 600-second driver budget and is not
accepted. No speedup or production-adoption claim is made.

This independent candidate retains the v4 FFI ABI and fused refinement decisions.
It requires the distinct `qdldl_probe_v5` kernel symbol, a separate CUBIN and a
separate probe/runtime directory. V4 source and frozen validation artifacts are
unchanged. Use an explicit `v5_cooperative` case name; the `fused-v4` backend label
refers to the shared ABI protocol, not proof of v5 validation.

One CUDA block owns one independent QP, with 128 threads and 24 KiB of shared
vector storage. Within each forward column, strictly-lower L entries update
different rows in parallel; a block barrier completes every column before the
next begins. Backward products are computed in parallel, but thread zero adds
them in the exact original column order and performs the original final
multiply/subtract. Refinement residuals, norms, branch decisions and traces remain
serial and ordered on thread zero. Every barrier is reached by the entire block.

The host accepts n <= 512, checks the permutation is bijective and L has strictly
increasing row indices greater than the column index. Other layouts/sizes are explicitly
rejected, never silently routed through v4. KKT residual computation is unchanged.

Required gates: concurrent host mock with real barriers, original Rust shadow /
replace, real CUDA synthetic, complete 3,964 QPs, full trajectories, then isolated
performance. Blocking-sync waiting is a separate experiment and must not be
conflated with cooperative-kernel speed.

## Local gates (2026-12-03)

CPU mock only: eight refinement branch cases and n=3/129/512 sparse/dense cases
match all trace/state bits; ASan/UBSan and TSan pass. The CUDA mock launches 128
real host threads per block. Its barrier uses mutex/condition_variable so TSan
observes happens-before (the platform libc++ std::barrier reported unobserved
synchronization in the initial mock). Oversize n, repeated permutation and
non-lower L are rejected explicitly. Original staged Rust shadow/replacement
passes five QPs (85 fused calls each), including deliberate trace/final corruption
rejection. A copied Rust executable is relinked to the independent v5 mock dylib;
dynamic-loader binding evidence is saved. This is not real CUDA acceptance.

Evidence: `docs/native_full_evidence/parallel_execution_20261203/qdldl_v5_mock/`.

## Ordering and synchronization argument

The validated permutation writes each work/output index exactly once. For forward
column i, L row indices are unique and strictly greater than i, so no thread
writes work[i] while another reads xi, and each destination has one writer. The
end-of-column block barrier completes those writes before column i+1 reads them.
For backward column i, every product occupies a distinct slot; thread zero waits
for all products, accumulates ascending CSC order, then updates only work[i]. A
second barrier publishes that update before the next descending column. Only
thread zero writes refinement decisions/pointer swaps, with uniform barriers
before all block-wide reads. All stop branches depend on the same shared value
and occur after a barrier; a second barrier protects the previous stop read from
the next iteration's thread-zero update. Host rejects noncanonical L rather than
silently sorting it (sorting would change rounding order). Residual/norm and
stopping arithmetic are unchanged serial v4 operations.

The pinned Clarabel 0.11.1 QDLDL factorization constructs L by `for k in 1..n`,
then appends `Li[next_colspace[cidx]] = k` once for each visited column (markers
prevent duplicates). This generates increasing row indices per L column; the
runtime validation nevertheless checks the condition instead of assuming it.
