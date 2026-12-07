# Offline QDLDL copy-elision candidate

Status: isolated release build and 9-solve bitwise replay passed; no speed or full-trajectory equivalence
claim follows from this patch. The coordinator owns build/test scheduling and
acceptance. Production runtime and Cargo.lock remain unchanged.

## Source findings (Clarabel 0.11.1)

- `src/solver/core/kktsolvers/direct/quasidef/directldlkktsolver.rs` allocates
  `x`, `b`, `work1`, and `work2` once in `new`. Iterative refinement aliases
  `work1` as residual `e` and `work2` as correction `dx`; prospective solutions
  use `dx.axpby`, then `mem::swap(x, dx)`. There is no per-refinement vector
  allocation to remove. Regularization reuses those same work buffers.
- `src/qdldl/qdldl.rs:solve` uses persistent `workspace.fwork` for the permuted
  RHS and in-place triangular solution. `permute` and `ipermute` allocate nothing.
- The direct QDLDL adapter nevertheless copies all of `b` to `x`, after which
  `factor.solve(x)` immediately reads `x` into `fwork` and ultimately overwrites
  all of `x` with inverse-permuted output. The first copy is avoidable for valid
  nonaliasing slices. Rust's distinct mutable output and immutable input borrows
  enforce nonaliasing for the new method.
- The candidate adds an internal `solve_into(x,b)` using the unchanged
  permutation, `_solve`, and inverse permutation calls. It changes only the
  destination of the final permutation and skips the adapter's initial copy.
  Original in-place `solve` remains for public callers and the test reference.
  Both initial and refinement backsolves use the adapter, so both can benefit.

This removes a memory copy, not an allocation, factorization, or iteration.
The diagnostic trajectory reported 359345 initial and 375098 refinement
backsolves; that is 734443 copies potentially bypassed for this QDLDL workload.
Those counts do not establish a wall-time improvement, and deep diagnostic
timings must not serve as the performance baseline.

## Rejected changes

Residual computation first copies `b` into `e`, then calls the symmetric CSC
matrix-vector operation and infinity norm. Rebuilding residuals with rowwise
dot products, parallel reductions, reordered CSC traversal, or fused arithmetic
may change rounding and refinement stopping decisions. Such changes are not
included. Disabling refinement, changing its tolerance/stop ratio/iteration
limit, caching a numeric factorization across changing matrices, or changing
regularization are also outside this exact experiment.

## Reproduce in a fresh isolated directory

```sh
python3 native/clarabel_runtime/experiments/prepare_qdldl_copy_elision.py \
  --clarabel-source "$CARGO_HOME/registry/src/index.crates.io-1949cf8c6b5b557f/clarabel-0.11.1" \
  --clarabel-archive "$CARGO_HOME/registry/cache/index.crates.io-1949cf8c6b5b557f/clarabel-0.11.1.crate" \
  --out /absolute/new/qdldl-copy-elision
cargo test --offline --release \
  --manifest-path /absolute/new/qdldl-copy-elision/clarabel/Cargo.toml \
  --lib umr_copy_elision_tests
# If the upstream crate's optional/dev dependencies are not cached, the
# dependency-only replay avoids those dependencies and runs the same assertions:
cargo run --offline --release \
  --manifest-path /absolute/new/qdldl-copy-elision/replay/Cargo.toml \
  --target-dir /absolute/new/qdldl-copy-elision/target
cargo build --offline --release \
  --manifest-path /absolute/new/qdldl-copy-elision/runtime/Cargo.toml \
  --target-dir /absolute/new/qdldl-copy-elision/target
```

Build without `deep-profile`. Use the isolated shared library via CMake's
`UMR_SOLVER_LIBRARY`, never overwrite the baseline runtime. The first copied
runtime lockfile resolves the local-path patch; use `--locked` on repeat builds.
The targeted test compares binary64 bits on repeated indefinite solves with
three explicit permutations, signed zero, and extreme finite RHS values. It
is a focused buffer-contract check, not a replacement for captured real QP
status/iteration/output replay or all 12 full-trajectory fields.

Acceptance additionally requires identical compilation/threads/inputs,
unchanged QP statuses and iteration counts, exact full output versus Python
golden and accepted Task 1 control, warmup, and alternating pure-retarget runs.
Retain only as an offline experiment if equality or performance fails.

## Initial remote validation

The isolated runtime release build succeeded in 20.20 s. Direct crate testing
could not resolve uncached `blas` offline; dependency testing from the runtime
manifest was rejected because Clarabel is not a workspace member. Both failure
logs are retained. The dependency-only assertion replay built in 2.76 s and
passed all nine bitwise comparisons. The replay feature is disabled in the
runtime build. The replay and runtime staging source differs only in the test
module's feature gate/visibility; `solve_into` and adapter changes are identical.
This is differential equivalence evidence, not a previously failing bug test.
Evidence is under `docs/native_full_evidence/buffer_optimization_20261203/qp/`.
