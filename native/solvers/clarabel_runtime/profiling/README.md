# Opt-in Clarabel internal profiling

This diagnostic adds clock reads and integer counters, without modifying solver
settings, arithmetic, iteration order, or backend selection. The normal runtime
build retains the original registry dependency and exports no-op diagnostic ABI
functions. Only the staged build below patches Clarabel, outside the registry.

`prepare.py` verifies the `.crate` archive SHA256 against the checked-in runtime
Cargo.lock, then compares every archived file against the unpacked registry
source. It refuses a pre-existing output directory or unexpected patch anchors.
The copied source is patched; the registry and original lockfile remain intact.

```sh
python3 native/clarabel_runtime/profiling/prepare.py \
  --clarabel-source "$CARGO_HOME/registry/src/index.crates.io-1949cf8c6b5b557f/clarabel-0.11.1" \
  --clarabel-archive "$CARGO_HOME/registry/cache/index.crates.io-1949cf8c6b5b557f/clarabel-0.11.1.crate" \
  --out /absolute/new/diagnostic
cargo build --release --offline --features deep-profile \
  --manifest-path /absolute/new/diagnostic/runtime/Cargo.toml \
  --target-dir /absolute/new/diagnostic/target
```

The first build updates only the copied lockfile to a local-path Clarabel package;
subsequent builds can additionally use `--locked`. Point an isolated CMake build's
`UMR_SOLVER_LIBRARY` to `diagnostic/target/release/libumr_clarabel_runtime.so`.
Configure that build with `UMR_DEEP_DIAGNOSTICS=ON`. Normal C++ builds do not
reference the extra Rust ABI. Set `UMR_BATCH_PROFILE=1 UMR_DEEP_PROFILE=1` when running the diagnostic executable.
Use this same binary with the environment flags off for paired overhead checks.
Do not replace the production library just to profile.

The C ABI provides thread-local reset/read functions. The C++ solver wrapper
resets before each create/solve ABI call and collects afterward, including failure
paths. Names have static lifetime. The profiler stores cumulative inclusive and
exclusive seconds and call counts for each phase, with stack-based subtraction
of children. C++ publishes **exclusive** seconds as `deep_stages` and preserves
phase invocation counts. These durations partition the instrumented scopes; do
not add them to the existing enclosing coarse `qp_solver_create/solve` stages.
The uninstrumented gaps (including ABI input validation and output conversion)
remain outside these Rust phase totals.

Hierarchy (the published `clarabel_` prefix and underscores replace spaces):

- setup: presolve, equilibration, kktinit
- solve: default start, IP iteration
- IP iteration: scale cones, kkt update, kkt solve
- regularize and refactor: numeric factorization
- direct kkt solve: initial backsolve, iterative refinement
- iterative refinement: refinement backsolve
- post-process is a separate root scope

Regularize/refactor and direct KKT solve occur inside default-start and/or IP
iteration KKT operations. `numeric factorization` times the selected backend's
`refactor` call, including backend-specific regularization/checks. `initial
backsolve` and `refinement backsolve` time the backend's solve call, including its
RHS copy/permutation operations, rather than only triangular kernels. Refinement
exclusive time includes residual computation, convergence checks and correction
vector operations; its child call count counts actual refinement corrections.
`kktinit` contains KKT assembly, allocations and backend symbolic initialization.
For QDLDL, initialization is explicitly a logical factorization (allocation only).

Existing Clarabel timers are not repurposed: they still execute unchanged. The
extra RAII profiler mirrors their scopes and adds nested factor/backsolve scopes.
It does not suspend its wall-clock scopes for Clarabel's `notimeit!` logging,
so parent-exclusive values include such work. Timers themselves add overhead;
profiled timing is diagnostic and must be accompanied by paired overhead and
strict output-parity checks before performance conclusions.

The diagnostic ABI also reports `clarabel_backend_{qdldl,faer,other}_creates`
counters, read from the actual constructed solver's `info.linsolver.name`.
Default `direct_solve_method` is `auto`; with `faer-sparse` enabled, the pinned
implementation selects QDLDL when AMD's estimated flop count divided by L's
nonzero count is below 40, otherwise faer. Dimension alone cannot establish the
selection. Both constructors perform symbolic setup/allocations, with numeric
refactorization deferred to solve; faer's numeric scratch sizing is not a numeric
factorization. Backend counters make each run's observed selection explicit.
