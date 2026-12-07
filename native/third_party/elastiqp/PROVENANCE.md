ElastiQP 0.2.1, the version pinned in EMR uv.lock at
67ad41c3997b810b0a6b779155f7d9dd57928074.
Source distribution SHA256:
47505601579184916568957b79aaced30835cb89aaeafb57f5d5776bd14114db
Copied include/, src/, native tests unchanged. Python tests/bindings omitted.
CMakeLists.txt is a native-only integration, not the upstream build file.
Numerical parity against the JAX FFI is still to be verified with identical inputs,
Eigen version, compiler options and architecture.

HT-MR v2.3 local changes (see Git history): optional diagnostics-free primal/dual
return for DiffIK, retained LLT storage, allocation-free ordered diagonal scaling,
and compile-time opt-in profiling hooks. Full solve/relax diagnostics remain the
public default and are checked against frozen wheel references.
