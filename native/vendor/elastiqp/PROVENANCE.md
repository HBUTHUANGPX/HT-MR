ElastiQP 0.2.1, the version pinned in EMR uv.lock at
67ad41c3997b810b0a6b779155f7d9dd57928074.
Source distribution SHA256:
47505601579184916568957b79aaced30835cb89aaeafb57f5d5776bd14114db
Copied include/, src/, native tests unchanged. Python tests/bindings omitted.
CMakeLists.txt is a native-only integration, not the upstream build file.
Numerical parity against the JAX FFI is still to be verified with identical inputs,
Eigen version, compiler options and architecture.
