# Local native evidence

Host: Apple Silicon macOS; AppleClang 21; Eigen 5.0.1; ElastiQP 0.2.1.
Reference commits are recorded in docs/design/ht-mr.md.
These are component build/test logs, **not** complete-motion parity or benchmarks.
No remote 4060 execution was performed.

Reproduce: `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`,
`cmake --build build -j 4`, `ctest --test-dir build --output-on-failure`.
Known failing tests are intentionally retained. Do not mark this branch accepted.
