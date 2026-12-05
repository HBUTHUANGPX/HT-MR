# Gram diagnostic evidence

See `../../design/ubuntu-gram-runtime-context.md` for conclusions and reproduction.

`probe.cpp` is the original executed wrapper: its include resolved to the old shared source when the baseline `.so` was compiled. That exact included source is saved as `xla_gram-before.cpp`; do not rebuild the baseline against the now-fixed live source. `xla_gram-change.diff` records the implementation change. `production-probe.cpp` instead includes the fixed isolated snapshot.

Raw `runtime_cache.py` and `runtime_device.py` offsets are tied to this installed libjax binary and are diagnostic only. The breakpoint transcript and cache log record their actual observations.

The independent snapshot excludes subsequent main-agent assembly changes. No full QP/trajectory claim follows from these focused tests. `production-summary.json` aggregates the per-profile bit/byte/first-mismatch/nonfinite reports.

Correction: Python oracle scripts are stored exclusively outside the checkout. `external-oracle-scripts.json` records all nine absolute paths, sizes and SHA256 hashes; the former evidence copies were removed after exact hash verification.
