# Isolated filter registration

Registered in `native/emr/dexterous/CMakeLists.txt` during the user-authorized edit window. No main build or configuration command was run.

Enable explicitly:

```
-DHTMR_ENABLE_EMR_TRAJECTORY_FILTER=ON
-DHTMR_EMR_FILTER_SCIPY_BLAS_LIBRARY=/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/lib/python3.12/site-packages/scipy.libs/libscipy_openblas-5f890258.so
```

Library: `htmr-emr-dexterous-filter`. Test executable: `htmr-test-emr-trajectory-filter`. CTest: `emr.dexterous_trajectory_filter_byte_exact_reference`. No production targets link this library. Default OFF preserves other build profiles; ON fails for unsupported platform, nonabsolute/missing/directory BLAS path, wrong BLAS SHA, or wrong fixture SHA.

The Linux x86_64 profile's accepted LP64 library SHA256 is `2a5b4c1a6311873c59132b2ceaaf3c26258a17350b7cd27ea8782a47e3322981`. The expected hash is fixed in source, not a user-overridable cache value. CMake canonicalizes the path and compiles it into the filter, which ignores the environment BLAS override in registered builds. The library file is a configure dependency. This is configuration-time integrity, not runtime tamper detection: deployment must preserve that verified library at the compiled path. Direct external compilations without the macro retain the diagnostic environment path and are explicitly not hash-pinned.

Strict CTest uses the original frozen fixture and existing memcmp comparison, with no WILL_FAIL or tolerance. The target disables FMA contraction/fast math, links human conversion helpers and dl, and CTest fixes OpenBLAS threads to one. No Python interpreter is required by the native CTest.

Independent validation extracts the actual registration block into an external minimal CMake project. This validates registration and link behavior but does not claim full-hand main-build integration. See the neighboring `2026-12-04-registration.json` for completed commands/results. Prior failed harness output is retained outside the repository.

Ptolemy review findings have not yet been supplied in this conversation; no claim of review approval is made.

Validation completed: valid configure/build/CTest all exit 0; environment override is ignored; missing, relative, directory and wrong-SHA paths all fail configuration as intended. Independent fixture test covers all 10 cases (1,295 exact values). Main full-hand integration remains for the owning thread to configure/run.
