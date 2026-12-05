# P0-5 scoped fix

Source is stable. Only the four files listed in validation.json were changed by this task. Existing uncommitted work was preserved. No commit/push, shared build, parent build-emr, runner, view_workflow, fixture, precision threshold, or acceptance-document changes.

The original mixed-profile configure failed because information smoothing required the UMR SciPy provider hash to equal EMR's. The smoother now has its own runtime, profile path and htmr_emr_scipy_dpbsv_ symbol. Its existing EMR SHA256 guard remains intact. UMR runtime selection remains unchanged. Removing the UMR target gate also enables information smoothing with UMR_ENABLE_SPARSE=OFF.

Fresh verification: mixed configure/build succeeded, 5/5 tests passed. EMR-only configure/build succeeded, 3/3 tests passed. The original 474+435 values remain bitwise exact; same-process tests also check the existing three-value frozen UMR sparse oracle before/after EMR (UMR-first) and after EMR (EMR-first). A nonexistent UMR override does not redirect EMR. The wrong EMR provider is still rejected by SHA256. Loader evidence shows UMR in namespace [0], EMR in [1]; the mixed executable has no OpenBLAS DT_NEEDED.

Reproduction commands, source/provider/fixture hashes, exit codes and limitations are in validation.json. Logs are adjacent. The source-only CMake/symbol delta against the pre-edit shared tree is production-context.patch; new runtime and test source are in the repository at their recorded hashes.

Limitations: Linux/glibc only; absolute configured EMR path; no post-configure integrity check added. ELF namespaces do not isolate process-wide OPENBLAS_CORETYPE: a diagnostic Haswell override changes 375/435 EMR extended outputs. Normal EMR profile tests do not force that override. No cross-CPU exactness or full-pipeline acceptance is claimed. Parent main suite is separately running.
