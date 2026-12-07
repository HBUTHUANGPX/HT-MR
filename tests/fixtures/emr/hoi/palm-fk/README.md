Pinned original palm FK references
=================================

`original.json` contains two independent original BodyStage.palm_poses outputs
(no-head-topology and surface), evaluated at their original frozen production q.
Each case records its external NPZ path and SHA256; the original implementation
is commit 67ad41c3997b810b0a6b779155f7d9dd57928074. Native output was never used
as the expected result.

`test_palm_fk_reference.cpp` checks all 256 achieved-palm double bit patterns.
The unchanged production implementation failed 48 values (18 + 30); the scoped
palm RowProgram arithmetic fixes all 256. These CPU references establish the
Linux x86_64 pinned profile, not a claim about another platform's golden.

Parent registration: link a test executable with `htmr-emr-hoi-body-stage`, then
invoke it with this JSON, the EMR config root, and the existing HOI cascade
assets root. Keep OMP_NUM_THREADS/MKL_NUM_THREADS/OPENBLAS_NUM_THREADS=16, matching
the original oracle. No existing cascade gate should be replaced.
