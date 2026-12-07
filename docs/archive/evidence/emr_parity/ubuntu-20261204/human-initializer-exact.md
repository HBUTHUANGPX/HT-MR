# Human initializer and pad exactness (2026-12-04)

Full-hand profile baseline: 35 initializer + 15 pad differences. BLAS/LAPACK dlmopen isolation did not change these counts. Original regeneration reproduces the existing human golden byte-for-byte (SHA256 1081c19a86565a8f9d1379d86c199420acfd50b539979db929242ea35d77df8e); no golden was edited.

The new same-input native test freezes original centerlines, rest palm and tip-local apexes as **inputs**, then executes real prepare_hand_clip and checks the existing 4,326 golden outputs. Old source fails with 30 initializer + 7 pad differences (exit 1). Published source passes all values (exit 0). The unchanged production reference also passes 4,326/4,326 with Schrodinger frozen215 geometry objects, with **no input substitution**. These two independent gates distinguish initializer arithmetic from geometry producers.

Changes: pinned NumPy acos/asin; NumPy wrist GEMM, feature reduction and clip-wide thumb GEMM; local Torch Rodrigues/FK multiplication; original apex and translation reduction orders; lo+w*(hi-lo) pad interpolation. Shared RobotKinematics and core math were not changed. Native joint/link intermediates were matched by name: all 3,584 local-transform and 3,584 link-pose values exact on the seven-frame source clip. R (63), features (84), thumb output (35), all joints (154) exact. Other shapes and complete trajectories are not established by this test.

## Main integration (CMake remains main-owned)

On Linux x86_64, add `numpy_acos.S` and `numpy_asin.S` to `htmr-emr-dexterous-production`, and define `HTMR_DEXTEROUS_NUMPY_SVML=1` privately on that target. Keep the existing `HTMR_DEXTEROUS_NUMPY` pinned BLAS profile and `-ffp-contract=off -fno-fast-math`. Acos includes the existing HOI vendor file but exports a separate hand-prefixed symbol. Asin vendor source SHA256: 5402129202bede7a281967586988f421f6c0dbcafc651a29dd3e31865293bb49; NumPy license retained. CPU dispatch requires AVX512F/DQ/BW/VL, otherwise scalar libm remains functional but not byte-exact to this fixture.

Register `test_human_initializer_reference.cpp` as a new executable linked like `htmr-test-emr-hand-human-reference` (human-preparation and robot-production); use `-UNDEBUG`. Suggested target `htmr-test-emr-hand-initializer-reference`, test name `emr.dexterous_human_initializer_byte_exact_reference`. Arguments: fixtures directory, Sharpa robot JSON, asset root. It is always strict; no `--byte-exact` argument is required. Do not replace or weaken the existing production human gate.

## Reproduce independently

```
python3 /home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-numpy-isolation/verify-published.py
```

This compiles only to `htmr-oracle/hand-numpy-isolation/published`, reads main compile/link metadata, and links frozen dependency archives. No main build is executed. Full compiler/link/test commands and final source hashes are in `human-initializer-exact.json` and external `published/report.json`.

The published executables can be run directly:

```
/home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-numpy-isolation/published/same-input /home/ubuntu/HPX_LOCO_2/HT-MR/native/emr/dexterous/fixtures /home/ubuntu/HPX_LOCO_2/htmr-reference-emr/extreme_motion_retargeting/configs/robots/sharpa_wave.json /tmp/htmr-hand-assets
/home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-numpy-isolation/published/derived-geometry /home/ubuntu/HPX_LOCO_2/HT-MR/native/emr/dexterous/fixtures /home/ubuntu/HPX_LOCO_2/htmr-reference-emr/extreme_motion_retargeting/configs/robots/sharpa_wave.json /tmp/htmr-hand-assets --byte-exact
```

Set OPENBLAS_NUM_THREADS=1 and OMP_NUM_THREADS=1 as in the driver. Frozen215 retains diagnostics and is not a production geometry publication; remaining capsule/palm-test errors belong to its independent review. The human result is not a complete dexterous pipeline acceptance claim.

Exact changed file list and hashes, including the filter pipeline review update, are recorded in the JSON. No filter source, cost rows, shared math, main CMake or build trees were edited; no commit/push.
