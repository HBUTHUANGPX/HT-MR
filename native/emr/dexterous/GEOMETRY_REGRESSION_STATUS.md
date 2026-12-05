# Hand shape geometry regression — 2026-12-04

## Root cause

The `ubuntu-emr-body` configuration pins NumPy OpenBLAS but leaves
`HTMR_DEXTEROUS_SIMD_SORT_ROOT` empty. Consequently `reference_sort` in
`geometry_kernels.cpp` uses portable NumPy quicksort. The unchanged original
EMR 67ad41c oracle on this AVX512 machine uses NumPy's SIMD argsort. Unstable
sort tie ordering is part of this numeric profile: it can change the selected
neighborhood, not just summation rounding.

For the existing production kernel fixture, with zero-based sample indices:

| Sample | Portable first ten neighbors | Original/SIMD first ten neighbors |
|---|---|---|
| 12 | 8 16 4 20 13 17 9 5 21 **24** | 8 16 4 20 13 17 9 5 21 **0** |
| 15 | 11 19 7 23 14 10 18 6 22 **27** | 11 19 7 23 14 10 18 6 22 **3** |

Both boundary distances are exactly `0x1.eb8762890dca4p-7`. Selecting the
opposite side changes the fitted cross terms' sign. Other equal-distance
ordering changes can affect rounding. The source computes `P @ (B @ inv(A)) @ P`;
it does not use eigenvectors. Its sign convention and native matrix expression
agree. No absolute value, sign normalization, tolerance change or golden change
is appropriate.

## Reproduction and isolated correction

Workspace: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-shape-regression`.
No writes were made to either main build directory. The independent scripts
reuse read-only random/sort objects from `ubuntu-emr-body`, compile geometry and
NumPy profile sources afresh, and link the exact configured OpenBLAS library.

- `build.py`, `before.log`: original flags; tolerance test has 8 mismatches,
  byte test has 9, max absolute error 0.00826015; samples/normals exact.
- `build-simd.py`, `simd.log`, `after.log`: identical math sources and BLAS;
  add `HTMR_HAND_SIMD_SORT=1`, compile the existing
  `geometry_sort_avx512.cpp` with `-march=x86-64-v4` and headers from
  `/tmp/htmr-dexterous-deps/sort/src`. Both kernel tests have 372 compared
  values, zero byte mismatches and max absolute error zero.
- `neighbors.cpp`, `neighbors.log`: direct portable/SIMD neighborhood comparison.
- `oracle.py`, `oracle.log`: invokes the unchanged original
  `_pad_shape_operators` on fixture inputs; original output is byte identical
  to the existing fixture and confirms the neighborhoods above.
- `CTestTestfile.cmake`: standalone kernel tolerance, byte-exact and production
  geometry tests. The latter is compiled with assertions enabled (`-UNDEBUG`).

Re-run outside the repository:

```sh
python /home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-shape-regression/build-simd.py
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-shape-regression --output-on-failure
```

## Main-build integration boundary

The minimal integration correction is to configure the existing option
`-DHTMR_DEXTEROUS_SIMD_SORT_ROOT=/tmp/htmr-dexterous-deps/sort` (or a persistent
copy of that pinned dependency) for the affected build. CMake already verifies
the header hash and adds the source and definition. This configuration change
is outside this task's allowed main-build writes; it is reported, not applied.
`geometry_kernels.cpp` needs no mathematical change. Both main build directories,
their configuration, existing uncommitted work, and fixture values are preserved.

Original checkout HEAD: `67ad41c3997b810b0a6b779155f7d9dd57928074`, clean.
Existing fixture SHA256:
`ee6d5652a131f7739df289270b0794f8903b60114dce07ca4f7efea2245763dd`.
Existing external generator SHA256 matches its recorded provenance:
`928a7e8d610664397588aa56f558760dfe61bfdcde592aa43996f7acbe20a69f`.

This resolves the isolated kernel regression under the correct numeric profile;
it does not assert complete hand, SHARPA geometry, trajectory or UMR acceptance.
The historical SHARPA byte-exact geometry failure is a separate gate and was
not repaired or rerun by this scoped kernel investigation.
