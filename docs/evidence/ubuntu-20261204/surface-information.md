# Surface information smoother component

Native `information_smooth` ports the pinned original `surface_polish.info_smooth`:
symmetrized per-frame Hessians, diagonal priors on unpolished frames, second-
difference regularization, upper-band assembly and SciPy LP64 DPBSV. It is an
independent module, not a completed surface-polish stage or production call site.

The original function body was executed unchanged via its AST with NumPy and
SciPy; fixture generation did not call native code. Nine cases cover empty,
one/two-frame bypasses, zero/negative lambda, asymmetric Hessian symmetrization,
partly unpolished frames, and 1/3/6/28 tangent coordinates. All 474 outputs match
by bits. Invalid dimensions and non-positive-definite systems are rejected.

The identity placeholder failed at 372/474 values (`surface-information-red.log`).
The first banded implementation failed at 303 values. Controlled comparison of
the same A/delta isolated NumPy einsum RHS reduction: two lanes, reversed four-
vector blocks, then ascending tail. Implementing that arithmetic made all
outputs exact; the registered native CTest also passes (`surface-information-ctest.log`).

Review follow-up adds 8 cases / 435 values for 7/8/9/16/35 coordinate reduction
boundaries, all-unpolished frames, all-polished zero priors, and masked NaN
Hessians. All 17 cases / 909 values pass in the main build. Finite inputs whose
assembled bands or RHS overflow are rejected before LAPACK, including lambda
1e308; LAPACK alone may return success with NaN in that case. The extended
fixture SHA256 is `f93a52e4ccf51c8ec7f4d25480336350a99cf0d354b1d6c0c43112f2b37b6a29`.
External driver: `freeze_extended.py` in the same oracle directory. Latest
main evidence is `surface-information-extended-ctest.log`.

Source/fixture hashes are in `surface-information-oracle.json`. External driver:
`/home/ubuntu/HPX_LOCO_2/htmr-oracle/surface-information/freeze.py`, SHA256
`db98a36877910dcf07e330cc81f7550c09bda08f2f125e0ad0f32e0c1db9cfca`.
The diagnostic NumPy source download `einsum_sumprod.c.src` has SHA256
`b186559387477c55c5d1648477e34c0fee9a37070b37a13b369228aabb7dde4a`.
It informed operation-order diagnosis; acceptance comes from the pinned original
runtime output, not the downloaded branch's version. Driver/probes and earlier
candidate logs are retained in that external directory.

Build the `htmr-test-emr-surface-information` target with sparse SciPy runtime
and `HTMR_ENABLE_EMR_TRAJECTORY_FILTER=ON`, then run
`ctest -R '^emr.dexterous_surface_information_exact$' -V` in the build directory.
The selected SciPy library must match the filter profile's fixed SHA. Production
runtime and CTest require no Python. No performance claim is made.
