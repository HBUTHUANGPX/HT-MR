# Sphere/link collision oracle fixtures

Generated on Ubuntu x86_64, 2026-12-04, with the original EMR checkout
`/home/ubuntu/HPX_LOCO_2/htmr-reference-emr` at
`67ad41c3997b810b0a6b779155f7d9dd57928074`, frax 0.2.0, JAX/jaxlib 0.9.1,
float64 CPU. The generator calls the original `SelfCollisionConstraint.rows`
and `LinkPairSelfCollision.rows`. It captures actual pair indices at the original
robot Jacobian method boundary; it does not substitute native selection logic.
Original eager and JIT rows are also compared (maximum absolute error < 1e-12).

Generator (external oracle tooling, not runtime code):
`/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/oracle.py`
SHA256 `03230993a2ecb5e02c2ee6a2c253034ea9a89828601b32ec5c216a72cab9cb0a`.

Command:

```sh
PYTHONPATH=/home/ubuntu/HPX_LOCO_2/htmr-reference-emr \
EMR_ASSETS_DIR=/home/ubuntu/HPX_LOCO_2/htmr-oracle-assets \
EMR_JAX_CACHE=0 \
EMR_CACHE_DIR=/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/cache \
/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python \
/home/ubuntu/HPX_LOCO_2/htmr-oracle/sphere-collision/oracle.py
```

| File | SHA256 |
| --- | --- |
| sphere-collision-oracle.json | 8f297c4691f02dde7e0ca8d9b02a854b44e37f4b48f0681078564711833c84a3 |
| sphere-collision-small.yaml | c3b4fc865618b025791e00f7ab2167ce25ad3cc9b898ffe07b50029e644a0b53 |
| sphere-collision-fixed.yaml | 80848f446202c9399040edf9f91e7d7891ad7390247896d25cdee85aff6d66a4 |
| sphere-collision-dense.yaml | 2833fbf17adb458c8d0f58c64db32f5c42ca8dbc1f0a31df61100f5f93962023 |

The JSON is 1,419,540 bytes and holds 27 cases: small 14, fitted G1 6,
fixed-world-root 4, dense cancellation 3. G1 has 248 spheres and 24,967 pairs.
Sphere/pair metadata, per-pair zero-pose margins, kept indices, G, h, and penalty
are checked by a native-only test. Tests require no Python installation.

Coverage includes all/top-k rows; null and oversized row caps; null/zero/partial
multi_links; pairs_per_link 1/2/3/4; sparse padded blocks (including the original
fallback index 0 when extra requested pairs reach padding); stable tie order;
duplicate extras and reversed pair orientations; mirrored link pair expansion;
multiple fixed-root spheres and per-pair root/body reorientation;
world translation and quaternion orientation; nonzero actuated angles; fixed-world
root support for spheres and rejection for links; moving pelvis support for links;
floor-point replacements remaining independent of self-collision geometry;
per-pair zero-pose clearance; original spheres penalty behavior; disabled collisions.

Dense fixture deliberately uses centers near x=10000 with millimetric separation.
It catches replacing recomputed h with the inaccurate dense selection distance.
Dense blocks retain the original lexicographic frame order and masked padding.

Row tolerance is 2e-12; observed maximum absolute G/h error is
3.552713678800501e-15. Kept pair indices and metadata ordering match exactly.
These are row/geometry integration fixtures, not a bitwise or full-trajectory claim.

Strict acceptance is now independently registered as `emr.sphere_collision_exact_reference`
(`--exact`). It currently FAILS: 8,058 differing scalars / 13,750 differing bytes,
no nonfinite values. The tolerance fixture pass is not strict branch acceptance.
See `docs/design/ubuntu-sphere-links-collision.md` and the saved JSON reports.

## Compiled row profile (2026-12-04 follow-up)

The eager fixture above is unchanged. `sphere-collision-compiled-rows.json` adds
original `jax.jit(rows)` results for those 27 cases and 16 original full-QP
collision slices (eight states each for spheres/links). The native test's explicit
`--exact --compiled` mode passes all 43 cases / 335,148 scalar observations
bitwise, including original selected indices and nonfinite checks. The original
`--exact` mode still checks eager data and reports 292 context differences; it is
not waived. See `docs/design/ubuntu-sphere-numerics.md` for source/LLVM evidence,
red/green regression, remaining trajectory failures, and external script hashes.
Python generators remain outside the repository. The compiled fixture's own
SHA256 is recorded in `docs/evidence/ubuntu-sphere-numerics/manifest.json`.
