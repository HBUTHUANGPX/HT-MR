# Native contact continuation — 2026-12-04

Scope: dexterous only, no commit/push, independent build/ubuntu-dexterous.
Pinned EMR 67ad41c3997b810b0a6b779155f7d9dd57928074. External Python only.
This is not full hand trajectory acceptance.

`contact_preparation.hpp` implements original source-kind activity cleanup,
raw patch-force normalization, constant-contact-set smoothing, sparse PDAS
nonnegative least squares with BVLS fallback, force/torque/total/deviation rows,
center iterations, and pressure calibration. It reuses the native SuperLU
module. `hand_anchors_from_weights` chains original activity -> extraction ->
physical forces. Original dataclass reconstruction normalization is retained.
The new entire-chain strict test remains failing while anchor deltas are fixed.

`contact_sources.hpp` consumes raw triangle meshes and optional per-frame body
to world transforms. It computes original thresholded signed triangle distance,
including 4.5 mm GRAB mode via the threshold argument. `HandObjectBody` is a
rigid body's surface, not a convex hull substitute. Multi-body queries take the
minimum signed distance. Explicit ray retry seed is for original RNG replay;
normal use seeds PCG64 from entropy as the original generator does.

Verified: `ctest --test-dir build/ubuntu-dexterous -R
'dexterous_contact_preparation' --output-on-failure` passed both tests; the
31-frame original formula outputs (3906 values) are byte-exact. Subsequent
constructor-normalization changes require re-running these gates.
`ctest --test-dir build/ubuntu-dexterous -R 'dexterous_contact_sources'
--output-on-failure` passed both gates (756 values), including closed box,
open surface, overlapping shell union, transformed frame, threshold/edge
points. This is constructed geometry, not a real HOI recording.

External generators/data:
- /tmp/htmr-hand-contact-oracle.py -> /tmp/htmr-hand-contact/reference.npz
- /tmp/htmr-hand-pipeline-oracle.py -> /tmp/htmr-hand-contact/pipeline.npz
- /tmp/htmr-proximity-oracle.py -> /tmp/htmr-hand-contact/proximity.npz
All import original pinned EMR modules. The proximity source depends on
trimesh 5.2.2 / manifold3d 3.5.5 / NumPy 2.5.5, with retry seed 670411.

Required own-build profiles (in addition to QP Eigen 3.3.4/SIMD sort/Qhull):
- UMR_ENABLE_SPARSE=ON; UMR_SCIPY_BLAS_LIBRARY points to oracle scipy.libs
  libscipy_openblas-5f890258.so.
- HTMR_DEXTEROUS_NUMPY_LIBRARY points to oracle numpy.libs
  libscipy_openblas64_-4b78795a.so (hash checked in CMake).
- HTMR_DEXTEROUS_RTREE_ROOT points to oracle site-packages/rtree;
  HTMR_DEXTEROUS_RTREE_LIBRARY points to rtree.libs/libspatialindex-e5350069.so
  (native C ABI, hash checked, no Python linkage).
- HTMR_DEXTEROUS_MANIFOLD_ROOT=/tmp/htmr-dexterous-deps/manifold-install.
  Built external Manifold v3.5.5 with CROSS_SECTION/TEST/PYBIND/DOWNLOADS OFF,
  Release, then cmake --build -j2 and cmake --install. No repo vendoring.
- UMR_ENABLE_BODY_MODEL=ON and CPU ATen for original open-mesh winding.

Missing boundaries: large open-mesh CPU winding-region grids; raw object
convex-part reduction/schedule glue; contact-source mapping entry integration;
filter/polish/window/twohands. Licensed MANO assets and real capture unavailable.
HOI owns raw MANO/model/dataset input and reports its synthetic-schema fixtures;
our adapter consumes sequence/rest without rerunning or changing model dtype.
GRAB object_contact IDs are crop/label evidence, never a substitute for original
4.5 mm triangle proximity.
