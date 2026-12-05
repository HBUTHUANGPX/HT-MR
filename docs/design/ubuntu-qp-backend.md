# Ubuntu identical-QP backend investigation

## Result and scope

The explicit Linux x86-64 Eigen 3.3.4 solver profile removes the discrepancy for the
frozen real Sharpa first-frame QP. This is a backend result, not hand trajectory,
row assembly, locomotion, or overall EMR/UMR acceptance. No tolerances or original
expected values were changed. No root/vendor CMake files were edited by this task.
The pre-existing Linux small-QP CTest addition in solver/CMakeLists.txt was retained.

Default builds retain their existing system-Eigen behavior. Enable the opt-in
profile below for the pinned Linux ElastiQP wheel. Without it, the new actual-hand
strict tests intentionally remain red. UMR keeps its original Eigen, no-contraction
flags, and numerical policy in either mode.

## Root cause evidence

- ElastiQP sdist SHA256 is
  `47505601579184916568957b79aaced30835cb89aaeafb57f5d5776bd14114db`;
  `diff -qr` of its include tree against native/vendor/elastiqp/include is empty.
- Upstream v0.2.1 wheel workflow installs eigen3-devel in manylinux_2_28 (AlmaLinux 8).
  AlmaLinux 8 PowerTools supplies `eigen3-devel-3.3.4-6.el8.noarch.rpm`:
  SHA256 `6c8523182f1029a69b0f21dc8119bbf68e5d73237ad06ca340bdf88401b8bead`.
  Its Eigen headers match upstream 3.3.4 (only upstream CMakeLists.txt is absent).
- Installed FFI ELF .comment identifies GCC 12.2.1 (Red Hat). Native compiler is
  Ubuntu GCC 13.3.0. Native default dependency is Eigen 3.4.0.
- With the same GCC 13.3.0, `-O3 -DNDEBUG -ffp-contract=off -fno-fast-math`, changing
  only the Eigen header version to 3.3.4 makes the actual-hand replay byte-identical
  to the installed JAX FFI. All 12 existing Linux small-QP cases also match.
  Thus the compiler version difference is not required to explain this reproducer.
  The exact historical wheel build log is unavailable; dependency provenance is
  inferred from the tagged workflow and distribution package, and confirmed by
  this controlled numerical experiment. No claim is made about every Eigen kernel.

Source evidence is in ../evidence/ubuntu-qp-backend (upstream build/FFI source,
workflow, hashes, compiler command lines, red/green logs). Offline source, RPM,
exporter and experiments are in `/home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/`.
No Python is used by production or by the committed CTests.

## Test data

The source is `/tmp/htmr-hand-first-original.npz`, produced by the original hand
oracle. The fixture has 28 variables, no equalities, 42 geometric inequalities and
56 bound inequalities (98 total). Trust radius is 0.5; translation/rotation/joint
scales are 0.01/0.1/0.25. Penalties are 1e5 on geometric and 1e8 on bound rows.
Bounds are clipped to the trust cap before freezing. Q,c,G,h and the resulting
bound rows are fed directly to solve_qp: no native geometry or assembly is involved.

The external exporter verifies the freshly invoked JAX solve has exactly zero
x/z difference from the original saved oracle. The frozen tight test compares
serialized 17-digit output byte-for-byte, including iteration count and convergence.
The second test checks 1,294 doubles by uint64 bit representation: warm tight and
relaxed (kappa 1e-3), cold tight and kappa-zero copy, including x,t,y,z_t,z and the
three FFI status values. Its expected values come from installed `_ffi_solve`.
It does not assert inaccessible FFI diagnostic fields such as duality_gap.

## Implementation boundary

`profile_eigen334.cpp` is a private C++17 object with its own Eigen include root.
Both Eigen and ElastiQP namespaces are renamed in this translation unit, preventing
weak template-symbol coalescing with callers or the system Eigen backend. Only raw
column-major buffers, scalar values and std::vector-owned copies cross the bridge.
Public Qp/QpResult continue to use the original Eigen 3.4.0 types. The bridge copies
all Solution fields, including tight results before relaxation. No FFI/Python
library is linked. The profile pins baseline x86-64 code generation and disables
contraction and fast-math. Namespace-symbol and dynamic dependency evidence is saved.

## Reproduction

Run from `/home/ubuntu/HPX_LOCO_2/HT-MR`:

```sh
PKG_CONFIG_PATH=/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr/lib/x86_64-linux-gnu/pkgconfig \
cmake -S . -B /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DCMAKE_PREFIX_PATH=/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr \
  -DHTMR_EMR_QP_EIGEN334_ROOT=/home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/alma/usr/include/eigen3
cmake --build /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend -j8
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend \
  -R '^emr.qp_(ffi_semantics|jax_reference|jax_linux_reference|identical_hand_jax_reference|hand_full_ffi_reference)$' --output-on-failure
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend --output-on-failure -j8
```

Use `-DHTMR_EMR_QP_EIGEN334_ROOT=` to return to the unchanged system-Eigen policy.
The profile refuses non-GNU/non-Linux/non-x86-64 and versions other than 3.3.4.
It is not automatically downloaded or imposed on other targets. The verified RPM
can be obtained from
https://repo.almalinux.org/almalinux/8/PowerTools/x86_64/os/Packages/eigen3-devel-3.3.4-6.el8.noarch.rpm
and extracted with `bsdtar -xf` outside the checkout. Retain the pinned hash.

## Validation limits

The macOS-generated `emr.qp_jax_reference` remains failed on Linux; it is neither
disabled nor relabeled as expected failure. No trajectory parity is inferred from
these QP tests. Other agents are concurrently editing the shared checkout, so the
full-suite log records the actual observed snapshot, not a claim of ownership of
its unrelated failures. Complete validation counts are recorded below after the run.

## Observed verification counts

- Initial strict backend CTest (before profile): 2/4 passed, 2 failed: existing
  macOS fixture and new real-hand fixture. The 12-case Linux fixture passed.
- Final backend CTest: **4/5 passed**, only `emr.qp_jax_reference` failed.
- Full FFI bit check: **1,294/1,294 exact** with profile; the same native test
  compiled without the profile reports **419 mismatches**. This includes the
  default kappa-relaxed branch and the cold no-relaxation branch.
- Full configured Release build succeeded. Full registered CTest:
  **69 passed / 90 total; 21 failed**, none skipped. Body/HOI remain off.
- Profile object defines **0** public Eigen/elastiqp weak/global symbols and
  **42** isolated profile symbols. Native replay ldd has no Python/JAX dependency.
- `git diff --check -- native/emr/solver` is clean.

All full-suite failures (unmodified tests, none hidden):

```text
repository.no_python
emr.primitives_exact_reference
emr.qp_jax_reference
emr.qp_weighted_vector_linux_exact_reference
emr.qp_vector_linux_exact_reference
emr.qp_gram_linux_exact_reference
emr.soma_exact_reference
emr.soma_matrix_exact_reference
emr.matrix_projection_linux_exact_reference
emr.soma_projection_linux_exact_reference
emr.dexterous_cost_rows_byte_exact_reference
emr.dexterous_sharpa_raw_byte_exact_reference
emr.dexterous_geometry_kernel_reference
emr.dexterous_geometry_kernel_byte_exact_reference
emr.capsule_linux_exact_reference
emr.smoothing_exact_reference
emr.arms_exact_reference
emr.targets_exact_reference
emr.targets_linux_exact_reference
emr.sphere_collision_exact_reference
emr.kinematics_frax_exact_reference
```

`repository.no_python` reports existing/concurrent files under
`docs/evidence/ubuntu-gram/` (listed in full-ctest.txt), outside this task's scope;
none was removed or changed. This task's offline Python remains outside checkout.

## Files written by this task

Modified: `native/emr/solver/CMakeLists.txt`, `native/emr/solver/qp.cpp`.
Added under `native/emr/solver/`: `profile_bridge.hpp`, `profile_eigen334.cpp`,
`test_hand_profile.cpp`, `fixtures/hand-qp.txt`, `fixtures/hand-expected.txt`,
`fixtures/hand-full-expected.txt`.
Added this design note and the new `docs/evidence/ubuntu-qp-backend/` evidence
files. Existing fixture expectations elsewhere were not modified. No commits/push.

Controlled replay of the identical frozen input reproduces the reported discrepancy
exactly: system Eigen 3.4.0 has x delta `1.1363512908424411e-9`, z delta
`1.1920928955078125e-7`, and 43/128 differing values including metadata. The
isolated profile has zero x/z delta and 0/128 differing values. See
`controlled-comparison.txt` and both observed output files.

Additional native checks used:

```sh
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend/native/emr/solver/htmr-test-emr-qp-hand-profile \
  native/emr/solver/fixtures/hand-qp.txt native/emr/solver/fixtures/hand-full-expected.txt
git diff --check -- native/emr/solver docs/design/ubuntu-qp-backend.md
```

The fixtures directory also includes a README describing the frozen FFI field order.

## Real G1 convergence-QP extension (2026-12-04)

The isolated profile also passes the 44 recorded G1 QPs (35 variables, 372
inequalities), not only the Sharpa hand fixture. Cold, explicit zero-warm and
cost-accepted warm sequences were checked against original FFI at kappa=1e-3
and the public JIT primal path at kappa=0: each setting has 132 solves / 304260
exact doubles. System Eigen 3.4.0 differs in 20682 doubles on the relaxed fixture.
See [G1 evidence and commands](../evidence/ubuntu-qp-backend/g1/README.md).
The optional solver-local HTMR_EMR_QP_G1_FIXTURE registers the strict native
CTest without embedding external data or introducing a Python runtime dependency.
No conclusion about whole-trajectory parity follows from this backend result.
