# Real G1 identical-QP backend audit — 2026-12-04

The isolated Eigen 3.3.4 backend exactly matches the installed ElastiQP 0.2.1
JAX-FFI wheel for all 44 supplied convergence QPs (n=35, inequalities=372,
equalities=0), with both relaxation enabled and ordinary primal-only execution.
No new solver arithmetic change was necessary.

For each of two settings, 132 solves / 304260 compared doubles are exact:
44 cold, 44 explicit-zero-warm, 44 accepted-state-warm. Each case compares both
FFI blocks (x,t,y,z_t,z), tight convergence, tight iterations, relaxed convergence.
With kappa=0 the relaxed block duplicates the tight block, as the FFI specifies.
The primal fixture was additionally checked against jax.jit(elastiqp.jax.solve)
for every case, including all public vectors, iters and converged.

The independent system-Eigen 3.4.0 control differs on the relaxed fixture in
20682 doubles: 6909 cold, 6909 zero-warm, 6864 accepted-warm. All info flags and
iterations match; the mismatch is numerical, not a tolerance or termination
change. See system340-control.txt for field counts and cases.

## Inputs and warm-state semantics

Trace path, size and hash are recorded in metadata.json and SHA256SUMS.
The trace was read unchanged: uint64 count/nq/nv/ng followed by row-major doubles
q/P/c/G/h/cost. No assembly or integration is performed by the native test.
Penalty comes directly from original LocomotionRetargeter(human_model='smplx'):
340 entries of 1e6 and 32 entries of 1e8, preserving source order.
eps_abs=1e-5, max_iter=10000, ruiz=true; target_kappa=1e-3 or 0.

Accepted-warm starts at zero, feeds the retained tight x/y/z into each candidate,
and replaces that state only if the candidate's recorded cost is strictly lower
than the retained cost. This is the original DiffIKSolver.converge acceptance
rule. Identical frozen warm inputs are supplied to both backends; this test
isolates solve_qp rather than generating a new trajectory.

Original elastiqp.jax._solve passes kappa=0 on the nondifferentiated public path.
Native defaults compute relaxation after copying tight, so its extra work does
not affect the checked tight primal/dual results. No global defaults were changed.

## Reproduce

Offline oracle (outside checkout; requires existing reference assets/environment):

```sh
PYTHONPATH=/home/ubuntu/HPX_LOCO_2/htmr-reference-emr /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/g1/export.py
QP_PRIMAL=1 PYTHONPATH=/home/ubuntu/HPX_LOCO_2/htmr-reference-emr /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/g1/export.py
```

Native (from checkout, existing separate Release build with Eigen334 profile):

```sh
cmake -S . -B /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend -DHTMR_EMR_QP_G1_FIXTURE=/home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/g1/g1-ffi.bin
cmake --build /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend --target htmr-test-emr-qp-g1-profile -j2
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend -R emr.qp_g1_full_ffi_reference -V
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend/native/emr/solver/htmr-test-emr-qp-g1-profile /home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/g1/g1-primal.bin
```

System-Eigen negative control:

```sh
g++ -O3 -DNDEBUG -std=c++20 -ffp-contract=off -fno-fast-math -Inative/emr/solver -Inative/vendor/elastiqp/include -isystem /home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr/include/eigen3 native/emr/solver/qp.cpp native/emr/solver/test_g1_profile.cpp -o /home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/g1/replay-system340
/home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/g1/replay-system340 /home/ubuntu/HPX_LOCO_2/htmr-oracle/qp-backend/g1/g1-ffi.bin
```

Fixture layout: little-endian count,n,p,m uint64; eps double; max_iter uint64;
kappa double; then each case mode,step,warm uint64; row-major P,c,G,h,penalty,
x0,z0 doubles; 10 FFI solution vectors and three info doubles. Native test rejects
wrong dimensions/options/order/truncated/trailing data and uses bitwise equality.
No tolerance, altered goldens, or Python dependency in the native test.

## Validation and limits

Six solver CTests: five pass; existing macOS-reference emr.qp_jax_reference fails
on Linux as before. Both Linux hand tests and Linux small-QP reference pass.
This audit does not prove the native convergence loop supplies identical warm
states in every compiled context, nor does it validate integration, frame0 final
q, or full trajectories. It rules out this isolated backend for the frozen real
inputs and warm states tested. The remaining reported 19/36 frame0 discrepancy
belongs to the ongoing integration/context investigation.

Changes for this audit: solver/test_g1_profile.cpp, optional test registration in
solver/CMakeLists.txt, this evidence directory, and the backend design addendum.
No vendor, root CMake, UMR policy, main build, or production solver edit.
