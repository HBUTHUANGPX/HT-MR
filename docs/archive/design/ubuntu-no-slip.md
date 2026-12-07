# Recorded NoSlip trajectory verification

This sidecar checks the unchanged original EMR `NoSlipTask.linearize` at all
3945 saved original dance q values with the matching original real contact
weights. It does not rerun original retargeting, substitute native q or
contact values, or change production `no_slip.cpp`.

Reference versions: EMR `67ad41c3997b810b0a6b779155f7d9dd57928074`,
Frax `f5e87ab59a0b82ba43095e882c1b88c9b0dacf07`, JAX 0.9.1,
NumPy 2.5.5, Linux x86-64 CPU. Generation uses
`OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` and
`XLA_FLAGS='--xla_cpu_scheduler_type=CPU_SCHEDULER_TYPE_MEMORY_OPTIMIZED --xla_cpu_multi_thread_eigen=false'`.
The original `jax.jit(task.linearize)` returns its unchanged J, desired and
weight arrays. No observed intermediates were added to its outputs.

The new `test_no_slip_trajectory_reference.cpp` reads the original point
configuration and q/contact arrays, reconstructs native FK, point positions
and point Jacobians, and then calls native NoSlip. All three output arrays
are compared using `memcmp`, including signed zero; there is no tolerance.
The test separately reports J, desired, weight and differing frame counts.
This verifies the standalone task compilation context; whole-QP/retarget
fusion remains the main task's separate acceptance responsibility.

Full oracle fixture: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/no-slip-trajectory/dance3945.bin`.
Repository fixture: `native/emr/locomotion/fixtures/no-slip/dance100.bin`,
100 uniformly sampled original frames including both endpoints.
The adjacent JSON files contain the hashes, dimensions and sampling indices.
All Python generators remain outside the checkout.

Build only the new executable in the independent
`/home/ubuntu/HPX_LOCO_2/htmr-deps/build-targets-exact` build. External CMake
injection adds this test target; repository CMake was not changed for this
verification task. Main can register it with:

```cmake
add_executable(htmr-test-emr-no-slip-trajectory-reference
  test_no_slip_trajectory_reference.cpp)
target_link_libraries(htmr-test-emr-no-slip-trajectory-reference PRIVATE
  htmr-emr-locomotion-rows)
add_test(NAME emr.no_slip_dance100_exact_reference
  COMMAND htmr-test-emr-no-slip-trajectory-reference
    ${CMAKE_CURRENT_SOURCE_DIR}/../kinematics/fixtures
    ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/no-slip/dance100.bin)
```

The full reference uses the same executable with the external binary path.
No body model is needed at verification time: q and original contact weights
are frozen, and the test exercises robot kinematics and the task directly.

Both runs passed bitwise. The full 3945-frame run checked 9,389,100 J values,
268,260 desired values and 268,260 weights: 9,925,620 values total, zero
differences and zero differing frames. The 100-frame fixture checked 238,000 J,
6,800 desired and 6,800 weight values, also zero differences. Exact runner output
is saved in `docs/evidence/ubuntu-no-slip/dance3945.txt` and `dance100.txt`.

After the integration-context API changes, the runner was rebuilt against
current native sources in the independent build and both fixtures were rerun.
The same full and sampled counts remain bitwise exact. Updated output is in
`dance3945-current.txt` and `dance100-current.txt`; `provenance-current.json`
records current source/runner hashes, verified input hashes and exact commands.
No production NoSlip changes were required.

The sampled fixture covers every one of the eight distinct contact-weight
values in the full clip, including their distinct floating-point encodings.
For the two feet respectively, its zero-contact counts are 32/23, full-contact
counts 46/54 and transition counts 22/23. It is suitable for a standalone
original-compiled-context regression gate. It does not claim whole-Offline or
whole-QP fusion parity; those contexts remain separately audited.

## Prepared-target reference requested by main

The complete 682,491-value prepared-target reference is
`native/emr/locomotion/fixtures/targets/dance3945-compiled.bin`.
Its report is `docs/design/ubuntu-prepared-targets.md`, with detailed counts
in `docs/evidence/ubuntu-targets/parity.json` and successful commands in
`docs/evidence/ubuntu-targets/ctest-final.txt`. That reference uses real
retarget init/scan object kernels, not standalone preprocessing output.
