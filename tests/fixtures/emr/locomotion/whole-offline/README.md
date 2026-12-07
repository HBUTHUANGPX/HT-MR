# Scoped whole-Offline original-object tests

These fixtures validate only the selected-normal and violation-cost compiler
contexts described in `docs/design/ubuntu-whole-qp-context.md`. They do not
validate a solved trajectory. No Python source/runtime is needed to run them.

`capsule-initial.bin` uses the existing capsule fixture format. Geometry, gain
and penalty come from the existing standalone fixture; q, clearance, selected
indices, G and h come from the frozen whole original object at QP0. The default
native API reproduces 12 differing G entries (1,697 checked values); the explicit
`CapsuleNormalContext::WholeOfflineSelected32` matches every byte. Clearance,
selection, point Jacobians, final dot and h retain their original implementation.

`kernels.bin` is little-endian: four uint32 values (version=1, cases=556,
selected=32, constraints=372), then each case contains binary64 pa[32][3],
pb[32][3], h[372], penalty[372], expected_lengths[32], expected_violation[1].
The first 44 inputs are recorded convergence states; the remaining 512 use
NumPy default_rng seed 42197 with finite mixed exponents. All expected values
were replayed through original maximum_sqrt_fusion.5 and bitcast_dot_fusion.8
object code, independently of native arithmetic. Recorded expected values were
also cross-checked against the previously frozen kernel probes. Source/fixture
absolute paths, sizes and SHA256 hashes are in provenance.json. The external
freezer remains outside the repository at the path recorded in that manifest.

## Main-owned CMake wiring

Suggested targets (not added to shared CMake by this scoped patch):

```cmake
add_executable(htmr-test-emr-whole-offline-capsule test_whole_offline_capsule.cpp)
target_link_libraries(htmr-test-emr-whole-offline-capsule PRIVATE htmr-emr-locomotion-rows)
add_executable(htmr-test-emr-whole-offline-kernels test_whole_offline_kernels.cpp)
target_link_libraries(htmr-test-emr-whole-offline-kernels PRIVATE htmr-emr-locomotion-rows htmr-emr-diffik)
```

Enable on the verified Linux x86_64 profile with HTMR_EMR_XLA_AVX_GEMM=ON.
Use the project's -ffp-contract=off -fno-fast-math flags. Commands, with R set
to the repository root and BIN to the main build's executable directory:

```sh
"$BIN/htmr-test-emr-whole-offline-capsule" "$R/native/emr/kinematics/fixtures" "$R/native/emr/locomotion/fixtures/whole-offline/capsule-initial.bin"
"$BIN/htmr-test-emr-whole-offline-kernels" "$R/native/emr/locomotion/fixtures/whole-offline/kernels.bin"
```

The completed isolated build can be rerun directly:

```sh
cmake --build /home/ubuntu/HPX_LOCO_2/htmr-build-whole-offline-scoped/out -j4
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-build-whole-offline-scoped/out --output-on-failure
```

All 19 scoped tests passed, including seven standalone capsule fixtures,
standalone cost/vector/weighted-vector/Gram, generic assembly and five small
assembly fixture sets. New tests check 17,792 lengths and 556 costs exactly,
explicit/default standalone equivalence, and rejection of unproved shapes.
The default cost differs from the whole oracle on 422/556 cases. QP0 whole
capsule checks 1,697 values exactly. An additional external profile-off build
checks standalone success and rejection of the whole cost context.

## Runtime integration boundary

Main must pass CapsuleNormalContext::WholeOfflineSelected32 only for the
original whole-Offline top_k selection of exactly 32 rows (not an all-pairs
32-row call), and ViolationCostContext::WholeOffline372 only for its 372-row
constraint cost with the pinned XLA profile. Old overloads remain standalone;
there is no implicit shape/frame/value dispatch. Unsupported explicit contexts
throw invalid_argument. The fixed-size detail helper is the exact kernel used
by capsule_rows and tested against independent original object outputs.

The two scan substeps have the same selected-normal kernel; their original
violation cost is dead code. No claim is made for other compiled shapes, robots,
compiler versions, nonfinite inputs, FK normalization or full trajectories.
The unchanged consumer-context baseline of 97,696 q mismatches in full3945 is
not resolved by these local tests. Main owns engine selection, quaternion
consumer plumbing, CMake integration and full trajectory validation.
