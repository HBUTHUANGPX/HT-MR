# Recorded SMPL-X prepared targets: strict Linux CPU parity

## Result and scope

The complete 3945-frame `dance1_subject2.npz` preparation now matches the original real retarget init/scan contexts bitwise: **682,491 doubles, zero differences**, including six clip parameters. This includes all 165,690 position values, 497,070 rotation values, 7,890 contact weights and 11,835 root velocity values. Both the initial and scan object kernels were independently replayed for all frames and produce identical target arrays.

This is prepared-target acceptance, not whole-QP, integration, solver, or final retargeted-trajectory acceptance. No full original retarget was rerun. The original OfflineRetargeter was only compiled at its real single-clip, bucket-128, padded-3968-frame shape. Its unchanged emitted object files were linked and called externally; no diagnostic outputs or callbacks were added to the original program. There is no Python dependency in the native path.

## Root cause and fix

The full native armed pose and smoothed pose arrays were already exact (386,610 values per stage). The first real discrepancy was stance locking: 7,468 horizontal coordinates differed, producing 6,968 differing target position coordinates. Rotations, contact weights and root velocities were already exact.

Two arithmetic differences in `contacts.cpp` caused the mismatch:

1. The original NumPy mean of a strided `[time, xy]` pose view reduces in chronological order. Eigen's `colwise().mean()` used vector/pairwise reduction. Explicit chronological accumulation and division removed all but 84 locked-coordinate differences / 75 target differences.
2. The original ramp is `x**3 * (10 - 15*x + 6*x**2)`. Its evaluation rounds `x*x` before multiplying by six; it is not `6*x*x`. In NumPy 2.5.5 on this CPU, array power uses `DOUBLE_power_X86_V4` / `__svml_pow8_ha`, including masked tails. Neither repeated multiplication nor scalar libm `pow` is bitwise equivalent. The exact upstream standalone SVML object plus original polynomial ordering removes the remaining differences.

`numpy_power.S` prefixes the exported symbol of the unmodified, licensed upstream source. The assembly object has no undefined symbols and links without Python/NumPy. CPU dispatch requires AVX-512 F/DQ/BW/VL; other CPUs retain scalar libm behavior without claiming this frozen profile's bitwise results. Source commit, license and hashes are in `native/emr/locomotion/vendor/svml/README.md`.

Production edits in this task are limited to `contacts.cpp`, the required new `numpy_power.S` and its vendored source/license, and the requested locomotion CMake linker integration. `targets.cpp`, `prepared_frames.cpp`, `smoothing.cpp`, `human_frames.cpp`, and `HumanFrameOptions` were not changed. The actual-target rotation FMA policy is preserved. No main-owned solver, kinematics, engine, or integration source was changed.

## Why the diagnostic root-z difference remains

The original standalone `jit(preprocess)` is a different compilation context. Before this fix it showed five first-frame position differences: root z and two ankle xy pairs. The actual init/scan objects showed only the four ankle values. After the fix the standalone diagnostic still differs at first-frame root z by one ULP; the actual compiled root is exact. Do not change root arithmetic to erase that diagnostic difference.

The original root/upper update, hip reduction, rotation dot, leg scatter and final subtraction kernels were replayed without recompiling their LLVM. The init and scan quaternion-to-matrix graphs were also canonicalized and asserted equal, matching XLA's deduplicated object. Scan consumes the original 3967-frame tail and frame index. The original emitted subtraction is reused to materialize target positions for inspection; downstream scan consumers retain this subtraction before robot-target subtraction. Selected LLVM and assembly evidence is in `docs/evidence/ubuntu-targets/llvm/`; the complete original HLO and object dump remain outside the checkout.

## Tests and fixtures

`test_prepared_targets_reference.cpp` exercises the public native motion loader, SMPL-X body model, configuration/scaling, arm frames, smoothing, stance locking and prepared targets. It compares all 3945 frames and six ClipParams using `memcmp`; signed zeros are significant. The fixture uses original init for frame zero and original scan for subsequent frames (both also checked identical for every frame).

`test_stance_reference.cpp` exercises 36 cases / **20,676 doubles**, all exact: both full recorded ankle tracks, fixed-seed random clips, short and long contacts, overlap/truncated boundaries, and ramp lengths 0 through 128. Expected values are from the unchanged original `lock_stance_targets`. The recorded fixture's minimum contact duration is the actual config value **3**. An initial fixture header used 4; only that input metadata was corrected from the original config, not the expected coordinates or native comparison.

Frozen binaries and SHA-256 metadata are in `native/emr/locomotion/fixtures/targets/`. `dance3945-compiled.bin` includes the entire 3945-frame output. The original motion remains `sample_data/lafan1_smplx/dance1_subject2.npz`; model directory is `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets`.

Independent Release body-enabled build: `/home/ubuntu/HPX_LOCO_2/htmr-deps/build-targets-exact`. After main requested the linker integration, the Linux x86-64 ASM source was added to `native/emr/locomotion/CMakeLists.txt` and independently reconfigured/linked successfully. Main-owned `native/emr/CMakeLists.txt` was not touched. External `recorded-targets/inject.cmake` adds the strict tests only to this independent build (and skips assembly injection once the repository entry exists). Tests `sidecar.stance_exact` and `sidecar.prepared_dance3945_exact` passed; complete commands and counts are in `docs/evidence/ubuntu-targets/ctest.txt`. Execution uses `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1`.

## Main CMake integration

The linker fix is implemented and verified in the Linux x86-64 branch of the locomotion CMake file:

```cmake
enable_language(ASM)
target_sources(htmr-emr-locomotion-rows PRIVATE numpy_power.S)
```

Strict test targets:

```cmake
add_executable(htmr-test-emr-stance-reference test_stance_reference.cpp)
target_link_libraries(htmr-test-emr-stance-reference PRIVATE htmr-emr-locomotion-rows)
add_test(NAME emr.stance_linux_exact_reference
  COMMAND htmr-test-emr-stance-reference
    ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/targets/stance-reference.bin)

# Body-enabled builds, with the available SMPL-X model directory configured.
add_executable(htmr-test-emr-prepared-targets-reference test_prepared_targets_reference.cpp)
target_link_libraries(htmr-test-emr-prepared-targets-reference PRIVATE
  htmr-emr-locomotion-rows htmr-emr-motion)
# Arguments: repo root, motion NPZ, model directory, frozen compiled targets.
```

The recorded test requires body support, available licensed model assets, and this pinned Linux x86-64 CPU profile. Keep it separate from standalone-vmap diagnostic tests. All new test oracles and probe Python scripts remain outside the checkout; their absolute paths and hashes are recorded in provenance. No commits or pushes were made.
