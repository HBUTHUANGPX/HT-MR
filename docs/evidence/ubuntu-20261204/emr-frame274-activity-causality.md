# EMR frame 274 activity context: causal finding

Date: 2026-12-04. Scope: external original-object diagnosis of the first q divergence in the recorded dance3945 Whole Offline scan-context run; targeted native regression fixture. No production files beyond the previously agreed `native/emr/locomotion/pipeline.cpp` were changed. No main build or full trajectory was run by this probe/test work.

The original HLO activity is `multiply_maximum_fusion`: it takes the max over 545 pair activities and the decayed prior 35-coordinate activity. Its upstream `maximum_sqrt_fusion.3` computes fused closest-point coordinates and fused squared norm. The pipeline callback instead consumed `CapsuleRows.clearance`, which belongs to the distance-ranking path. At frame 274, captured real native geometry showed 66/545 `clearance` entries differing from original HLO activity clearance; pair 317 is the relevant winner for coordinates 18–23. The same `capsule_rows(..., max_rows=-1, gain=1, penalty=1)` call's `rows.h` exactly matches all 545 original HLO clearances. Applying the unchanged local activity reduction to those rows produces all 35 expected activity values bitwise. This identifies the causal source as the pipeline's selected distance output, rather than `local_collision_activity`'s threshold, mask, decay, or maximum logic.

Frame 273 state inputs q, warm x/z, history, previous activity and both QP/integration substeps match original exactly. In frame 274, replaying the native activity reproduces native substep-0 P/c (6/3 differences), then downstream divergence. Substituting the original activity into the same original-object QP/solve/integration replay makes frame 274 final q match the frozen original q exactly (36/36); this counterfactual retains the recorded frame inputs. The production correction selects `rows.h` only for `EngineProfile::WholeOfflineLinuxX64`, retaining `rows.clearance` in Standalone.

The new `test_pipeline_activity.cpp` calls `retarget_prepared` and lets its real activity lambda execute. GNU ld wraps `retarget_target_frames` solely to intercept the callback at the engine boundary, invoke it with each recorded q/prior-activity, and compare its output to fixture values. It exercises Standalone, WholeOffline, then Standalone again over frames 273–275 (9 callbacks, 315 doubles). Frame 274 distinguishes profiles. The whole expected arrays were independently replayed from the frozen original object; legacy expected arrays are the captured pre-fix native callback output, so Standalone compatibility is checked without mislabeling native data as the whole-object oracle.

Independent verification, in `/home/ubuntu/HPX_LOCO_2/htmr-oracle/frame274-context/native-activity-test/`:

- `red.log`: pre-fix pipeline failed as intended, exactly six differences at frame 274 coordinates 18–23.
- `green.log`: corrected `pipeline.cpp`, 9 callbacks / 315 doubles / 0 differences.
- `library.log`: linked against the existing locomotion static archive, 9 callbacks / 315 doubles / 0 differences.
- `red-green.json`: exact compile/link/run argv, working directories, return codes, output and source hashes.
- `activity-validation.json`: direct activity and allrows-vs-clearance comparisons on frames 273–275.
- `chain-activity-report.json`: both two-substep causal replay branches and q comparison.
- `activity_diagnose.py`, `chain_activity.py`, `validate_activity.py`, `build_activity_test.py`, `freeze_activity_fixture.py`: reproduction scripts.
- Raw trace: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/frame4-context/scan-trace.bin`; parser output: `frame274-context/native.npz`; exact original node cache: `frame274-original-intermediates.npz`; actual pipeline geometry outputs: `geometry-h.bin`.

The user-reported full-run result is separately preserved at `emr-recorded-dance3945-activity-context.json`: 142,020 q doubles, zero differences, zero nonfinite. The causal probe did not rerun that trajectory.

The fixture directory `native/emr/locomotion/fixtures/whole-activity/` contains `activity.bin` and `provenance.json`. The provenance records absolute paths, sizes and SHA-256 for independent oracle objects, HLO, raw wrapper trace, parser, fixture source configuration, and generator. The fixture is intentionally limited to the observed 36-capsule / 545-pair / 35-velocity shape and three captured frames. It contains no extrapolated shape claim.

## Main-thread CMake registration

No CMake file was edited. Suggested registration, linking the test to `htmr-emr-locomotion-rows`:

```cmake
add_executable(htmr-test-emr-pipeline-activity test_pipeline_activity.cpp)
target_link_libraries(htmr-test-emr-pipeline-activity PRIVATE htmr-emr-locomotion-rows)
add_test(NAME emr.pipeline_activity_context_exact
  COMMAND htmr-test-emr-pipeline-activity
    ${CMAKE_CURRENT_SOURCE_DIR}/../kinematics/fixtures
    ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/whole-activity/activity.bin)
target_link_options(htmr-test-emr-pipeline-activity PRIVATE
  "-Wl,--wrap=_ZN4htmr3emr22retarget_target_framesERKNS0_15RobotKinematicsERKN5Eigen6MatrixIdLin1ELi1ELi0ELin1ELi1EEERKSt6vectorINS0_11EngineFrameESaISA_EERKNS0_14EngineSettingsERKSt8functionIFS6_S8_S8_EE")
```

The test relies on this Linux GNU ld symbol-wrap spelling and the same native ABI as `retarget_target_frames`; keep it in the Linux x86_64 test registration area. The static-archive registration-style link was exercised against the current build archive and passed. CMake itself was not changed or reconfigured here.
