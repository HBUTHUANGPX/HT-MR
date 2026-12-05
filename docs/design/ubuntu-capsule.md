# Ubuntu capsule collision exactness

Scope: native capsule rows on the pinned Linux x86-64 CPU oracle. This is **not** acceptance of whole-retarget compilation, the QP solver, or the final retargeted trajectory.

## Reference and arithmetic

Reference source is EMR `67ad41c` (`extreme_motion_retargeting/tasks/locomotion/constraints.py`, `CapsuleSelfCollision` and `segment_closest_points`) and Frax `f5e87ab`. Exact full revisions, input hashes, CPU and environment are in `../evidence/ubuntu-capsule/provenance.json`. Oracle generation uses Python only outside the checkout; the native implementation has no Python runtime dependency.

The unchanged `jit(con.distances)(tf)` and `jit(con.rows)(q,{})` outputs were compiled with JAX 0.9.1. Compiler dumps were collected with `--xla_dump_to=... --xla_dump_hlo_as_text`; these include LLVM and emitted object files. Inspecting HLO or LLVM alone is insufficient: the x86 backend contracts multiply/add during instruction selection. The saved `.asm` files are disassemblies of the emitted objects, not inferred formulas.

The relevant generic arithmetic rules are:

* Three-component cross-dot reductions accumulate x, y, z with FMA. Squared-vector reductions round y*y first, then FMA x*x and z*z.
* The segment scalar formulas contract their multiply/subtract and multiply/add expressions.
* The four-pair vector loop computes closest-point x and y with FMA. Its z multiply is interleaved into a wider vector before addition, so z is not contracted. The scalar remainder contracts all three coordinates. This resolves pairs 371 and 530 without checking pair identity or values.
* Clearance uses uncontracted square/sum in the vector loop and contracted square/sum in its scalar remainder. The selected-point normal length uses contracted square/sum.
* The final direction/Jacobian dot uses an initial FMA with +0 in complete four-column vectors. Its remainder starts with multiplication, preserving negative zero. Ignoring this distinction leaves 12 signed-zero failures on the original pose.

Evidence kernels are saved under `../evidence/ubuntu-capsule/llvm/`. Return-point vector layout and reduction rules are explicit in `geometry.hpp` / `capsules.cpp`; contraction remains disabled globally by the existing target flags. No epsilon comparison, expected-value replacement, pair-specific correction, or disabled acceptance gate is used.

## Strict regression

The original `native/emr/tests/fixtures/linux-x86_64/capsule.bin` is unchanged. The existing test checks doubles with `memcmp`, so signed zero is significant. Selected pair indices must also match exactly. The test now supports an optional sequence trailer, preserving the original single-pose format: uint32 additional count, then each pose's q and the original clearance / selected / G / h record.

Additional frozen oracle fixtures in `native/emr/locomotion/fixtures/capsule/`:

* `g1-100.bin`: all 100 poses from the existing frozen FK/Jacobian input.
* `dance-100.bin`: 100 uniformly sampled poses from the original 3945-frame recorded dance trajectory.

Full 3945-frame reference is retained externally at `/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-dance3945.bin` (55,210,091 bytes); its hash is in provenance and `capsule-dance3945.json`. All 3945 q values come from the original trajectory, not the native trajectory. The capsule outputs are checked at each original q; this does not assert that native integration generates those q values.

Independent build: `/home/ubuntu/HPX_LOCO_2/htmr-deps/build-capsule-exact`, Release, body and HOI off, sysroot prefix `/home/ubuntu/HPX_LOCO_2/htmr-deps/sysroot/usr`. Build only `htmr-test-emr-capsule-reference`. Run its existing CTest `emr.capsule_linux_exact_reference`, or invoke the executable with the kinematics fixture directory and a sequence fixture path.

### CMake coordination for main owner

No CMake file was modified by this sidecar. Please add Linux x86-64 strict tests using the existing executable:

```cmake
add_test(NAME emr.capsule_linux_100_exact_reference
  COMMAND htmr-test-emr-capsule-reference
    ${CMAKE_CURRENT_SOURCE_DIR}/../kinematics/fixtures
    ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/capsule/g1-100.bin)
add_test(NAME emr.capsule_linux_dance100_exact_reference
  COMMAND htmr-test-emr-capsule-reference
    ${CMAKE_CURRENT_SOURCE_DIR}/../kinematics/fixtures
    ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/capsule/dance-100.bin)
```

The existing single-pose test remains required. The full trajectory reference is external and can be exercised with the same executable. Numeric results and any unresolved shape/context cases are recorded in the evidence directory.

## Broader shape validation

No-top-k `rows` shares its contracted normal length with h, whereas the separately requested `distances` output retains its own compiled reduction. Therefore clearance and h are deliberately evaluated in their respective original contexts. Its closest-point coordinates all contract in the fused downstream kernel. This is a source/compiler distinction, not a data-dependent adjustment.

Short shape compilation was inspected for every pair count 1 through 17. The pinned vectorizer emits complete four-pair batches, but skips vectorization below 16 when a scalar remainder is needed. `vectorizer-shapes.json` records the emitted-code observations. The implementation expresses that loop-layout rule generically. A single output row uses a fused dot reduction initialized with +0 in all columns; other row counts use the elemental dot's scalar-column remainder.

Strict extended runs cover 100 poses each with 1, 3, 4, 5, 31, 32, 33, 544 and 545 pairs without selection, and 545 pairs with 1, 3, 4, 5, 31, 33 and 544 selected rows. The existing default 32 selected rows is covered by the frozen original pose, both 100-pose sequences and all 3945 recorded poses. All these runs require exact doubles and exact pair indices. The compact boundary fixtures `capsule-shape-all-{1,5,31}.bin` and `capsule-keep-1.bin` are retained in the checkout; larger exploratory references remain in `/home/ubuntu/HPX_LOCO_2/htmr-oracle/` with hashes recorded in the results manifest.

Main can add the four compact boundary fixtures to CTest with the same two-argument executable invocation shown above. No CMake changes were made here. The acceptance matrix is `../evidence/ubuntu-capsule/results.json`.

Remaining limits: these are the pinned Linux x86-64/JAX 0.9.1 CPU, G1 35-velocity capsule contexts. Other CPU compiler profiles and other robot dimensions are not asserted bitwise identical. Whole-retarget fusion and final trajectory integration remain the main task's acceptance work. There are no unresolved mismatches in the reported capsule matrix.

Final verification: 20 strict matrix runs compared **14,085,462 floating-point values with zero bitwise differences**, including positive/negative zero, plus exact selected-index checks. Both `emr.capsule_linux_exact_reference` and `emr.geometry_rows` passed in the independent build. `SHA256SUMS` binds the scoped implementation and retained binary fixtures to this evidence. `git diff --check` passed for the scoped tracked changes. Nothing was committed or pushed.
