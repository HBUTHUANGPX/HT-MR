# URDF mimic kinematics — 2026-12-04

Core implementation and independent tests are ready. No shared build, runner/profile,
existing oracle, fixture or comparison tolerance was changed. Production consumers have
an explicit small integration patch at `../htmr-full-closure/mimic/consumer-integration.patch`;
this worker did not overwrite those shared files. This is not full milestone-5 closure.

## API and semantics

`RobotJoint::coordinate(independent_q)` evaluates its resolved affine map; fixed joints
return zero and ordinary joints return their original coordinate directly. `is_mimic()`
distinguishes dependent joints. `actuator` is the ultimate independent coordinate index;
`multiplier` and `offset` describe the flattened chain. `joint_order()` remains the supplied
independent order. `has_mimic()` identifies the additional Jacobian reduction path.

Mimic dependency resolution is independent of XML and kinematic order. It detects cycles
(including zero-multiplier cycles), missing sources and fixed sources. Negative and zero
coefficients, chained offsets and default coefficients are supported. Limits intersect all
physical joint intervals pulled back to the independent coordinate; velocity limits divide
by the absolute coefficient. Zero-coefficient joints constrain only their constant position.
Infeasible intervals and out-of-range constants fail explicitly.

For mimic models Jacobians are computed in physical coordinates, shifted to the requested
local point, and then projected to independent DOFs in a deterministic fused dot. Non-mimic
models retain the prior path, including signed zeros and all three FK contexts.

## Original boundary and evidence

The local unchanged frax parser does **not** reduce mimic: an independent-only order is
rejected, whereas including every physical joint allocates every joint its own DOF. EMR's
Torch KinematicTree supports direct mimic only; chained sources are not in its independent
joint map. Therefore chain resolution/limit intersection are explicitly native extensions,
not claims that frax already implemented them. Original comparison uses unchanged frax on
expanded coordinates followed by explicit JAX Jacobian projection; original files are unmodified.

- Red: previous native rejects `<mimic>` (`red.log`).
- Green: 25 configurations, three FK contexts, origin/nonzero local points: 58,800 exact
  values against expanded native kinematics, plus independent finite-difference derivatives.
- Unchanged original frax expanded FK/Jacobian + JAX projection: 9,600 values, zero bit differences.
- 13 related CTests pass, including G1 FK/Jacobian, targets, sphere and stance strict gates;
  repeated with OMP/MKL 16 threads. The original-source Python profile only affects the oracle.
- All Python tooling and outputs are external, under `../htmr-full-closure/mimic`.

## Asset verification

All eight EMR robot configs were inventoried. Real URDFs: G1 (29 DOF), H2 (31), SHARPA
(22); both body+SHARPA models generated using unchanged original `combined_urdf_text`
(73 and 75 DOF). Five configurations each exercised all links natively.

Original expanded FK/Jacobian comparisons: H2 36,890 / G1 32,770 / SHARPA 20,240 values
all bit-exact. The two combined models have 4,361 and 4,355 bit differences respectively,
maximum absolute errors 2.22e-16 and 2.50e-16. A separately compiled task-start robot reproduces
all these differences; **457,000** compared values are unchanged before versus after mimic.
These combined-model comparisons are not advertised as exact acceptance, and no tolerance
was relaxed. Further attribution of their existing fixed-mount arithmetic is separate work.

Dex5, G1+Dex5 and H2+Dex5 remain missing real Dex5 URDF assets. Searched paths and absolute
asset paths, sizes, hashes, per-frame results and original errors are in `assets-result.json`,
`all-urdf-paths.txt`, `asset-before-after.json`. Search included `/home/ubuntu/HPX_LOCO_2`,
`/home/ubuntu/.cache`, `/mnt`, `/media`. No assets were requested from the user.

## Integration

Apply the external consumer patch: configure validates only independent joint names;
sphere eager FK and hand initializer use `coordinate`; production geometry excludes mimic
joints from independent ordering. The patch preserves ordinary-joint values. Kinematics CMake
registers `emr.kinematics_mimic`; no locomotion/dexterous CMake was edited.

Commands, source/evidence hashes and exact counts: `../htmr-full-closure/mimic/result.json`.
No commit, push or audit archive was made.

## Follow-up: combined fixed-mount arithmetic closure (2026-12-04)

The preceding 4,361 / 4,355 combined-model differences are now closed for the
original five frozen configurations per model. The historical failed evidence
is retained unchanged. The cause was static fixed-link folding, not larger-DOF
Jacobian einsum: original frax merges the mount into the next joint origin during
URDF loading, whereas native previously evaluated the fixed mount in world space
on every FK call. These mathematically equivalent parenthesizations round
 differently. Injecting original merged matrices/parents into an external probe
removed all differences; native static folding independently reproduced that result.
A URDF serialize/reparse probe was unsuitable for bit-level attribution because
its matrix-to-RPY round trip itself introduced differences; its logs are retained.

`robot.cpp` now caches folded FK origins and parents separately, leaving public
physical joints, fixed-link names and ancestry intact. All three core FK entry
points use the cache. Jacobian arithmetic, runner/profile, original fixture values
and tolerances were not altered. This changes `RobotKinematics` layout: recompile
consumers together with the library. Helpers that independently implement FK over
raw `joints()` retain their own numerical context; this change does not silently
rewrite them.

New native regression `emr.kinematics_combined_fixed_exact_reference` consumes
`fixtures/linux-x86_64/combined-fixed/original-v1.bin`, packed directly from the
pre-fix original NPZ arrays (no new expected-value computation). The consistent
pre-fix binary fails with exactly 8,716 bit differences; current source passes
367,100 comparisons. It also checks retained fixed-link queries are finite;
those fixed-link values are not claimed to have an original byte-exact fixture.

After recompilation in the external mimic build:

- 14/14 relevant CTests pass in default and OMP/MKL 16-thread environments,
  including unchanged G1 100-case / 655,400-value reference, mimic, targets,
  both sphere exact contexts and stance.
- Five available robot models against the existing original arrays:
  457,000 values, zero bit differences (including both combined models).
- Existing unchanged frax expanded mimic/projected Jacobian reference:
  9,600 values, zero bit differences.

Evidence and exact commands:
`/home/ubuntu/HPX_LOCO_2/htmr-full-closure/mimic/combined-context/result.json`.
This closes the identified combined-model FK/Jacobian fixture gap only. It does
not establish full trajectories, Dex5 assets, arbitrary batch compiler contexts
or all-robot production acceptance. No parent consumer source, shared
locomotion/dexterous CMake or main build was modified by this follow-up.

### Additional batch context check

External `htmr-full-closure/mimic/batch-context-20261204/summary.json` records
32 new random configurations per combined G1/H2+SHARPA model, half with general
root quaternions. Unchanged original per-frame JIT and vmap32 FK/separate
Jacobian JIT both match native: 4,698,880 compared values, zero bit differences.
This supplements the fixed-mount closure and does not claim whole-solver or
complete trajectory equivalence.
