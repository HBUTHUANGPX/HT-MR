# Dexterous cost rows: Linux reference fixture

`cost_rows_67ad41c.txt` was generated on Ubuntu/x86_64 using the unchanged
`model.merged_rows`, `FastModel.jacobian`, and `model.card_cost` functions from
EMR commit `67ad41c3997b810b0a6b779155f7d9dd57928074`.

Oracle: `/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python`, Python 3.12,
NumPy 2.5.5, JAX/jaxlib 0.9.1, float64, CPU. Frax is pinned to
`f5e87ab59a0b82ba43095e882c1b88c9b0dacf07` (the reference project's pin).
The original functions execute normally through JAX; this is not a frozen
whole `make_engine` JIT program or a robot trajectory.

The external generator is `/tmp/htmr-cost-rows-oracle.py` (not part of HT-MR).
Its SHA256 is `7ade3a22c7b288b9625a72ac22c70a12229a25e00f34223dd379835f25483d57`.
The fixture SHA256 is
`7c4c86e5e73778a09c68cf13fe2f5cb5d43398c4d678fdaf69e3e4250c8ba438`.
No Python source, package, or runtime dependency is added to HT-MR.

Generation command:

```sh
EMR_JAX_CACHE=0 PYTHONPATH=/home/ubuntu/HPX_LOCO_2/htmr-reference-emr /home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python /tmp/htmr-cost-rows-oracle.py
```

Disabling the persistent compilation cache avoids stale cross-environment XLA
cache entries; it does not change the original formulas. An initial attempt
with the persistent cache emitted CPU feature warnings and then failed because
the synthetic model was missing `pad_pts_sq`. The completed generator provides
`pad_pts_sq`, `pad_valid`, and `solver_mask` and was rerun with the cache disabled.
The checked-in fixture comes only from that successful run.

## Boundary and coverage

Twelve deterministic synthetic prepared-geometry cases use NumPy RNG seeds
100 through 111. They exercise every row group, arbitrary world spatial
Jacobians with fixed-link origin offsets, fractional style/orientation weights,
inactive pads, previous-invalid pads, absent previous/object/two-hand state,
optional follow steps, per-joint priors, capsule point/parallel degeneracies,
unused object rows, and small-angle/principal-angle/chart-wrap branches.

The quaternion rotation magnitudes are 0.7, -0.9, 0, 1e-10, 1.998e-8,
2.002e-8, 0.0009, 0.0011, pi-1e-5, pi+1e-5, 1.3, and 0.4 radians;
one case uses the negated quaternion. Some previous/prior rotations are shifted
by +2*pi / -4*pi. Cases 0, 1, 8, 9, and 10 also run C++ central finite differences
with h=1e-7, using the source's frozen-aim sliding-contact model.

`HandModel`'s original selected-local, style, capsule, other-hand, selected-object,
and palm-gap methods run on these prepared arrays. Only the upstream FK methods,
`FastModel.kin`, palm selection, and full-surface depth query are supplied by the
harness. Each pad has a single valid sample, so CARD's original selection also
runs. All-surface depths include samples absent from the near-row subset.
Thus this tests the row/cost boundary, not FK, sample selection, object geometry
queries, model loading, or the end-to-end solver.

Reference tolerances are `2e-10 + 3e-13 * abs(reference)`; finite differences use
`2e-5 + 5e-7 * abs(analytic)` to allow subtraction error. These are new row tests;
no pre-existing reference tolerance or fixture is changed. This fixture proves
float64 numerical agreement, not byte-exact equality.

## Plain-text schema

Whitespace-delimited numeric values, row-major matrices; doubles use 17
significant digits. Header: magic 670041, number of cases (12).
Each case contains:

1. `nv L F T B C G pair_count other_count K palm_count depth_count follow fd`;
   other_count=-1 means absent; other counts match the public input structs.
2. margin; config values in header declaration order; has_previous, has_object,
   prior_translation_weight, prior_rotation_weight.
3. x (nv+1), previous_q (nv), prior_q (nv), prior_joint_weight (nv-6), and
   reference_step (nv) when follow=1.
4. Links: R(9), position(3), origin(3), linear(3*nv), angular(3*nv).
5. Pads: link, point, normal, anchor, direction, previous, palmar, shape(9),
   alpha, rho, active, previous_valid, orient_gate.
6. Tips: link, apex, belly, target_apex, target_normal, weight.
7. Bones: link, axis, target, weight.
8. Capsules: link, p0, p1, radius; self-pairs (2 indices each); other capsules:
   p0, p1, radius.
9. Object rows: link, point, normal, offset, valid.
10. Palm link; palm rows: link, point, normal, plane_offset, cover_radius.
11. All-surface depths, then expected main/object/hard vectors (size prefix)
    and their Jacobians (rows/cols prefixes).
12. Ten CARD values: reach, cone, anti_slip, style_tip, style_normal,
    style_bone, smooth, collision_self, collision_obj, total.

Original file SHA256 values:

- costs.py: `ae6ab019e7931defa6724a7b3706825baad5be696ffc44f9cf2621b79fbca168`
- model.py: `7921a96ff7c100bd2bc06485d0f04f3344ae1d9d1f17d6ca5daa5b8c5ca08fb4`
- solver.py: `3a06c3782889930f329074b577ab8e5bb90f7dd5b4ba747c5e20057dac0770ed`

## Prepared solver and real-hand continuation

`prepared_solver_67ad41c.txt` adds original-source Q/c/G/h, feasible/step bounds,
merit and Frax integration/project results for the same twelve row cases.
Generator: `/tmp/htmr-prepared-solver-oracle.py` SHA256
`b66b7333d6703fd89e3a05b4f9bcd29292db84e40b6a84a64414d18bcc1e8d95`.
Fixture SHA256:
`c481a1c38ab6877c0299296642334373aba536b979a2a88093460541313e75d8`.
Each case stores steps/cap override, size-prefixed lower/upper/velocity/retracted
vectors, four merit outputs, and dimension-prefixed Q/c/G/h/upper-step/lower-step.

The row executable now also supports `--byte-exact`; its separate CTest is a
real failing acceptance gate while bit differences remain. No existing fixture
or tolerance was replaced. See `sharpa/README.md` for the real 22-DoF hand
whole-step JIT trajectory fixture and its separate strict gate.

## Production preparation fixtures (2026-12-04, Linux)

Source commit `67ad41c3997b810b0a6b779155f7d9dd57928074`, clean reference checkout.
External-only generators:
- `/tmp/htmr-production-kernel-oracle.py`: original surface sampler and fitted shape operators.
- `/tmp/htmr-human-preparation-oracle.py`: original synthetic raw mesh (7 frames, 2144 vertices, 4115 faces), original human.hand helpers, contact.anchors.extract_anchors, GeometricInitializer with the shipped SHARPA GRAB thumb map, DexterousSetup.pad_anchors, FrameTargets.build, and original production geometry extra arrays.

These fixtures are **test-only**. `map_hand_motion` and `htmr-emr-hand-map` never read them. The thumb map is an unchanged source model parameter (`configs/dexterous/thumb_maps/sharpa_wave_grab_s1.json`), not a fitted native replacement. One synthetic frame is outside that map's training box; the native API reports `thumb_in_domain` explicitly. No actual human recording is represented by this fixture.

| File | SHA256 |
|---|---|
| production_kernels_67ad41c.txt | ee6d5652a131f7739df289270b0794f8903b60114dce07ca4f7efea2245763dd |
| production_extra_67ad41c.txt | 09966eb9f65f9afa82bddc6d3683b71bacde6dcc5a4a690a9cff19e90d7141d1 |
| human_preparation_67ad41c.txt | 1081c19a86565a8f9d1379d86c199420acfd50b539979db929242ea35d77df8e |
| sharpa_thumb_map.json | 344f93320f122567a90461f69e322956e41ee26b8ae67866f23bb97b1041e4d5 |

Generator SHA256: `928a7e8d610664397588aa56f558760dfe61bfdcde592aa43996f7acbe20a69f` (kernels), `9feb14f24971cbb31536bd0aadf89ee656360496382f310ad6a52adbbcf6af06` (human/extra). Python is confined to `/tmp` and the external oracle environment. No Python source or runtime was added to HT-MR.

### Raw SOMA NPZ command-line integration

`soma_cli/{motion.npz,surface.npz,mapping.json}` is a three-frame synthetic
input, generated externally by `/tmp/htmr-hand-cli-input.py` from the same pinned
`build_hand().sequence` and public SOMA joint names/parents. The neutral synthetic
hand is embedded into a prepared SOMA rest skeleton and translated 1 mm/frame.
The surface contains raw vertices/faces/region/palmar labels/contact weights;
there are no derived robot tables, targets or expected solver poses. Mapping
selects SOMA thumb joints 1/2/3/End and other fingers 2/3/4/End. This tests native
NPZ dispatch and the complete available no-object raw path, not source trajectory
parity or a real SOMA recording. The original SOMA identity evaluator is not used.

SHA256:
- generator: `cdf74c3994280b31ddae8a857ce33fbbd502b8ee3552684f53efb8f835005909`
- mapping.json: `6167123f2ed04bff28f61346e2225a1374e76b57d9f32fbacd9d0388b48abc14`
- motion.npz: `e9809494c3c41c3f4263b8fcbf5c18045ee4b12f2ba194a56adb7dc081a4b3b1`
- surface.npz: `fb49a61ef542d3620ebfe367dc10397193189d13c57fdb26330a7347263b1fa6`
