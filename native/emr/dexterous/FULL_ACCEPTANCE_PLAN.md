# Full hand acceptance continuation

Pinned EMR 67ad41c. User explicitly requests continuing beyond partial tests.
Only dexterous source changes; independent ubuntu-dexterous build; no commits.
Execute with source-pinned external oracles and independent strict gates.

- [ ] Native full SMPL-X surface LBS (all 55 poses, hand mean, expression,
  template), global fingertip binding and skinning-part/flat-pose region labels.
  Check both sides and all raw surface values against original model evaluation.
- [ ] Original contact sources, activity cleanup, anchor force balance and raw
  object geometry/part preparation; wire concrete data into mapping API.
- [ ] Original filter, surface polish/window and coupled two-hand schedules.
- [ ] Reproduce and eliminate rows, geometry kernel, full geometry,
  preparation and four-frame strict numerical differences independently.
- [ ] Real model/raw inputs through all stages and complete trajectory comparison;
  retain every failing strict gate until fixed. No tolerance-based acceptance.

Ruling: existing UMR SmplxModel::forward deliberately zeros face and hand poses;
it cannot implement this task's full surface input. Keep UMR unchanged and add
an isolated full-pose ATen surface adapter under dexterous using existing native
NPZ/tensor APIs. Preserve original smplx model construction casting and LBS order.
The reference hand adapter is MANO; SMPL-X whole-body extraction is an explicit
extension using its original skinning-part rule and human.hand label functions,
not a claim that SMPL-X and MANO meshes are interchangeable. Source fixture must
record this distinction. No MANO model/actual GRAB clip found in available assets.

Coordination: tool discovery exposes desktop threads, not named subagent tools;
Schrodinger is not in returned thread inventory. Read shared HOI headers directly
and avoid edits there. Native human API currently exposes joints only; no change
is needed for a scoped full-pose surface implementation.

## Execution evidence

- Full55 surface test started RED with unimplemented surface; first real-neutral
  three-frame all-vertex/joint/bilateral-binding comparison passed byte-exact with
  nonzero expression and non-flat hand mean. External oracle uses pinned
  human.smplx.create_body_model, not default float32 constructor promotion.
- Fixed-model apex test RED (first-frame reselection ignored the binding) then
  GREEN after respecting HumanHandSurface.apex_vertices. Three-mm normal
  neighbourhood remains based on motion frame zero as the source requires.
- hand_labels.hpp now implements source flat-rest MANO-part labelling and generic
  world-keypoint/surface adapter. RED stub -> GREEN exact regions/palmar/apex on
  both real SMPL-X hand submeshes. This validates the formula, not licensed MANO.
- HOI agent 01a23edc-43f2-7fb0-8c43-e06da0c19e27 is now reachable and owns
  mano.hpp model/LBS + real dataset loaders. User-authorized API coordination sent.
  No HOI edits here; both agents confirmed absent MANO/actual HOI clip assets.
- Rebuilt latest shared kinematics/solver: rows strict still 3029/11560;
  four-frame pose strict still 108/112, max3.97505e-7. Numerical work remains.
- Geometry-kernel strict 372/372 now exact with pinned NumPy ILP64 LAPACK/BLAS,
  SIMD argsort, and original consecutive-edge triangle normals. Main's nonbyte
  8/372 failure was an absent SIMD-sort profile, independent of shared robot FK.
- SMPL-X full surface flat-hand/template branches each 122723 values exact;
  generic MANO flat-rest labels adapter is shared with HOI via hand_labels.hpp.
- Original activity cleanup/nominal/balance/pressure 31-frame fixture exact;
  source-to-anchors pipeline tolerance passes, strict initially 300 differences,
  reduced to 70 after BLAS patch weights and source einsum summation order.
  Further constructor-normalization and snap diagnostics are in progress.
- Contact sources now implement triangle closest point, pinned spatialindex
  candidates, original NumPy SIMD tie ordering, double-sided ray parity with
  PCG64 random retry, ATen exact winding, Manifold 3.5.5 shell union, moving
  object frames and multi-body minimum/union. Closed/open/overlapping-shell
  source fixture 756 values passes both tolerance and byte-exact gates.
  Large open-mesh region-grid branch still explicitly unsupported; do not claim
  arbitrary object completion. Manifold unavailable/failure uses the original
  documented fallback and returns its flag.
