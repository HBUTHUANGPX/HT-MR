# Actual OfflineRetargeter QP compiler-context audit

Status: all 44 recorded first-frame QP inputs have been audited. Three arithmetic context changes explain every whole-object versus standalone `_qp` difference across 644,732 output scalars. This is an identical-input audit, not a claim that native full trajectories pass. No production source or shared build directory was changed.

## Earliest confirmed difference

At QP0, original `module_0213.jit_batched` object replay versus the latest `/home/ubuntu/HPX_LOCO_2/htmr-oracle/convergence-trace.bin` gives:

| Field | Scalars | Bitwise differences |
| --- | ---: | ---: |
| initial q | 36 | 0 |
| P | 1,225 | 0 |
| c | 35 | 0 |
| G | 13,020 | 12 |
| h | 372 | 0 |
| cost | 1 | 1 |

G first mismatch is flattened index 12,498 (row 357, column 3): whole `-1.9171162636040856e-17`, native `-1.2904924647757013e-17`. Cost is whole `250461420.27507353`, native `250461420.2750735`. All fields are finite. These differences occur before the integration/FK discrepancy previously identified at candidate QP4.

## Three proven mechanisms

1. **Capsule normal reduction.** The whole-program `maximum_sqrt_fusion.5` (initial) / `maximum_sqrt_fusion` (while) consumes the selected `pa` and `pb` directly. For the actual 32 selected pairs, its vectorized squared length uses `(dx*dx + dy*dy) + dz*dz` without contraction. Standalone `_qp` materializes `pb-pa` first and its norm uses `fma(dz,dz,fma(dx,dx,dy*dy))`. At QP0 the selected points and all 3,360 Jacobian-difference entries are identical; five normal components differ and explain all 12 G differences. The final 1,120-value capsule dot is exact under the existing native dot formula. Do not change that final dot or point Jacobians to fix this issue.

2. **Violation-cost dot reduction.** Whole `bitcast_dot_fusion.8` / `.1` has four four-lane FMA accumulators over 368 rows, reduces the four vectors in order, horizontally reduces `(lane3+lane1)+(lane2+lane0)`, then processes the four-row epilogue with the partial sum in lane0. Native's current sequential FMA has a different order. At QP0, whole violation is `240727729.25681058`, sequential is `240727729.25681055`. The task-error reduction is identical. The original LLVM and direct object replay confirm the vector reduction.

3. **Integration quaternion consumer.** Mill's original-object evidence in [ubuntu-init-context.md](ubuntu-init-context.md) shows stored q remains exact, while FK consumes `raw/(norm1*norm2)` rather than `(raw/norm1)/norm2`. On the archived integration path, this affects candidate QPs 4, 7, and 23. Do not normalize the collapsed consumer quaternion again. This audit independently confirms those are the only candidates with additional P/c differences.

These are compiler-context policies. Do not select behavior by frame number, trajectory identity, or values in this fixture. Keep standalone and whole-program contracts separately named until callers select their actual original compilation context. Production integration belongs to main; ordinary forward and the independently diagnosed sanity forward must remain distinct.

## Complete 44-case comparison

The unmodified whole-object replay versus unmodified standalone `_qp`, on the same archived native path, differs in P: 1,520; c: 101; G: 9,019; h: 134; cost: 2 scalars. No nonfinite values occur.

A diagnostic counterfactual replaces only (a) the selected normal's reduction with standalone FMA, (b) the violation reduction with sequential FMA, and (c) the FK consumer quaternion with Mill's staged-normalization value. Every other fusion executes the original whole object. All **644,732 / 644,732 scalars and 5,157,856 / 5,157,856 bytes then match standalone `_qp`**, with no nonfinite values. This establishes that these three mechanisms account for the observed difference; it does not propose replacing whole-program semantics with standalone semantics.

## Provenance and replay boundaries

- External diagnostic root: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/whole-qp-context`.
- Frozen actual HLO: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/actual-3968.hlo`; original objects: sibling `dump/module_0213.jit_batched*`.
- `replay.py` evaluates dependencies with original object code and its original MLIR argument, alias, and workgroup contracts. Pure shape/copy operations and stable selection do not introduce floating-point arithmetic. Deduplicated kernels require identical canonical full-literal computation bodies. Runtime Gram uses the original JAX/XLA dot runtime on identical dimensions/layouts and PJRT_NPROC=32; it is not evaluated by native production Gram code.
- Large literals were recovered by recompiling the unmodified original object graph solely for constant export. All 19,540 instruction definitions match the frozen HLO after removing metadata; instruction scheduling order can differ. Arithmetic uses the original frozen objects.
- Standalone replay is independently checked against the actual standalone executable: all P/c/G/h/cost values at QP0 match exactly. An exploratory dump without the required single-thread Eigen flag is explicitly excluded under `wrong-flags-dump`; accepted standalone evidence uses the original single-thread Eigen profile.
- Latest main trace SHA256: `9143f0f72e239efe3f720b88b23a8d3b5e1b4fc7504ac68b0236b837653a4767`.
- Archived trace `/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/native-convergence-trace.bin` SHA256: `59624f0702007588fee2a208f8728df72b5205990903b3ada423746dee9ad1a9`. Both have 44 records and size 5,170,560 bytes. They already differ at QP0 in P28/c23/cost1; G/h/q match. Mill's 43 integration records correspond exactly to this archived trace, not the latest trace. All while-path claims here explicitly use the archived path.

## Remaining integration and acceptance work

Main needs to apply the three whole-program arithmetic policies, capture a new trace and matching integration inputs from one frozen build, and rerun whole-program trajectory comparison. This audit has not executed a corrected 3,945-frame or 5,771-frame native trajectory. Passing standalone `_qp` or these 44 counterfactual cases does not satisfy that acceptance condition. No user assets are requested.

Machine-readable evidence and external-file hashes are recorded in `docs/evidence/ubuntu-whole-qp-context/`. Python diagnostic sources remain outside the repository.

## Subsequent frames and both scan substeps

The later-frame `maximum_sqrt_fusion.2` and `.1`, initial `.5`, and convergence `maximum_sqrt_fusion` have identical canonical full-literal computation bodies and reuse the same original normal kernel. The selected-normal policy therefore applies to all four actual G1 QP contexts. There is no violation-cost dot in either scan substep: that unused result is eliminated, while the task-error reduction remains for P.

The audit additionally replays both scan QPs for 44 states (88 QPs), using prepared target frames 1–44, nonzero recorded velocity history for both substeps, nonzero prior local activity, and injected first-substep velocities. These are controlled identical-input cases, **not a solved trajectory**. The first substep consumes ordinary normalized stored q; the second consumes the integrated collapsed quaternion. Activity is evaluated at the beginning of the frame and reused, as in the original program.

Before substitutions, whole versus standalone differs in P: 1,517; c: 101; G: 10,773; h: 134 scalars. Replacing only the known capsule-normal and second-substep FK-consumer contexts makes **all 1,289,376 scalars / 10,315,008 bytes exact**, with no nonfinite values. Nonzero acceleration/local-smoothing references and both root-velocity branches are covered. No additional FrameTask, NoSlip, weighted-dot, or smoothing-assembly context discrepancy was found in these cases. This supports main's frame-boundary reset and second-substep collapsed-quaternion plumbing, with the capsule-normal policy in addition.

`context_probe.cpp` externally validates the proposed reduction orders against original objects on 44 recorded and 512 seeded random inputs: 17,792 norm values and 556 violation values, zero scalar/byte differences and zero nonfinite values. This validates the observed 32-selected-pair / 372-constraint compiled shape; it does not establish dispatch rules for every other robot/configuration or compiler version. Preserve the standalone fixture contract and use explicit context selection for production integration.

Final repository guard: direct `cmake -DROOT=/home/ubuntu/HPX_LOCO_2/HT-MR -P /home/ubuntu/HPX_LOCO_2/HT-MR/cmake/no_python.cmake` passes. All original object files and external diagnostic sources have absolute-path, size, and SHA256 manifests under the evidence directory.
