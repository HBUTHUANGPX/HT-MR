# Ubuntu continuation ledger

Date: 2026-12-04. Starting commit: ad734f91e98f36428c760d7479ac41b8ca62d7ba.
Host: Linux x86_64, GCC 13.3.0, CMake 3.28.3.

## Contract

Continue `docs/plans/ht-mr.md` and `docs/design/ht-mr.md` on the Ubuntu host
requested by the user. Production remains native C++/Rust. External Python
references are permitted only outside this checkout. Byte-exact trajectory
acceptance is not replaced with tolerances or unit-test success.

## Execution

- Repository cloned and starting commit verified; existing upstream history retained.
- Pinned EMR reference checked out separately at 67ad41c3997b810b0a6b779155f7d9dd57928074.
- Minimal configure initially blocked by missing minizip and BZip2 development
  packages. Ubuntu packages extracted under sibling `htmr-deps/sysroot`, without
  modifying system packages. Minimal configuration now succeeds.
- GCC baseline build found missing direct fixed-width integer includes in
  view_ui_state.cpp and viser_wire.cpp. Build verification is in progress.
- Parallel implementation: dexterous analytic rows; HOI constraints/object-stage
  primitives. Neither is complete end-to-end task acceptance.
- Parallel read-only audit: exact dependencies and full UMR regression inputs.

## Open gates

Full native build and UMR trajectory regression; all original EMR input branches;
complete dexterous and HOI orchestration; stage and full-motion differential
checks; metadata/export/batch coverage; performance and independent review.
No completion or release claim is justified.

## Verified progress (2026-12-04 continuation)

- GCC/minizip header failures repaired; baseline native build succeeds.
- Linux reference environment and original source live outside this repository;
  no production Python dependency was introduced. Original macOS strict
  references remain enabled, including platform-related failures.
- Prepared SOMA loading matches the Linux original for rotation-vector and
  matrix inputs (92,400 values each), plus 21 real scalar dtype/endian variants
  in external differential checks. Native frozen-fixture tests cover the two
  large cases, signed integer input, and supported dtype loading.
- Linux Gaussian smoothing and bone-arm matrices now match original bytes;
  all 12 QP reference cases match outputs, statuses, and iteration counts.
- Preprocess root velocity mismatch repaired through SciPy normalization order.
  Target matrix multiplication contraction differs between XLA's two-column
  vector block and scalar tail. Separate checkpoint/root-position and full
  compiled-context differences remain open; no trajectory acceptance claim.
- HOI core is now optionally included in the root build using an explicit
  pinned native SVD library. Primitives/prepared dexterous rows are not complete
  hand or interaction pipelines. Strict gates remain distinct from tolerances.

## Regression assets

Transfer commit `3641b66c8753c193cbc96255aa1a748b55d3ceb9` was cloned anonymously
from ModelScope Huangpx0920/transfer. All ten payload entries match SHA256SUMS.
The manifest contains an invalid self-reference; its actual digest and the
mismatch are recorded explicitly in `docs/evidence/ubuntu-20261204/transfer-assets.json`.
Validated files are copied to the sibling `htmr-regression/umr_assets` directory,
not committed as public model data. SMPL-X neutral, G1 slots, PiPlus prepared
regions/slots, historical configuration/mapping/summary are available.

Read-only asset search results and existing 3945/5771-frame input locations are
in `ubuntu-regression-assets.md`. Full historical frozen trajectory arrays were
not found in the searched accessible directories. Historical summary JSON is
not a substitute for a full trajectory oracle. UMR full build and reconstruction
of original-reference runs continue with the available inputs and assets.

## Nonorthogonal input extension

Added native positive-determinant matrix projection with the pinned NumPy 2.5.5
ILP64 DGESDD backend, explicitly configured by `HTMR_EMR_NUMPY_LAPACK_LIBRARY`.
Before the change the new test failed at the explicit unimplemented branch.
Afterward all 202 matrix/quaternion cases match bytes, and a seven-frame
nonorthogonal SOMA input matches all 6,468 position/rotation values. Six focused
human input tests pass; the original full trajectory acceptance remains open.
See `native/emr/human/fixtures/linux-x86_64/README.md` for scope and provenance.

## Linux kinematics checkpoint

Original frax separate JIT FK/Jacobian calls were regenerated for the same 100
G1 configurations as the historical fixture. Explicit sequential FMA 4x4
products eliminate all 62,190 mismatches; 655,400 values now match bytes.
The historical macOS test remains separate. Full 100-frame synthetic retarget
still differs (3,053 values, maximum absolute error 2.9848346017047334e-13),
so this is a component improvement, not trajectory acceptance. Controlled
QP comparison with identical q and target bytes still has matrix/vector/constraint
and cost differences, recorded in `qp-checkpoint-linux.json`.

## SMPL-X original input/FK path

Added native AMASS parameter parsing (55-joint, flattened, 52-joint SMPL-H,
root/body/hand and root/body-only), followed by an independent EMR float64 ATen
kinematics implementation retaining the original hand means, shape/expression
reductions, custom-template precision and SciPy global-rotation chain. It does
not reuse UMR's different forward semantics. A content-dispatch loader selects
SOMA or SMPL-X, and the development pipeline runner accepts a body-model root.

The five source parameter layouts match values and metadata; seven real-neutral
model FK cases with default and tail batches match all 48,524 doubles. The two
additional cases are custom template + expression, and empty betas. No licensed
model payload is added to the checkout. This closes tested import/FK branches,
not locomotion trajectory, male/female models or LAFAN/raw-SOMA acceptance.

## Recorded EMR and compiled-context gate

The complete 3945-frame SMPL-X dance import/FK matches 2,603,866 doubles.
Native runtime syscall inspection shows zero Python events and identical traced
output. Soccer's y-up rejection matches the original EMR contract (UMR's loading
contract is different). The actual 3945-frame EMR retarget executes but currently
fails strict equality: 105,889 values differ, max abs 6.09512440519211e-14.

Unchanged original init/scan object-kernel replay then established that the
runtime's 3x3 target rotation dot uses FMA in all columns. The independently
vmap-compiled two-column contraction was removed from the native runtime.
The new actual-context target gate matches all 12,900 root/rotation values;
full trajectory revalidation remains required after this correction.
