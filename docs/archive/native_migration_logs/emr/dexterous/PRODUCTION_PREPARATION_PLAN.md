# Native hand production preparation implementation plan

User-authorized continuation of EMR 67ad41c. Execute inline with test-driven-development and executing-plans; no commits/pushes. Source changes only in this directory; build only `build/ubuntu-dexterous`.

Architecture: derive robot tables from original URDF/meshes/config, then prepare a hand from HumanMotion plus its raw labelled surface, merge input contact anchors, compute style and the configured affine-thumb geometric initializer, and feed the existing native sequence solver. Never substitute skeleton normals/tips for missing surface data. Original input fitted thumb-map JSON is a model parameter, not a generated per-clip target table.

- [x] Geometry kernels: area sampling with NumPy PCG64 stream, voxel representatives, winding-number union, centerline, apex, capsule PCA, shape operators. Original oracle fixtures + geometric invariants.
- [x] Production loader: original robot JSON, URDF/STL, pad assembly, hull/palm tests and solver tables; real SHARPA production derivation comparison.
- [x] Human preparation: HumanMotion keypoint mapping + raw mesh/labels, normals/palmar/apex, anchor merge/fractions, style and affine-thumb initializer. Fail explicitly on absent fingertips/surface; both side signs tested.
- [x] Integrate complete prepared-input path to native sequence solve; retain all existing strict gates, rerun independent-build tests and document missing boundaries.

Checked items mean implementation and explicit tests exist; they do not mean
byte-exact acceptance. All five strict dexterous gates remain ordinary failing
tests. See PRODUCTION_PREPARATION_STATUS.md for the measured residual differences.

Review focus: missing surface data, tied samples and region order, zero-force active anchors, fixed-link geometry transform, signed rotations/left hands, unsupported mesh inputs, no implicit derived fixtures at runtime.

QP handoff: identical-source-QP diagnostic `/tmp/htmr-hand-identical-qp.cpp`, exact Q/c/G/h/upper/lower `/tmp/htmr-hand-original-qp.txt`, reference `/tmp/htmr-hand-first-original.npz`, result `/tmp/htmr-hand-identical-qp.txt`. Previous max v/warmx error 1.1363512908424411e-09, warmz 1.1920928955078125e-07. Thread delivery attempted but destination was unavailable on current host.

## Execution ledger

Pre-flight: geometry output is DexterousHandGeometry plus centerlines/semantic map/rest palm/abduction signs; human preparation consumes those and emits DexterousHandFrameInput. HumanMotion currently lacks vertices and SMPL-X 55-joint output lacks tips; require an explicit raw-surface companion rather than silently approximating. Existing 4-frame strict trajectory remains a separate gate.
