# Human poses conversion

`poses.cpp` implements HumanMotion.poses ordering and optional rotation-joint
selection. Orthogonal matrix conversion matches pinned SciPy 1.18.1 on 1000
random matrices byte for byte. The normalization reduction on this Apple CPU
starts with y*y, then FMA x*x, z*z, w*w; a 24-order probe isolated this detail.
External script: .references/oracle/poses_parity.py (outside deliverable).
Evidence: docs/design/human-poses-parity.json.

Nonorthogonal inputs requiring SciPy SVD projection explicitly fail; this branch
is NOT a complete replacement for arbitrary SciPy Rotation.from_matrix input.
No other architecture is validated. Add poses.cpp to htmr-emr-human and optionally
poses_replay.cpp as a replay target. No CMake changes were made by this subtask.
