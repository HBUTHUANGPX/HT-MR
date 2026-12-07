# Linux G1 FK and Jacobian reference

Same q inputs, URDF, joint ordering, record layout and output count as the parent
macOS fixture, regenerated using the unchanged pinned frax commit on Linux.
`provenance.json` records versions, hash and compilation context. Generation
uses separate JIT forward and JIT joint-Jacobian calls, not a full retarget JIT.

Before explicit 4x4 sequential FMA accumulation, the native test differed in
62,190 of 655,400 output values. After the change all values match byte-for-byte,
including signed zeros. Parent historical reference remains enabled separately.
Generator lives outside the repository at sibling `htmr-oracle/kinematics_fixture.py`.
This does not establish nonzero-point Jacobian or full QP/trajectory parity.
