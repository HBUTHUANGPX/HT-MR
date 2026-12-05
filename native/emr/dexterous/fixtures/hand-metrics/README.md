# Original Linux hand metrics fixtures

The JSON files are unchanged output from original EMR Python evaluation functions in
`/home/ubuntu/HPX_LOCO_2/htmr-reference-emr`, using the existing oracle environment.
Generators remain outside the repository under `htmr-full-closure/hand-metrics`.
The synthetic adapter supplies geometry and anchors; it does not replace scoring functions.
The harness resolves each frozen URDF basename next to the fixture, retaining original
absolute paths in the frozen JSON and retaining every expected value. OBJ paths are URDF-relative.

All finite numeric comparisons use float64 bit equality. Nonfinite NaN/Infinity are
compared semantically; booleans, arrays and expected schema fields are also checked.
No expected values or tolerances were relaxed.

`original-v2.json` covers contact, both Eq15 readings, mesh/multiple-body/cavity
penetration, empty trajectories, threshold re-evaluation, summaries and aggregation.
Additional fixtures cover raw mesh edge cases, primitive visual meshes, nearest ties,
raw convex fields, rotating fields with last-frame reuse, and absent palmar samples.

Independent latest verification: 9/9 tests, 25561 numeric comparisons, 0 mismatches.
This includes the external real-SHARPA fixture (1/5/33 synthetic q frames).
The existing mixed original gate passed 4756 comparisons after its fixture path was fixed.
This is not full 3945/5771 recorded-trajectory, historical golden or CUDA acceptance.
Source hashes and exact commands: external `hand-metrics/result-v13.json`.

Target: `htmr-emr-dexterous-hand-metrics`. Its API uses raw URDF visuals, pad samples,
solved CARD q, anchors and raw mesh bodies; field evaluation accepts raw convex clouds.
NumPy and Qhull libraries are SHA256 checked by `hand_metrics.cmake`.
Parent owns main CMake and production pipeline integration.
