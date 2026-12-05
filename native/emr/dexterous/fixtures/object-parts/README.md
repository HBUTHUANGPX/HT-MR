# Raw and convex hand object parts: Linux original reference

`original-v1.bin` and `original-v2.bin` were frozen outside the repository by
`/home/ubuntu/HPX_LOCO_2/htmr-full-closure/object-parts/freeze.py` and
`freeze_v2.py`, using the unchanged original EMR `tasks/dexterous/object_parts.py`.
`provenance.json` records paths, hashes and rerun commands.

The native implementation has 8267 bit-exact comparisons: V1 has 6 reductions,
3 raw-body scenes and 2752 values; V2 has 4 reductions, 3 already-convex scenes
and 5515 values. Both CTests passed with the default environment and with
OMP/MKL thread counts set to 16. Raw L-shaped geometry retains two CoACD parts;
multi-body poses, plane padding, bounding spheres and near-hand masks are
checked. The low-level convex API bypasses CoACD.

Initial native numerical failure had 22 differences. Matching NumPy's
three-lane einsum reduction and zero accumulator removed them without changing
V1. V2 was added separately. Wrong dependency SHA values fail configuration;
an incorrect CoACD runtime override fails validation. These are module checks,
not acceptance of a complete hand pipeline or CUDA execution.

The parent includes `object_parts.cmake` after creating `umr-coacd` and
`htmr-emr-dexterous-hand-model`. Link `htmr-emr-dexterous-object-parts`.
The module checks SHA256 for the configured NumPy, Qhull and CoACD libraries.
The executable must use the existing sealed-runtime finalization for CoACD.

Raw `HandObjectBody` input goes through `prepare_hand_object_parts`; already
convex robot-link hulls go through `prepare_hand_convex_parts` or the accessible
`reduce_hand_object_part`. Human surface vertices provide near-hand selection.
Outputs populate object fields only; callers merge them into the target frame.
No Python interpreter is used by the native implementation.
