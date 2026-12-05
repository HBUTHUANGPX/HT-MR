# Cavity convex plugs — original Linux CPU reference

The original `tasks/dexterous/object_parts.py::cavity_plug_parts` is unchanged.
Inputs are the float32 xyz/C-order depth, origin and pitch from a hand-free solid.
The algorithm uses stride-two depth, six-connected components, 64-voxel minimum,
Qhull, plane reduction, positive-depth containment, pinned NumPy PCA/median
splitting and overlap. It does not run CoACD on voxels.

Strict fixtures:

- `original-v1.bin`: 12 algorithm cases, 648 bit-exact values, plus exact shape,
  part/drop counts. Includes U/L shapes, budget exhaustion, flat and empty cores.
- `surface-original-v1.bin`: 4 solids from the surface worker's unchanged original
  preparation freeze, 287 exact values; includes a carved hand pocket.
- `integration-convex-v1.bin`: 3 original ConvexPartsObject scenarios from convex
  mesh decompositions plus cavity plugs, 14,363 exact world-plane/mask/sphere and
  report values. Raw decomposition vertices are fixture INPUTS to this isolated
  stage. Production does not load fixtures or externally prepared planes.
- `integration-raw-convex-v1.bin`: raw cube -> pinned native CoACD -> cavity plug
  -> world frames, 788 exact values. Four tests pass with default and 16-thread
  OMP/MKL/OpenBLAS environments, total 16,086 compared floating-point values.

The original pipeline skips articulated bodies. The helper preserves this gate
by default, including an explicit articulated flag for one-body articulated
inputs. The optional allow_articulated extension is not original acceptance.

## Retained failed experiment and boundary

`integration-original-v1.bin` is deliberately retained as failed evidence, NOT a
passing golden: the open non-watertight mesh with CoACD preprocess=off returned
16/27/36 parts on identical original repeated calls. The external auto-mode and
closed-wall cup experiments are also retained. For the closed-wall cup, original
repeats and native produce the same 10 part vertex arrays bit-for-bit, but part
ordering differs (original repeat permutation [1,2,0,3,4,7,8,9,5,6]). Native-to-
original matched arrays are exact; raw ordered world frames are not exact.
No sorting, oracle replacement or tolerance relaxation was introduced. Existing
failed raw checks remain failures in their logs; deterministic stage acceptance
does not claim that those raw decompositions now preserve an original order.

All Python scripts and full logs live outside the repository at
`/home/ubuntu/HPX_LOCO_2/htmr-full-closure/cavity-parts`. See result.json there.
The pipeline owner includes cavity_object_parts.cmake, links
htmr-emr-dexterous-cavity-object-parts and invokes the raw helper with surface.solids.
CoACD runs once per raw body. Already-convex inputs can instead call
prepare_hand_convex_parts_with_cavities. Both return object fields only.
