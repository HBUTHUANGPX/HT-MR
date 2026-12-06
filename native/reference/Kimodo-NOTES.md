# Kimodo SOMA77 convention

`native/emr/data/soma_bvh.cpp` re-expresses the SOMA77 joint hierarchy,
standard T-pose global rotation offsets, and BVH export arithmetic from NVIDIA
Kimodo, commit `6676a8f7b46868e5dc016897d3b923ced79e04cf`.
Sources: `kimodo/skeleton/definitions.py`, the `somaskel77` skeleton assets,
and `motion_to_bvh` and its rotation conversion utilities.
The implementation is native C++; it does not load or execute Kimodo Python.
The upstream Apache-2.0 license is retained in `Kimodo-LICENSE.txt`.
SOMA-X attribution and license are in `soma_warp/SOMA-LICENSE`.
