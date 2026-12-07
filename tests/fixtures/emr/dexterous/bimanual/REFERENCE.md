Synthetic capsule geometry reference from unchanged EMR 67ad41c
`tasks/dexterous/bimanual.py::_segment_distance`, and original NumPy
pair gap / overlap / effective radius expressions. Four shapes, 1/9/16/129
frames, unequal capsule counts, collapsed segments, overlaps and separations.
Frozen 6930 scalar outputs are checked byte-for-byte, with no tolerance.
This fixture is not evidence for captured-motion or complete pair acceptance.

Fixture SHA256: 86c7452d5fb24f26bbc7aa5b7e99c6dac93894eaa369c9953a9d8960864694a1.
Reference file SHA256: 783420a829cb6314f0611d2d89823b1f0e6efd9c4bf833bc99c52e0dc80705b4.
External provenance driver: htmr-full-closure/bimanual/freeze-geometry.py.

Left-robot conversion fixture: 137 configurations for each of SHARPA and Dex5,
3014 values from unchanged `left_from_mirrored` with SciPy Rotation. Includes zero,
pi-axis and small-angle branches and all five Dex5 negative-roll joints.
SHA256: fb947fcf81a95c0f70b16cee3d59f31d0e31e1a0e876c0d7c9ec02bf6ff94630.
External driver: htmr-full-closure/bimanual/freeze-mirror.py.
