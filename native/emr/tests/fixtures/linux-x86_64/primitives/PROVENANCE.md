# Linux primitives oracle, 2026-12-04

Original unchanged EMR commit 67ad41c3997b810b0a6b779155f7d9dd57928074,
clean sibling htmr-reference-emr. Python 3.12, Torch 2.15.0+cpu, NumPy 2.5.5,
Linux x86_64 AVX512. Torch reports MKL 2024.2 build 20240605.

rotations.txt uses exactly the 132 inputs of the historical Apple fixture,
calling original axis_angle_to_matrix, matrix_to_quaternion and
matrix_to_axis_angle in a batch. segments.txt calls original
segment_moving_average with the original input, mask, breaks and window 9.
No native result is used to generate these references.

trig.txt stores original Torch sin/cos for 12,002 inputs: linspace(0,20,1001),
default_rng(6712843).uniform(0,100,10000), logspace(-14,14,1001).
The standalone comparator checks all bits, including signed zero.

External-only generators under
/home/ubuntu/HPX_LOCO_2/htmr-oracle/primitives-linux-diagnostic:

- oracle.py SHA256 74aca78e434189944365ce88222175b95e74b4eacf6644082083de8f225c729a
- trig_oracle.py SHA256 0d2282a309d70744e6651ef1ae31bf4c2137f45400474988969bce7da59300b1

Source hashes:

- geometry/rotations.py: 554a40ecc0c5d880221abb7dbbce3f0955fc7e0ce043758606939702117e2752
- contact/_segments.py: bdc6e4dee4ed4bac67112003cebb4c9b226b80cab0261ea5668bf605b0623948

Fixture hashes:

- rotations.txt: 1b66cacce6ad56a4e98900022261c89f12b57b50904f666c1a7834da8d27baa9
- segments.txt: 621e7bdea41d6adde00223ce8db3b05a6ba959b0bda71d8de03fa142827e6bde
- trig.txt: aa9b3e4156cc32c0ba19ea1ae5e302c1ffd5c99b07ce362b7b2abaee9a37c64d
