# Dexterous contact world-to-chart exactness — 2026-12-04

The requested contact pipeline gate is fixed without changing oracle data. Only `native/emr/dexterous/anchor_preparation.cpp` was edited by this task. Existing uncommitted changes were preserved. No cost_rows, filter, CMake, or main build changes were made.

The original NumPy `einsum("tvc,tcd->tvd")` and `einsum("tcd,tc->td")` reduce three products in 0,1,2 order. Eigen's transpose-matrix/vector expression used a different association. An explicit Linux x86_64 `world_to_chart` helper now applies `(p0+p1)+p2` to local centroids and local directions. This remains distinct from `chart_to_world`'s proven 0,2,1 context. Non-Linux-x86_64 behavior is retained.

Existing `/tmp/htmr-hand-einsum-probe.py`, `/tmp/htmr-hand-pipeline-oracle.py`, CONTACT_STATUS and the 129-test log were read first; no oracle generation was repeated or overwritten. The supplied suite log and independent baseline both contain 52 final differences, not the requested 70: video 14, pressure 19, proximity 19, all anchor c. The centroid/filtered centroid/before-snap arrays also differed before the fix. After the change all these intermediate arrays match for all three source kinds.

Independent original-fixture red/green validation:

| Gate | Baseline | Patched |
|---|---:|---:|
| contact_pipeline_byte_exact_reference | 52/13392 different, exit 1 | 0/13392, exit 0 |
| contact_preparation_byte_exact_reference | 0/3906, exit 0 | 0/3906, exit 0 |
| human_preparation_byte_exact_reference | 55/4326, exit 1 | 50/4326, exit 1 |

The last gate is not claimed fixed: all anchor fields now match; 35 initializer and 15 pad-target values still differ. Those outputs are outside this task. A synthetic human-preparation structural check also passed on both source versions.

Re-run the requested gate without building main:

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-contact-exact/test-green /tmp/htmr-hand-contact/pipeline.npz --byte-exact
```

Rebuild independently with `python /home/ubuntu/HPX_LOCO_2/htmr-oracle/hand-contact-exact/build.py green`; red/green comparison commands and source/oracle/dependency SHA-256 are in the companion JSON. This directory compiles local objects and links private copied archives; it does not rebuild the main or ubuntu-dexterous tree. The reusable main CTest gate is `emr.dexterous_contact_pipeline_byte_exact_reference`; CMake integration already exists.

Coverage is the original 31-frame synthetic source-kind fixture, not real capture or full dexterous trajectory acceptance.
