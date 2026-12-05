# SOMA exact fixture platform root cause

Date: 2026-12-04. Scope: `emr.soma_exact_reference` and
`emr.soma_matrix_exact_reference`.

## Conclusion

Both failures are platform-profile mismatches. These generic exact tests read the
historical `fixtures/soma-random.bin` and `fixtures/soma-matrix.bin` files,
which were frozen from the Apple AArch64/SciPy profile. The Ubuntu x86_64 native
implementation matches both the unchanged original EMR oracle and the separately
frozen Linux x86_64 golden bit-for-bit. No SOMA numeric formula change and no
golden replacement is justified by this evidence. Keep both platform paths and
their distinct fixtures intact; test registration remains a main-thread task.

## Independent comparison

Oracle: `/home/ubuntu/HPX_LOCO_2/htmr-reference-emr`, commit
`67ad41c3997b810b0a6b779155f7d9dd57928074`; NumPy 2.5.5 and SciPy 1.18.1.
The external comparison script is outside the product repository at
`/home/ubuntu/HPX_LOCO_2/htmr-oracle/soma_compare.py`.

| Input | Compared values | Linux native vs original oracle | Linux golden vs original oracle | Historical golden vs original oracle |
| --- | ---: | --- | --- | --- |
| `soma-random` | 92,400 | 0 differing; max abs 0 | 0 differing; max abs 0 | 11,039 differing; max abs 1.7763568394002505e-15 |
| `soma-matrix` | 92,400 | 0 differing; max abs 0 | 0 differing; max abs 0 | 27,380 differing; max abs 1.7763568394002505e-15 |

The Linux exact CTests `emr.soma_linux_exact_reference` and
`emr.soma_matrix_linux_exact_reference` passed in the existing
`/tmp/htmr-full-ctest.log`. Direct executions of the same two test binaries
against `fixtures/linux-x86_64/*.bin` also exited successfully. The generic
historical-profile tests failed at joint 86 in the recorded earlier log
`docs/evidence/ubuntu-20261204/ctest-baseline.txt`.

## Evidence files and SHA-256

| File | Size | SHA-256 |
| --- | ---: | --- |
| `native/emr/human/fixtures/soma-random.npz` | 197,784 | `36931878bac6a56a226fe5a86ed0714d79369509c0296cfaa0efec2c59e94290` |
| `native/emr/human/fixtures/soma-matrix.npz` | 567,666 | `7560608a253a97c5331c175da103852b307702028e88fc30f195e41b4fea452a` |
| `native/emr/human/fixtures/soma-random.bin` (historical profile) | 739,200 | `8fdfd63e7cf917288dfdf7670c3f962e83aa03ae0886bb296af4b46db8f86b7b` |
| `native/emr/human/fixtures/soma-matrix.bin` (historical profile) | 739,200 | `15b692de8568e963ca2edf408630f3bc7bd6da384149a12ae193122e2d462c43` |
| `native/emr/human/fixtures/linux-x86_64/soma-random.bin` | 739,200 | `6e72956d9c95da63fc5d78326b03cd719a611d5b19a75ce80a8c327eaa51f520` |
| `native/emr/human/fixtures/linux-x86_64/soma-matrix.bin` | 739,200 | `4142f5fcc0a316205450d0d3c1321662b00945120331c9a03edb14c64746573e` |
| `build/ubuntu-emr-body/native/emr/human/htmr-emr-soma-replay` | 712,160 | `6a5357361debd7f1cd2e7f49db8360bf3340f33262f064e152ad7a1604b06165` |
| `/home/ubuntu/HPX_LOCO_2/htmr-oracle/soma_compare.py` | external oracle | `170d0a24e01fdb802c3890946ad0d8b83466135586e7aebf483bcce03bfa9399` |
| `/home/ubuntu/HPX_LOCO_2/htmr-reference-emr/extreme_motion_retargeting/human/soma.py` | original implementation | `3986f3bc2b1a6b607804ad073e47d4874f57c30e47bc46e56614c35beaf7b319` |
| `docs/evidence/ubuntu-20261204/soma-platform-comparison.json` | comparison result | `2826e4b02aba9eb7ad4d66707282d7ece05b8f19391a9cb2b7e0fdcca94d916e` |

