# UMR ambient16 SMPL-X regression

This test reuses the six original `model16` captures (batch 1/4/120,
zero/random pose and betas), without regenerating or relaxing the oracle.
`provenance.json` pins the model, twelve input/reference files, original capture
driver and previous successful comparison log. The model and large reference
arrays remain external; configure verifies their SHA256 values.

Include `native/tests/smplx_ambient16.cmake` after `umr-body-model` is defined.
Set both cache entries:

```
UMR_SMPLX_AMBIENT16_MODEL=/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/smplx/SMPLX_NEUTRAL.npz
UMR_SMPLX_AMBIENT16_FIXTURES=/home/ubuntu/HPX_LOCO_2/htmr-full-closure/umr-full-solver-16/model16
```

Build `umr-test-smplx-ambient16` and run CTest `umr.smplx_ambient16_exact`.
The native executable checks actual ATen and MKL thread counts equal 16;
it never changes the thread count. CTest sets OMP/MKL/OpenBLAS to 16 and
reserves 16 processors. Both vertices and joints must have original float32
shape, finite values and identical bits. Each case is repeated after the
scoped hand joint/expression/pose reduction helpers to detect thread-profile
leakage. Production `SmplxModel::forward` is exercised directly.

No Python runs during configuration, compilation or testing. This gate requires
the pinned CPU/MKL model context; it does not claim CUDA, other genders/models,
or different provider/version compatibility. Missing fixtures leave the CTest
unregistered with a configure status message; supplying only one cache entry
or mismatched asset hashes fails configuration. CI acceptance must supply both.
