# Original SMPL-X input and FK references

Generated from unchanged EMR 67ad41c3997b810b0a6b779155f7d9dd57928074.
Synthetic motion seed: 58192. Each motion has five frames. The five parameter
layouts cover 55-joint/flat poses, SMPL-H 52-joint promotion (big-endian float32),
split root/body/hand poses, and split poses with default hands/betas/gender.
Parameter values, hand-mean override, and source metadata have native comparisons.

FK references use the neutral model SHA256 recorded in `provenance.json`,
Torch 2.15.0+cpu, SMPL-X 0.1.28, NumPy 2.5.5, SciPy 1.18.1, CPU float64,
single-thread execution. The model itself is external and is not included here.
Each `*-fk.bin` contains 55 rest positions, one ground height, then 5×55 records
of xyz + row-major rotation (3,466 little-endian doubles total).

Two additional direct-parameter cases exercise a custom subject template with
nonzero expression (including truncation beyond ten coefficients), and empty
betas. The custom template is the model's template converted directly to float64
plus [0.001, -0.002, 0.003]; expression[t,k] = 0.0123*(t+1)*(k-3), shape 5×12.
Native tests check both default batch 2048 and a two-frame batch with a tail.
Seven cases × two batch profiles = 48,524 compared doubles.

Enable `UMR_ENABLE_BODY_MODEL=ON`, a pinned ATen installation, and set
`HTMR_EMR_SMPLX_MODEL_ROOT` to the directory containing `smplx/SMPLX_NEUTRAL.npz`
to register the real-model CTest. The parameter test needs no body-model assets.
This tests import/FK, not downstream retarget trajectory equality. Male/female,
raw SOMA identities and LAFAN fitting remain separate acceptance work.
