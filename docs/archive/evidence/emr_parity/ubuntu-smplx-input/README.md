# SMPL-X input parser audit (Ubuntu)

Scope: `native/emr/human/smplx_params.cpp`, `test_smplx_params.cpp`, and new
`native/emr/human/fixtures/smplx/input-audit/` source-golden fixtures. No changes to
smplx.hpp, kinematics, numeric.hpp, shared array/unicode utilities, or CMake.
No Python files were added to the repository. No commits/push.

## Source and oracle

Pinned original: `/home/ubuntu/HPX_LOCO_2/htmr-reference-emr/extreme_motion_retargeting/human/smplx.py`.
Original `read_smplx_npz` is imported and executed without rewriting its algorithm.
Offline generator: `/home/ubuntu/HPX_LOCO_2/htmr-oracle/smplx-input/generate.py`.
Original parser/test snapshots are retained beside it. `provenance.txt` records
reference HEAD, source/generator hashes and Python/NumPy versions; `SHA256SUMS`
pins every new fixture and the manifest. Expected arrays are stored C-contiguous
by the offline exporter, independent of native decoding. Inputs retain their
original dtype, byte order and Fortran/C layout. Expected values were never
obtained from native output.

## Findings and fixes

- `str(np.array(b'neutral'))` is `np.bytes_(b'neutral')`, not decoded `neutral`.
  The parser preserves this representation (and the original subsequent gender
  lowercasing). Bytes `output_up=b'z'` therefore rejects, like the original.
- String scalar versus one-element string array representations differ. Supported
  short 1-D string metadata now retains brackets/quotes; empty metadata becomes
  `[]`. Numeric/bool scalar representations are preserved rather than coerced to
  model names. The quote test includes quotes, backslash, newline and a non-ASCII
  byte; bytes are escaped rather than decoded as UTF-8.
- NumPy 2.5 float conversion requires a zero-dimensional array. One-element and
  multi-element fps/ground-offset arrays reject with TypeError. Scalar numeric
  strings/bytes, decimal underscores, signed infinities/NaN and booleans use the
  original conversion semantics for tested cases. Hex floats and trailing junk
  reject. Zero/negative/nonfinite fps is preserved at this parser boundary.
- Hand-mean uses ndarray truthiness: nonempty string `False` is true, empty
  strings are false, numeric singleton arrays are allowed, and empty/multiple
  elements reject. An explicit override bypasses even invalid file metadata.
- Original split root assignment permits broadcasting a 3-vector to three frames
  or a `(T,1)` column across the xyz coordinates; rank-3 roots reject. Pose/body/
  hand and translation reshape acceptance follows the source's frame/element
  semantics, including zero-frame split input versus rejected zero-frame `poses`.
- `contiguous_array` preserves the requested storage order. The parser now
  explicitly requests C order before flat indexing, fixing Fortran-layout poses,
  translations, betas, split body and hand arrays without changing shared code.
- Valid non-object converter JSON raises AttributeError; only JSONDecodeError is
  swallowed to `unknown`. Converter `tool` values retain their JSON type.
- Evaluation order now matches tested compound-invalid cases: up/fps before
  translation lookup, offset before hand truthiness, converter decoding before
  final translation reshape, and required split keys before root dimension access.
- NPZ `v_template`, `expression`, and `floor_z` fields are deliberately ignored by
  the original loader. This behavior is tested with malformed/nonzero/zero fields;
  the native loader does not silently enable direct-parameter features from them.

## Coverage and exact results

Existing five input fixtures remain intact and pass, including their hand-mean
override checks: full55, flat55, SMPL-H52, split with hands, split without hands.
They check 4,255 doubles. The new source-golden manifest has **140 cases**:

- **93 accepted inputs**: **32,343 doubles** compared bitwise, plus output shapes,
  gender, hand-mean, floor height, full source metadata, and template/expression
  absence. Combined with the five existing fixtures: **36,598 doubles**.
- **41 source rejections** with matching native error category. The test maps
  `std::invalid_argument` to ValueError; explicit `umr::Error` preserves KeyError,
  TypeError and AttributeError. Exception wording is not asserted identical.
- **6 intentional unsupported inputs**, all rejected explicitly with the expected
  category and an unsupported diagnostic: complex pose conversion, numeric-string
  betas, numeric metadata arrays, float16 text metadata, wrapped long string-array
  metadata, and rank-2 string metadata. The original accepts these; they are
  exclusions, not parity passes. Real numeric float16 pose/translation/betas are
  supported and tested independently.

Numeric coverage includes bool, signed integers, unsigned 8/16/32/64-bit values,
uint64 rounding beyond 2^53, float16/32/64, big-endian variants, and Fortran order.
Betas include missing/default10, scalar, empty, arbitrary multidimensional shape,
and length301; the parser does not impose model shape-space limits. Layout cases
include full/flat52 and55, extra reshaping axes, split with/without hands and
malformed body/hand sizes. Metadata cases cover missing, empty, singleton,
multielement, bytes, Unicode/big-endian Unicode, bool, numeric values, invalid
converter JSON, valid non-object JSON, overrides and data-root source paths.

Red/green evidence:

- Initial 109-case audit: **42 failures**, recorded before production changes.
- Extended 137-case audit: **9 additional failures**, then corrected.
- Unsupported-format guards: **2 failing guard tests**, then explicit rejection.
- Final audit: **0 failures**, see `results.txt` and `green.txt`.
- Release full build succeeded; final configured full CTest: **71/91 passed,
  20 failed**, no skipped tests. Every failure is retained in `full-ctest.txt`.
  `repository.no_python` passes in this snapshot. Concurrent agents changed other
  modules; these counts do not establish ownership or causation of their failures.

## Commands

Run from `/home/ubuntu/HPX_LOCO_2/HT-MR`:

```sh
/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/bin/python \
  /home/ubuntu/HPX_LOCO_2/htmr-oracle/smplx-input/generate.py
cmake --build /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend -j8
cmake --build /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend \
  --target htmr-test-emr-smplx-params -j4
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend \
  -R '^emr.smplx_parameter_inputs$' --output-on-failure
/home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend/native/emr/human/htmr-test-emr-smplx-params \
  native/emr/human/fixtures/smplx
ctest --test-dir /home/ubuntu/HPX_LOCO_2/htmr-deps/build-qp-backend --output-on-failure -j8
```

The separate build retains Release, sysroot Eigen, body-model OFF and HOI OFF;
HTMR_EMR_SMPLX_MODEL_ROOT is empty. Neither main's builds nor its trajectories were
run. No ATen model is needed for these parser tests.

## Limits

This establishes only the tested parser domain. Arbitrary NumPy pretty-printing,
full Unicode gender lowercasing, Unicode-digit float strings, exact exception
wording, hostile archive/resource bounds, and every combination of invalid fields
are not established. Direct `SMPLXParams` template/expression validation belongs
to the model path, not this NPZ parser; it was inspected but neither changed nor
executed here. In particular, the original FK skips expression processing when
all coefficients are zero whereas native FK checks expression rank/frame count
first; malformed all-zero direct expressions remain a separate strict-rejection
difference. Model-dependent gender/beta/template failures are not claimed covered.
The existing seven real-model cases and complete 3,945-frame FK verification were
not repeated. This is not overall SMPL-X, EMR, UMR, or trajectory acceptance.

## Full-suite failure names

```text
The following tests FAILED:
	 18 - emr.primitives_exact_reference (Failed)
	 21 - emr.qp_jax_reference (Failed)
	 27 - emr.qp_cost_linux_exact_reference (Failed)
	 28 - emr.qp_weighted_vector_linux_exact_reference (Failed)
	 29 - emr.qp_vector_linux_exact_reference (Failed)
	 30 - emr.qp_gram_linux_exact_reference (Failed)
	 33 - emr.soma_exact_reference (Subprocess aborted)
	 35 - emr.soma_matrix_exact_reference (Subprocess aborted)
	 40 - emr.matrix_projection_linux_exact_reference (Failed)
	 41 - emr.soma_projection_linux_exact_reference (Subprocess aborted)
	 50 - emr.dexterous_cost_rows_byte_exact_reference (Failed)
	 56 - emr.dexterous_sharpa_raw_byte_exact_reference (Failed)
	 58 - emr.dexterous_geometry_kernel_reference (Failed)
	 59 - emr.dexterous_geometry_kernel_byte_exact_reference (Failed)
	 80 - emr.smoothing_exact_reference (Subprocess aborted)
	 82 - emr.arms_exact_reference (Subprocess aborted)
	 84 - emr.targets_exact_reference (Subprocess aborted)
	 85 - emr.targets_linux_exact_reference (Subprocess aborted)
	 88 - emr.sphere_collision_exact_reference (Failed)
	 90 - emr.kinematics_frax_exact_reference (Failed)
```
