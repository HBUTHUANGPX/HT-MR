# Native EMR primitives

Source: Beat-in-our-hearts/EMR commit
`67ad41c3997b810b0a6b779155f7d9dd57928074`, Apache-2.0;
license retained at `native/reference/EMR-LICENSE`.

`include/htmr/emr/primitives.hpp` ports the forward-value semantics of
`geometry/rotations.py` and `contact/_segments.py` to native C++20 doubles.
These are reusable primitives, not an EMR retargeting pipeline.

Implemented: Rodrigues exponential with the original 1e-6 squared-angle
threshold and Taylor branches; Shepperd quaternion pivot selection and
normalization; quaternion logarithm; geodesic and nearest-chart differences;
ties-to-even chart rounding; palm frames; contact runs and breaks;
segment-restricted symmetric smoothing; segment-local linear interpolation.

The native interface processes one rotation or a matrix of scalar rows at a
time. Torch broadcasting, tensor dtypes, autograd and GPU execution are not
implemented here. Empty run_bounds masks raise an error, matching the upstream rejection.

Validation performed locally:

```
c++ -std=c++20 -ffp-contract=off -I native/emr/include \
  native/emr/tests/primitives.cpp -o /tmp/htmr-emr-primitives
/tmp/htmr-emr-primitives
```

The invariant suite checks contact boundaries, interpolation and failure,
symmetric windows, quaternion round trips, pi rotations and chart ties.
It passed. These checks do not establish numerical-byte parity with Torch
or a complete EMR trajectory. Such acceptance remains pending external
reference fixtures and downstream pipeline integration.

## External reference differential, local macOS

The unmodified reference files were imported directly from the external EMR
checkout using `/tmp/htmr-primitives-oracle` (Torch 2.15.0, NumPy 2.5.5,
CPython 3.13.14). No oracle Python code or interpreter is placed in HT-MR.
Frozen float64 text fixtures are in `tests/fixtures`; the external generator
is `/tmp/htmr-primitives-fixtures.py`, RNG `default_rng(12843)`.

`tests/primitives_reference.cpp` requires exact scalar bytes and exits 1 on
any mismatch; it does not disguise a tolerance comparison as acceptance.
With `-ffp-contract=off` on this local host:

- Contact smoothing: 256 scalar values, 0 mismatches, maximum error 0.
- Rotation operations: 2,112 scalar values, 183 mismatches, maximum absolute
  error 4.4408920985006262e-16. **Exact parity gate fails.** This includes the
  chained effects of matrix exponential, quaternion conversion and log.

```
c++ -std=c++20 -ffp-contract=off -I native/emr/include \
  native/emr/tests/primitives_reference.cpp -o /tmp/htmr-primitives-reference
/tmp/htmr-primitives-reference native/emr/tests/fixtures
```

This records a numerical discrepancy for investigation; the implementation
must not be claimed fully equivalent. Reference package versions were locally
available current packages, not an asserted reproduction of the author's
original training/evaluation environment.

### Discrepancy localization

A second local differential supplied *reference intermediates* to each native
stage. Matrix-to-quaternion (528 scalar outputs) and quaternion-to-axis-angle
(396 scalar outputs) then had zero mismatches. The 183 final mismatches are
therefore propagated from the Rodrigues matrix exponential, not evidence that
all three conversion formulas differ independently.

For the 132 rotation inputs: squared-angle reduction and sqrt had 0 mismatches;
Rodrigues coefficient `a` differed in 9 cases, `b` in 4 cases; matrix product
`skew(w) @ skew(w)` differed in 64 scalar entries. Both transcendental math and
matrix-product arithmetic need source-exact treatment. Globally enabling FMA
(`-O3 -ffp-contract=fast`) worsened the final mismatch counts and also introduced
conversion-stage mismatches, so it was rejected as a parity fix. Production
primitive formulas and strict acceptance thresholds remain unchanged.

A subsequent operator-specific experiment isolated both causes exactly on the
same 132 inputs: an explicit `std::fma` accumulation for the 3x3 product matched
all reference products; calling the Torch build's `Sleef_sind2_u10` and
`Sleef_cosd2_u10` matched all coefficient values. With these operator-specific
choices, all tested Rodrigues *intermediates* match byte-for-byte. This is a
local diagnostic, not yet a portable production implementation: it dynamically
loaded the external Torch library under `/tmp`, which must not become an HT-MR
runtime dependency. A pinned standalone SLEEF implementation plus batched-tail
semantics must be integrated and tested before production parity can be claimed.

The temporary SLEEF + operator-specific FMA version was also run through the
complete primitive reference fixture comparator: 2,112 rotation values and
256 smoothing values all matched byte-for-byte, exit status 0. This verifies
the diagnosis on these fixtures only. The temporary header resides at
`/tmp/htmr-primitives-diagnostic/htmr/emr/primitives.hpp`; the shipping header
remains the dependency-free implementation whose strict rotation gate fails.

## Production integration (supersedes the failed rotation gate above)

The native build now vendors standalone SLEEF 3.8.0 at commit
5a1d179df9cf652951b59010a2d2075372d67f68, exactly the SLEEF commit pinned by
the local Torch oracle. `src/math.cpp` statically links it; neither Torch nor
Python nor dlopen is part of the production runtime. `multiply` uses explicit
FMA only for its 3x3 accumulation, with global contraction still disabled.

Local production CTest `emr.primitives_exact_reference` now passes: all 2112
rotation scalars and 256 segment scalars are byte-identical. `emr.primitives`,
`emr.preprocess` and `repository.no_python` also pass. Direct sin/cos oracle
comparisons for tensor lengths 1,2,3,7,8,9,15,16,17,31,32,33,131,132,133,1001
have zero differing bytes (docs/design/sleef-tails-parity.json). Each native
call duplicates the input into vector lanes, avoiding a scalar-libm tail.

Evidence is local Apple AArch64 CPU only; x86/scalar code paths compile by
platform selection but have not been tested or granted parity acceptance.
