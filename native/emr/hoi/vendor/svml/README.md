# Pinned NumPy SVML exp / acos

Unmodified `linux/avx512/svml_z0_{exp,acos}_d_ha.s` and LICENSE from
https://github.com/numpy/SVML/tree/bd9d46e0c627ab16f3d2641f7cdb1bc15d303ba4,
the submodule pinned by NumPy v2.5.5. Full upstream notices are retained.
Exp source SHA256: e20fb34870d3779a40b3ab976cec84e0a6a5f2ac05b32acc9c9a82a371688c95.
License SHA256: c17011467b4fe6e20fbfbeda4df09e58c2bca5480a063e55735a4000a379aad9.

NumPy's loops_exponent_log.dispatch.c.src calls __svml_exp8_ha in its
AVX512_SKX / NPY_CAN_LINK_SVML double exp path. The assembly is standalone,
with no undefined symbols, NumPy runtime or Python dependency. numpy_exp.S
only prefixes the public symbol; numpy_math.cpp performs CPU dispatch and
zero-padded/masked tail loads matching NumPy. Other CPUs retain scalar libm
formula behavior and are not asserted to match this frozen Linux profile.

Gaussian sigma=1.3 reproducer proved scalar libm produces two different
kernel coefficients; original NumPy weights made the same native symmetric
nearest convolution exact. With pinned SVML both complete frozen object
trajectory fixtures pass their unchanged byte gates.

Acos source SHA256: e6a039bc26bb736a02014daea98d51edbb096b561367b9949e4f6e8e38669a08.
NumPy loops_umath_fp.dispatch.c.src selects __svml_acos8_ha for double acos.
The last two original knee fixture ULP differences disappeared when using this
backend; no expected values or tolerance rules changed. numpy_acos.S likewise
only prefixes the public symbol.
