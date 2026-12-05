# NumPy initializer inverse trigonometry

The unmodified asin source and NumPy license are from NumPy/SVML commit
bd9d46e0c627ab16f3d2641f7cdb1bc15d303ba4, linux/avx512/svml_z0_asin_d_ha.s.
The acos assembly wrapper includes the already pinned sibling HOI vendor source.
Public symbols are prefixed separately for the hand numeric profile.

Define HTMR_DEXTEROUS_NUMPY_SVML only when linking both numpy_acos.S and
numpy_asin.S. The C++ wrapper selects AVX512 SKX CPU support explicitly; other
CPUs retain libm and are not claimed byte-exact against this Linux fixture.
No Python or NumPy runtime is loaded by these functions.
