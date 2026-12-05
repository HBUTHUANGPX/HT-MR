# NumPy v2.5.5 SVML power

Unmodified `linux/avx512/svml_z0_pow_d_ha.s` and LICENSE from NumPy's
SVML submodule commit `bd9d46e0c627ab16f3d2641f7cdb1bc15d303ba4`:
https://github.com/numpy/SVML/tree/bd9d46e0c627ab16f3d2641f7cdb1bc15d303ba4

Source SHA-256: `df8732b0166dc38e0e4d0f2ffb1760f626e1101dab9188cdb9a619d5c92ed7a3`.
License SHA-256: `c17011467b4fe6e20fbfbeda4df09e58c2bca5480a063e55735a4000a379aad9`.
All upstream notices are retained. `numpy_power.S` only renames the public
symbol to avoid collisions. The assembled object has no undefined symbols,
and no Python or NumPy runtime dependency.

NumPy's `DOUBLE_power_X86_V4` calls `__svml_pow8_ha` for array `x ** 3`,
including masked tails. `contacts.cpp` uses the original kernel for its
stance ramp on supported AVX-512 CPUs. Other CPUs use scalar libm and are
not claimed to match this frozen CPU profile. This follows the existing
HOI SVML exp packaging, independently of its build option.
