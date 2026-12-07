The initializer atan2 assembly is copied unmodified from NumPy/SVML commit
bd9d46e0c627ab16f3d2641f7cdb1bc15d303ba4, path
linux/avx512/svml_z0_atan2_d_ha.s. The adjacent LICENSE applies.
initializer_atan2.S renames its exported symbol to
htmr_hand_initializer_atan28_ha. The C++ consumer checks AVX512 SKX support;
other CPUs use libm without claiming parity with the Linux AVX512 oracle.
This implementation is used only by the explicit ProductionFloat32 initializer
profile; it does not load Python/NumPy or change Torch's thread count.
