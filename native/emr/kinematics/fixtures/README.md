# Frozen G1 FK / joint-Jacobian oracle

Source: frax commit f5e87ab59a0b82ba43095e882c1b88c9b0dacf07, its bundled
`frax/assets/unitree_g1/g1_29dof_rev_1_0.urdf`, JAX 0.9.1 CPU, float64 enabled,
on the local macOS arm64 host. No remote machine was used.

The joint ordering is EMR's `unitree_g1.json` insertion order. Samples use NumPy
`default_rng(42)`: per case draw 36 standard-normal values and multiply by 0.1;
replace q[3:7] with four further standard-normal values normalized with NumPy norm.
100 cases. Run JIT `Robot.joint_to_world_transforms(q)`, then separately JIT
`Robot._joint_jacobians(tfs)`. Store transforms 6:35 and matching linear/angular
Jacobians in the order listed by `links.txt`.

Binary format is little-endian: four uint32 values (100,36,35,29), then per case
36 float64 q values followed by per-link 16 row-major transform values and 210
row-major stacked linear/angular Jacobian values. There are 655400 compared
output float64 values. The native CTest compares bytes, including signed zeros.

SHA256:
- g1_frax_100.bin: 9b8209f5fb67cbbc9ef0300941c4a5614d09a55acea0bb0da4a03ded2ae3ac85
- g1_29dof_rev_1_0.urdf: 4da84b77066e49e925bdfa9e616a2abd64696778d40f46ad65309b24213265fd

Upstream licensing is retained in `native/reference/frax-LICENSE`.
This fixture does not establish full-clip or arbitrary-model parity.
