# Fresh independent helper delivery

Re-froze the four helper outputs from the unchanged original Linux EMR source at commit `67ad41c3997b810b0a6b779155f7d9dd57928074` (clean worktree), then independently rebuilt the current native helper sources and compared every float64 output bit-for-bit.

The original oracle produced 90 cases / 735,596 fixture bytes. The fresh native run produced **10,557 float64 values, 0 bit mismatches**. Its fixture SHA256 is `71d589b82faf108c5e5a4bb831fccda9a2a5b4d2ee577f8f42b8022537148935`, matching the committed helper fixture. Commands, source hashes, binary hash, and run directory are recorded in the adjacent JSON.

Historical red evidence remains intact outside the repository: `first.log` ended with 2,505 values / 233 mismatches; `cross-order.log` ended with 2,505 values / 2 mismatches. The current result is a fresh compile from current sources, not a rerun of the historical binary. Its green result depends on the isolated MKL VML square-root bridge and the pinned SciPy OpenBLAS used by the harness.

Four routines (`smooth_pose`, `follow_weight`, `blend_pose`, `contact_blend`) are available as standalone native helpers with an exact finite Linux fixture. They are not registered in CMake and are not connected to the production solver. Integration still requires main-owned target/dependency registration and SHA gates for the helper bridge, deployment validation, and production stage/gate wiring plus full pipeline oracle coverage. No claim is made for full pipeline, CUDA, or historical golden trajectories.
