# HT-MR Release & Verification History (v2.0 – v3.0)

> **Historical Archive Notice**: This file preserves historical release acceptance records, ablation sweeps, and packaging milestones from `v2.0.0` through `v3.0.0`. For current architecture, contracts, CLI usage, and extension guides, always consult the evergreen [root `README.md`](../../README.md) and [`docs/README.md`](../README.md).

---

## v3.0.0 (2026-12-07) — Native SPARK Kinodynamic Retargeting Integration

- Integrated pure C++20 `spark-native` (`native/spark/`, `configs/spark/`) onto the `v2.3.0` baseline (`2150433`), unifying `Unitree G1` (29-DoF) and `HighTorque PiPlus` (`piplus_40v_0908`, 22-DoF) on the single official URDF assets.
- Resolved six paper-reproduction formulation details during C++20 engineering:
  1. Corrected missing negative sign in the downstream RL torque-tracking reward exponent ($r_{\tau_j} = \exp(-\tau_{j,\text{MSE}}/\sigma)$).
  2. Formulated first-contact flat-foot alignment as single-sided $R_{zz} \ge 1 - \epsilon_{\text{tilt}}$ to preserve IPOPT LICQ at $\phi_x = \phi_y = 0$.
  3. Expanded non-smooth $|\cdot|$ 6D Contact Wrench Cone bounds into 17 smooth linear inequalities $\mathbf{C}_{\text{CWC}}\mathbf{w} \le \mathbf{0}$.
  4. Replayed exact $SO(3)$ joint matrices internally while serializing ZYX revolute triples in exported Human URDF XML to avoid gimbal lock.
  5. Guarded near-zero denominator axes ($|p_{Ly}|, |p_{Lz}| \le 10^{-3}\text{ m}$) in main-body $xz$-shear affine calibration.
  6. Eliminated redundant $(\mathbf{a}, \bm{\tau}_j)$ NLP variables and normalized RNEA/wrench constraints by robot weight $W_0 = mg$ in KDTO.
- Hardened `native/packaging/install_bundle.sh` to materialize same-inode OpenBLAS sibling `DT_NEEDED` `SONAME`s (e.g., `libblas.so.3` alongside `liblapack.so.3`) and inherit caller `LD_LIBRARY_PATH` context uniformly across `umr-native`, `emr-native`, and `spark-native`.
- Evidence: [`../evidence/htmr-v3.0-release-verification.json`](../evidence/htmr-v3.0-release-verification.json), [`../evidence/spark-stage1-stage2-mac-verification.json`](../evidence/spark-stage1-stage2-mac-verification.json), [`../evidence/spark-linux-4060-sealing-verification.json`](../evidence/spark-linux-4060-sealing-verification.json).

---

## v2.3.0 (2026-12-07) — EMR FAST Engineering Gate & HighTorque PiPlus Support

- Added `HighTorque PiPlus` (`piplus_40v_0908`, 22-DoF) URDF exporter (`native/emr/piplus/export_urdf.cpp`), locomotion configs, fitted collision spheres/capsules/floor points, and 5 CTests (`emr.piplus_*`).
- Finalized opt-in `emr-native retarget locomotion --fast` (`fast2-tol6`: two substeps, `fast_tol=2e-4`) passing the FAST engineering gate (`nonfinite=0`, no increase in below-floor frames, limit worsening $\le 10^{-4}\text{ rad}$, clearance reduction $\le 0.5\text{ mm}$, joint RMS diff $\le 0.02\text{ rad}$).
- Recorded follow-up Ruiz refresh and arithmetic-trial sweeps (`0/6` strict exact-gate acceptance on `no-self` sweeps) and full `517/517` source CTest pass (`1088.21 s`) in [`../evidence/htmr-v2.3-performance-fast-piplus.json`](../evidence/htmr-v2.3-performance-fast-piplus.json).

---

## v2.2.0 (2026-12-06) — Zero-ULP Native EMR Hot-Path Optimization

- Avoided unused QP relaxation/diagnostics, reused allocation capacity, cached immutable SMPL-X model tensors per process, and evaluated verified small Gram matrices on the calling thread while preserving bitwise `q` and sanity parity against `v2.1`.
- Evidence: [`../evidence/htmr-v2.2-zero-ulp-performance.json`](../evidence/htmr-v2.2-zero-ulp-performance.json).

---

## v2.1.0 (2026-12-05) — Independent Worker Collections & Sealed CUBIN Support

- Integrated RFC1950 compressed motion collections, typed sequence metadata, missing-translation slicing semantics, proximity candidate fallbacks, and optional `--gpu-cubin` sealing (`506/506` CTests passed under Python-denial `PATH`).
- Evidence: [`../evidence/htmr-v2.1-umr-independent-workers-merge.json`](../evidence/htmr-v2.1-umr-independent-workers-merge.json).

---

## v2.0.0 (2026-12-05) — Unified Python-Free Native Distribution

- Completed native in-process `emr-native` (`32/32` routes) and `umr-native` unified ELF runtime sealing (`bundle9`/`bundle10` cold-start & isolated relocation parity checks).
- Evidence: [`../evidence/htmr-v2.0-release-verification.json`](../evidence/htmr-v2.0-release-verification.json), [`../native_full_evidence/`](../native_full_evidence/).
