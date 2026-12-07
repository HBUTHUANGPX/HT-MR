# HighTorque PiPlus 40V 0908 (22 DoF)

Canonical URDF/MJCF and STL mesh package for the 22-DoF HighTorque PiPlus humanoid (`PiPlus_S_12L8A0G2H0W_LSE_ZedMini_40V_260908`).

- **Actuated Topology**: 22 scalar revolute joints (12 leg, 8 arm, 2 head; no waist or wrist-roll/pitch/yaw joints), plus a 7-coordinate quaternion floating base (`nq = 29`, `nv = 28`).
- **Models**:
  - `piplus_40v_260908_no_hyperextension.xml`: Production MuJoCo MJCF with physiological knee limits (`[0, 2.18]` right, `[0, 2.182]` left in radians).
  - `piplus_40v_260908.urdf`: Reproducibly exported floating-base URDF verified against the MJCF by `emr.piplus_fk` and `emr.piplus_export_reproducible`.
- **Meshes & Provenance**: `meshes/` contains all 27 STL meshes (`meshdir="meshes"`), hashed in `asset_manifest.json`, with BSD upstream package metadata preserved in `source_package.xml`. Do not interchange correspondence or collision specs with [`../hightorque_piplus_pro/`](../hightorque_piplus_pro/).

## Subsystem Configurations

- **UMR**: [`configs/umr/robots/local_regions/piplus_40v_0908.json`](../../../configs/umr/robots/local_regions/piplus_40v_0908.json)
- **EMR**: [`configs/emr/robots/piplus_40v_0908.json`](../../../configs/emr/robots/piplus_40v_0908.json)
- **SPARK**: [`configs/spark/robots/piplus_40v_0908.json`](../../../configs/spark/robots/piplus_40v_0908.json)
- **Suite Overview**: [`README.md`](../../../README.md)
