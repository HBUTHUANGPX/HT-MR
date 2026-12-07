# SPARK Robot Configuration Schema (`configs/spark/`)

This directory holds robot kinematics, contact geometry, joint limits, and self-collision specifications consumed by `spark-native` (`htmr::spark::load_robot_spec`).

## Shipped Robot Configs

| Alias | Config File | Robot Name | Actuated DoFs | Wrist Rot DoFs | $N_{\text{EE}}$ | Foot Support $(X \times Y)$ |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: |
| `g1` | `robots/unitree_g1.json` | `unitree_g1` | 29 | 3 / 3 | 4 (ankles + wrists) | $0.1041 \times 0.0378\text{ m}$ |
| `piplus` | `robots/piplus_40v_0908.json` | `piplus_40v_0908` | 22 | 1 / 1 | 2 (ankles only) | $0.0860 \times 0.0360\text{ m}$ |

## Discovery & Environment Overrides

`spark-native` resolves configs and robot assets in the following priority order (matching `emr-native`):

1. **Configs**: `SPARK_CONFIG_DIR` > `--repo <dir>/configs/spark` > `./configs/spark` > `<exe_dir>/../share/htmr/configs/spark`
2. **Assets (URDF & Foot Meshes)**: `SPARK_ASSETS_DIR` > `EMR_ASSETS_DIR` > `<repo_root>` > `<config_file_dir>`

## JSON Field Reference (`robots/<robot>.json`)

```json
{
  "name": "unitree_g1",
  "urdf": "native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf",
  "foot_meshes": {
    "left": "assets/robots/unitree_g1/meshes/left_ankle_roll_link.STL",
    "right": "assets/robots/unitree_g1/meshes/right_ankle_roll_link.STL"
  },
  "root_link": "pelvis",
  "default_base_height": 0.793,
  "ankle_sole_offset_z": -0.035,
  "friction_mu": 0.7,
  "velocity_limit_override": 14.9,
  "keyframes": {
    "waist": "pelvis",
    "torso": "torso_link",
    "left_hip": "left_hip_roll_link",
    "left_knee": "left_knee_link",
    "left_ankle": "left_ankle_roll_link",
    "right_hip": "right_hip_roll_link",
    "right_knee": "right_knee_link",
    "right_ankle": "right_ankle_roll_link",
    "left_shoulder": "left_shoulder_roll_link",
    "left_elbow": "left_elbow_link",
    "left_wrist": "left_wrist_yaw_link",
    "right_shoulder": "right_shoulder_roll_link",
    "right_elbow": "right_elbow_link",
    "right_wrist": "right_wrist_yaw_link"
  },
  "tpose_joint_overrides": { ... },
  "standing_joint_overrides": { ... },
  "joint_limit_overrides": { ... },
  "collision_pairs": [
    ["left_ankle_roll_link", "right_ankle_roll_link", 0.09]
  ]
}
```

### Key Field Semantics

- **`urdf`**: Floating-base robot URDF loaded into Pinocchio with `JointModelFreeFlyer` (must carry valid `<inertial>` mass/inertia tags and `<limit effort="..." velocity="..."/>` for Stage 2 dynamics).
- **`foot_meshes.{left,right}`** & **`ankle_sole_offset_z`**: Binary/ASCII `.STL` or `.OBJ` foot meshes parsed at startup to extract rectangular support half-extents $(X, Y)$ for the 17-row 6D Contact Wrench Cone (CWC) and register operational sole frames `spark_left_sole` / `spark_right_sole`. Standing pelvis height is then auto-calibrated so soles touch $z = 0$.
- **`keyframes`**: Maps the 14 canonical anatomical roles (`waist`, `torso`, bilateral `hip`/`knee`/`ankle`, bilateral `shoulder`/`elbow`/`wrist`) to link frame names in the URDF. Wrist rotational DoFs between `elbow` and `wrist` are counted automatically; wrist orientation tracking is enabled iff both arms have $\ge 3$ rotational DoFs.
- **`tpose_joint_overrides`**: Joint angles transforming the robot's URDF zero configuration into an anatomical T-pose (arms horizontal along $\pm Y$, legs straight) used solely during Stage 1 rest-pose skeleton-parameter calibration.
- **`standing_joint_overrides`**: Natural relaxed standing joint angles (arms slightly abducted and flexed at the sides) used as the boundary target in `edit --mode connect_standing`.
- **`joint_limit_overrides`**: Optional physiological sub-ranges `[lower_rad, upper_rad]` intersected with mechanical URDF limits to prevent humanoids with $>180^\circ$ mechanical ranges from adopting non-humanoid hyperextended elbows, hyperextended knees, or inverted hip yaw branches.
- **`collision_pairs`**: List of `[link_a, link_b, min_distance_m]` enforced as smooth analytical distance inequalities during Stage 2A KTO and Stage 2C KDTO.
