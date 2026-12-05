#!/usr/bin/env python3
"""Generate external JSON oracles for test_robot_model.cpp; no native runtime changes.

Example (synthetic cases need no downloaded robot assets):
  python generate_robot_model_oracle.py --reference-root /path/to/original-emr \
      --output /tmp/robot-model-oracles
Add --assets-root ASSETS --robot unitree_g1 for a real-robot case.
Requires the reference's Python environment with numpy, scipy and MuJoCo.
Outputs are generated evidence, not files to check into the repository.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import importlib.metadata
import importlib.util
import json
from pathlib import Path
import sys


def synthetic_cases(root: Path) -> list[Path]:
    root.mkdir(parents=True, exist_ok=True)
    config = {
        "name": "synthetic", "urdf": "limits.urdf", "root_link": "pelvis",
        "joint_to_child": {"lp": "left_parent", "lf": "left_foot",
                           "rp": "right_parent", "rf": "right_foot"},
        "end_effectors": {name: {"parent_joint": joint} for name, joint in (
            ("left_hand", "lp"), ("right_hand", "rp"),
            ("left_foot", "lf"), ("right_foot", "rf"))},
        "default_base_height": .8, "ankle_height": .1,
        "evaluation": {"geometry": "visual_supplement", "foot_geometry": "auto",
                       "keypoints": {"pelvis": "pelvis", "left": "left_foot", "right": "right_foot"},
                       "self_collision_tree_distance": 2},
    }
    (root / "limits.urdf").write_text(
        '<robot name="limits"><joint name="lp"><limit velocity="3.5"/></joint>'
        '<joint name="lf"><limit velocity="0"/></joint>'
        '<joint name="rp"><limit velocity="-1"/></joint>'
        '<joint name="rf"><limit velocity="nan"/></joint></robot>')
    cube = " ".join(str(v) for x in [-.12, .12] for y in [-.07, .07]
                    for z in [-.03, .03] for v in [x, y, z]) + " 0 0 0"
    mesh = (f'<asset><mesh name="cube" vertex="{cube}"/>'
            '<mesh name="tetra" vertex="-.1 -.1 -.1 .1 -.1 -.1 0 .1 -.1 0 0 .1"/></asset>')
    mixed = ('<geom type="box" size=".1 .08 .02"/>'
             '<geom type="capsule" size=".03 .12"/>'
             '<geom type="cylinder" size=".06 .04"/>'
             '<geom type="mesh" mesh="tetra"/>')
    cylinder = '<geom type="cylinder" size=".08 .03"/>'
    cases = []

    def write(name, mode, left, right, geometry="visual_supplement", distance=2, separation=.12):
        xml = f'''<mujoco><compiler angle="radian"/>{mesh}<worldbody>
          <body name="pelvis"><geom type="sphere" size=".1"/>
            <body name="left_parent" pos="0 {separation} -.25">
              <joint name="lp" axis="1 0 0" range="-2 2"/>
              <geom type="capsule" size=".04 .2"/>
              <body name="left_foot" pos="0 0 -.3">
                <joint name="lf" axis="0 1 0" range="-1 1"/>{left}
                <geom name="lv" type="mesh" mesh="cube" contype="0" conaffinity="0"/>
              </body>
            </body>
            <body name="right_parent" pos="0 {-separation} -.25">
              <joint name="rp" axis="1 0 0" range="-2 2"/>
              <geom type="capsule" size=".04 .2"/>
              <body name="right_foot" pos="0 0 -.3">
                <joint name="rf" axis="0 1 0" range="-1 1"/>{right}
                <geom name="rv" type="mesh" mesh="tetra" contype="0" conaffinity="0"/>
              </body>
            </body>
          </body></worldbody></mujoco>'''
        (root / f"{name}.xml").write_text(xml)
        cfg = copy.deepcopy(config)
        cfg["evaluation"].update(model=f"{name}.xml", foot_geometry=mode, geometry=geometry,
                                 self_collision_tree_distance=distance)
        path = root / f"{name}.json"
        path.write_text(json.dumps(cfg, indent=2))
        cases.append(path)

    write("mixed", "collision", mixed, cylinder)
    write("visual", "visual", mixed, cylinder)
    write("auto", "auto", '<geom type="sphere" size=".02"/><geom type="box" size=".12 .1 .02"/>',
          '<geom type="sphere" size=".03"/>')
    write("collision", "collision", '<geom type="sphere" size=".02"/>',
          '<geom type="sphere" size=".03"/>', geometry="collision")
    write("tree_zero", "collision", mixed, cylinder, distance=0)
    write("zero_contacts", "collision", mixed, cylinder, distance=0, separation=.06)

    # A real URDF compile path: compiler overrides, a fused fixed toe, primitive
    # sole geometry, and independently parsed velocity limits.
    cfg = copy.deepcopy(config)
    cfg["urdf"] = "fixture.urdf"
    cfg["evaluation"]["model"] = "fixture.urdf"
    parts = ['<robot name="fixture"><mujoco><compiler discardvisual="true"/></mujoco>']
    inertia = ('<inertial><mass value="1"/><inertia ixx=".01" ixy="0" ixz="0" '
               'iyy=".01" iyz="0" izz=".01"/></inertial>')
    for name in ["pelvis", "left_parent", "left_foot", "right_parent", "right_foot", "left_toe"]:
        geom = ('<sphere radius=".06"/>' if name.endswith("parent") or name == "pelvis"
                else '<box size=".15 .08 .05"/>')
        parts.append(f'<link name="{name}">{inertia}<collision><geometry>{geom}</geometry>'
                     f'</collision><visual><geometry>{geom}</geometry></visual></link>')
    for name, parent, child, xyz, velocity in [
        ("lp", "pelvis", "left_parent", "0 .15 -.2", "3.5"),
        ("lf", "left_parent", "left_foot", "0 0 -.3", "0"),
        ("rp", "pelvis", "right_parent", "0 -.15 -.2", "-1"),
        ("rf", "right_parent", "right_foot", "0 0 -.3", "nan"),
    ]:
        parts.append(f'<joint name="{name}" type="revolute"><parent link="{parent}"/>'
                     f'<child link="{child}"/><origin xyz="{xyz}"/><axis xyz="0 1 0"/>'
                     f'<limit lower="-2" upper="2" effort="10" velocity="{velocity}"/></joint>')
    parts.append('<joint name="toe" type="fixed"><parent link="left_foot"/>'
                 '<child link="left_toe"/><origin xyz=".1 0 -.025"/></joint></robot>')
    (root / "fixture.urdf").write_text("".join(parts))
    path = root / "urdf.json"
    path.write_text(json.dumps(cfg, indent=2))
    return cases + [path]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--config-root", type=Path,
                        default=Path(__file__).resolve().parents[3] / "configs/emr")
    parser.add_argument("--assets-root", type=Path)
    parser.add_argument("--robot", action="append", default=[])
    args = parser.parse_args()
    if args.robot and args.assets_root is None:
        parser.error("--robot requires --assets-root")
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(args.reference_root.resolve()))
    # Load the exact source file, avoiding unrelated eval/__init__.py imports.
    source = args.reference_root / "extreme_motion_retargeting/eval/robot_model.py"
    spec = importlib.util.spec_from_file_location("robot_model_reference", source)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    import numpy as np
    from extreme_motion_retargeting import paths
    from extreme_motion_retargeting.robots.humanoid import HumanoidConfig

    paths.CACHE_DIR = args.output / "reference-cache"
    provenance = {"reference_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
                  "reference_source": str(source.resolve()), "seed": 410,
                  "versions": {k: importlib.metadata.version(k) for k in ["numpy", "scipy", "mujoco"]}}
    synthetic = args.output / "synthetic"
    cases = [(p.stem, synthetic, synthetic, p.name) for p in synthetic_cases(synthetic)]
    cases += [(Path(robot).stem, args.config_root.resolve(), args.assets_root.resolve(), robot)
              for robot in args.robot]
    outputs = []
    for name, configs, assets, robot in cases:
        paths.CONFIG_DIR, paths.ASSETS_DIR = configs, assets
        # Resolve explicitly: the reference registry caches CONFIG_DIR at import,
        # whereas this generator deliberately switches roots between cases.
        config_path = Path(robot)
        if not config_path.exists():
            config_path = configs / (Path("robots") / f"{robot}.json"
                                     if not config_path.suffix else config_path)
        config = HumanoidConfig.load(config_path)
        model = module.MjRobotModel(config)
        n, frames = len(model.joint_names), 30
        rng = np.random.default_rng(410)
        q = np.zeros((frames, 7 + n))
        q[:, 3], q[:, 2] = 1, model.config.default_base_height
        q[1:, 7:] = rng.uniform(-1.5, 1.5, (frames - 1, n))
        q[1:, 2] = rng.uniform(-.1, 1., frames - 1)
        q[1:, 3:7] = rng.normal(size=(frames - 1, 4))
        q[1:, 3:7] /= np.linalg.norm(q[1:, 3:7], axis=1)[:, None]
        trajectory = model.run(q[:, :3], q[:, 3:7], q[:, 7:])

        def geometry(prefix):
            points = getattr(trajectory, prefix + "foot_points")
            radius = getattr(trajectory, prefix + "foot_radius")
            pairs = getattr(trajectory, prefix + "self_pairs")
            return {
                "foot_points": points.transpose(1, 0, 2, 3).tolist(),
                "foot_radius": radius.tolist(),
                "floor_pen_body": getattr(trajectory, prefix + "floor_pen_body").tolist(),
                "self_pen": getattr(trajectory, prefix + "self_pen").tolist(),
                "self_pairs": [[a, b, count] for (a, b), count in sorted(pairs.items())],
                "self_pair_order": [list(pair) for pair in pairs],
                "lowest_indices": np.nanargmin(points[:, :, :, 2] - radius, axis=2).T.tolist(),
            }

        result = {"schema": 1, "provenance": provenance,
                  "config_root": "synthetic" if configs == synthetic else str(configs),
                  "assets_root": "synthetic" if assets == synthetic else str(assets),
                  "robot": robot, "joint_names": list(model.joint_names), "q": q.tolist(),
                  "limits": model.limits.tolist(), "vel_limits": model.vel_limits.tolist(),
                  "keypoints": {k: v.tolist() for k, v in trajectory.keypoints.items()},
                  "pelvis_rot": trajectory.pelvis_rot.tolist(),
                  "zero_pose_keypoints": {k: v[None].tolist() for k, v in model.zero_pose_keypoints().items()},
                  "evaluation": geometry(""), "bench": geometry("bench_")}
        output = args.output / f"{name}.oracle.json"
        output.write_text(json.dumps(result, allow_nan=True, separators=(",", ":")) + "\n")
        outputs.append({"path": output.name, "sha256": hashlib.sha256(output.read_bytes()).hexdigest()})
        print(f"GENERATED {output} ({frames} frames, {n} joints)", flush=True)
    manifest = {"provenance": provenance, "oracles": outputs,
                "fixtures": {p.relative_to(args.output).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                             for p in sorted(synthetic.iterdir()) if p.is_file()}}
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    main()
