#!/usr/bin/env python3
"""Exact vis.robot geometry and optional rendered RGB oracle; no native output.

python generate_robot_oracle.py --reference-root ORIGINAL --output /tmp/vis-robot
Synthetic models require no downloaded robot assets. Optional --robot NAME
requires --assets-root; --config-root defaults to repository configs/emr.
Native: htmr-test-emr-vis-robot /tmp/vis-robot/oracle.json [--pixels]
"""
from __future__ import annotations
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET


def main():
    p = argparse.ArgumentParser(__doc__)
    p.add_argument("--reference-root", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument(
        "--config-root",
        type=Path,
        default=Path(__file__).resolve().parents[3] / "configs/emr",
    )
    p.add_argument("--assets-root", type=Path)
    p.add_argument("--robot", action="append", default=[])
    p.add_argument(
        "--images",
        action="store_true",
        help="also record RGB frames for --pixels validation",
    )
    a = p.parse_args()
    if a.robot and a.assets_root is None:
        p.error("--robot requires --assets-root")
    a.output = a.output.resolve()
    a.output.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(a.reference_root.resolve()))
    import numpy as np
    import torch

    torch.set_num_threads(1)
    from extreme_motion_retargeting import paths
    from extreme_motion_retargeting.robots.humanoid import HumanoidConfig
    from extreme_motion_retargeting.eval.robot_model import MjRobotModel
    from extreme_motion_retargeting.vis.robot import (
        RobotRenderer,
        _hull_mesh,
        _floor,
        human_skeleton,
    )

    helper_path = (
        Path(__file__).resolve().parents[1] / "eval/generate_robot_model_oracle.py"
    )
    spec = importlib.util.spec_from_file_location(
        "robot_model_fixture_helper", helper_path
    )
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    synthetic = a.output / "synthetic"
    configs = helper.synthetic_cases(synthetic)
    # Exercise visible primitives, alpha exclusion, and non-default visual RGB.
    for xml in synthetic.glob("*.xml"):
        tree = ET.parse(xml)
        root = tree.getroot().find("worldbody/body[@name='pelvis']")
        ET.SubElement(
            root,
            "geom",
            name="visible_sphere",
            type="sphere",
            size=".025",
            pos=".14 0 .05",
            contype="0",
            conaffinity="0",
            rgba=".2 .7 .3 .4",
        )
        ET.SubElement(
            root,
            "geom",
            name="invisible_box",
            type="box",
            size=".03 .02 .01",
            pos="0 0 .2",
            contype="0",
            conaffinity="0",
            rgba="1 0 1 0",
        )
        tree.write(xml)
    cube = np.array(
        [[x, y, z] for x in [-0.1, 0.1] for y in [-0.2, 0.2] for z in [-0.3, 0.3]]
    )
    hulls = []
    for name, points, radii in [
        ("box", cube, np.zeros(8)),
        ("sphere", np.array([[0.003, -0.004, 0.005]]), np.array([0.019])),
        ("capsule", np.array([[0, 0, -0.03], [0, 0, 0.03]]), np.array([0.013, 0.013])),
        (
            "mixed",
            np.array([[0.02, 0, 0], [0, 0.03, 0], [0, 0, 0.04], [0, 0, 0]]),
            np.array([0, 0.01, 0, 0.015]),
        ),
    ]:
        v, f = _hull_mesh(points, radii)
        hulls.append(dict(name=name, points=points, radii=radii, vertices=v, faces=f))
    floors = []
    for center, half, tile in [
        ([0, 0, 0.8], 3.0, 0.5),
        ([-0.51, -0.01, 0.3], 1.25, 0.5),
        ([1.1, 2.2, 3], 0.625, 0.5),
    ]:
        v, f, c = _floor(np.array(center), half, tile)
        floors.append(
            dict(center=center, half=half, tile=tile, vertices=v, faces=f, colors=c)
        )
    names = ["j" + str(i) for i in range(24)]
    parents = np.array([-1] + list(range(23)))
    positions = np.arange(2 * 24 * 3, dtype=float).reshape(2, 24, 3) / 100.0
    motion = SimpleNamespace(
        joint_names=names,
        parents=parents,
        positions=positions,
        indices=lambda ns: np.array([names.index(n) for n in ns], dtype=int),
    )
    skeletons = []
    for selected in [None, ["j3", "j1", "j2", "j23"], [], ["j1", "j1", "j2"]]:
        expected = human_skeleton(motion, 0.73, 0.12, selected)
        skeletons.append(
            dict(
                names=names,
                parents=parents,
                positions=positions,
                scale=0.73,
                floor_dz=0.12,
                joints=selected,
                expected=expected,
            )
        )
    cases = []
    model_cases = [(synthetic, synthetic, str(cfg)) for cfg in configs]
    model_cases += [
        (a.config_root.resolve(), a.assets_root.resolve(), robot) for robot in a.robot
    ]
    for config_root, assets_root, robot in model_cases:
        paths.CONFIG_DIR, paths.ASSETS_DIR = config_root, assets_root
        cp = Path(robot)
        if not cp.exists():
            cp = config_root / (
                Path("robots") / (robot + ".json") if not cp.suffix else cp
            )
        model = MjRobotModel(HumanoidConfig.load(cp))
        q = np.zeros((3, 7 + len(model.joint_names)))
        q[:, 3] = 1
        q[:, 2] = model.config.default_base_height
        q[1, :3] += [0.125, -0.25, -0.2]
        q[1, 3:7] = [np.cos(0.2), 0, 0, np.sin(0.2)]
        q[1, 7:] = np.linspace(-0.2, 0.2, len(model.joint_names))
        q[2, :3] = [-0.51, 0.49, 0.15]
        q[2, 3:7] = [np.cos(0.15), np.sin(0.15), 0, 0]
        human = np.array([[[0, 0, 0.2], [0, 0, 0.6], [0.1, 0, 0.8]]] * 3, dtype=float)
        for view in ["visual", "collision"]:
            try:
                r = RobotRenderer(model, 64, 48, view=view)
            except ValueError as error:
                if "no visual geoms" not in str(error):
                    raise
                cases.append(
                    dict(
                        config_root=str(config_root),
                        assets_root=str(assets_root),
                        robot=str(cp),
                        view=view,
                        width=64,
                        height=48,
                        constructor_error=True,
                    )
                )
                continue
            meshes = [
                dict(geom=g, vertices=v, faces=f, color=color)
                for (g, v, f), color in zip(r.geoms, r.colors)
            ]
            world = []
            for row in q:
                model.set_qpos(row[:3], row[3:7], row[7:])
                world.append(r.geom_vertices())
            case = dict(
                config_root=str(config_root),
                assets_root=str(assets_root),
                robot=str(cp),
                view=view,
                q=q,
                geoms=meshes,
                world=world,
                width=64,
                height=48,
                human=human,
                parents=[-1, 0, 1],
            )
            if a.images:
                case["images"] = []
                for mode, points in [
                    ("robot", None),
                    ("human", dict(points=human, parents=np.array([-1, 0, 1]))),
                ]:
                    for i, img in enumerate(
                        r.frames(q[:, :3], q[:, 3:7], q[:, 7:], human=points)
                    ):
                        fn = f"{len(cases)}-{mode}-{i}.rgb"
                        (a.output / fn).write_bytes(img.tobytes())
                        case["images"].append(
                            dict(frame=i, human=points is not None, path=fn)
                        )
            cases.append(case)
    source = a.reference_root / "extreme_motion_retargeting/vis/robot.py"

    def encode(x):
        if isinstance(x, np.ndarray):
            return x.tolist()
        if isinstance(x, np.generic):
            return x.item()
        raise TypeError(type(x).__name__)

    output = dict(
        schema=1,
        reference_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        hulls=hulls,
        floors=floors,
        skeletons=skeletons,
        robots=cases,
    )
    path = a.output / "oracle.json"
    path.write_text(json.dumps(output, default=encode, separators=(",", ":")) + "\n")
    print(
        f"{path}: {len(hulls)} hulls, {len(floors)} floors, {len(skeletons)} skeletons, {len(cases)} robot views"
    )


if __name__ == "__main__":
    main()
