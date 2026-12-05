"""Run the native decoupled CLI against an existing raw-input command fixture.

Usage: python test_decoupled_cli.py EMR_NATIVE COMMAND.json OUTPUT [MAX_FRAMES] [REFERENCE.npz]
The command fixture supplies dataset/model/asset paths, not solved trajectories.
"""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np


def main():
    exe, fixture, output = sys.argv[1:4]
    limit = int(sys.argv[4]) if len(sys.argv) > 4 else 3
    for arguments, error in [
        (["--method", "invalid"], "invalid HOI method"),
        (["--method", "decoupled", "--max-frames", "0"], "invalid --max-frames"),
        (["--max-frames", "-1"], "invalid --max-frames"),
        (["--max-frames", "3x"], "invalid --max-frames"),
    ]:
        bad = subprocess.run([exe, "retarget", "hoi", *arguments], capture_output=True, text=True)
        assert bad.returncode != 0 and error in bad.stderr, bad.stderr
    args = json.loads(Path(fixture).read_text())[1:]
    args[args.index("--output") + 1] = output
    scratch = Path(output).parent
    scratch.mkdir(parents=True, exist_ok=True)
    settings = scratch / (Path(output).name + "-missing-parts.json")
    parts_key = "object_parts_humoto" if "--humoto" in args else "object_parts_arctic" if "--arctic" in args else "object_parts"
    settings.write_text(json.dumps({parts_key: str(scratch / "nonexistent-convex-parts"), "variant": "keypoints"}))
    missing_args = args[:]
    if "--settings" in missing_args:
        missing_args[missing_args.index("--settings") + 1] = str(settings)
    else:
        missing_args.extend(["--settings", str(settings)])
    missing = subprocess.run([exe, "retarget", "hoi", *missing_args, "--method", "decoupled", "--max-frames", "1"], capture_output=True, text=True)
    assert missing.returncode != 0 and "no convex parts" in missing.stderr, missing.stderr
    command = [exe, "retarget", "hoi", *args, "--method", "decoupled", "--max-frames", str(limit)]
    subprocess.run(command, check=True)
    reports = list(Path(output).glob("*.json"))
    assert len(reports) == 1, reports
    info = json.loads(reports[0].read_text())
    data = np.load(reports[0].with_suffix(".npz"), allow_pickle=False)
    q = data["q"]
    assert info["method"] == info["meta"]["method"] == "decoupled"
    assert 0 < len(q) <= limit and q.shape[1] == 7 + len(info["joint_names"])
    assert len(set(info["joint_names"])) == len(info["joint_names"])
    for name in data.files:
        assert np.isfinite(data[name]).all(), name
        assert len(data[name]) == len(q), name
    for side in ("right", "left"):
        hand = data[f"extra_floating_q_{side}"]
        names = [n for n in info["joint_names"] if n.startswith(side + "_") and not n.endswith("_joint")]
        assert hand.shape == (len(q), 6 + len(names))
        np.testing.assert_array_equal(q[:, [7 + info["joint_names"].index(n) for n in names]], hand[:, 6:])
    timing = info["timing"]
    assert timing["frames"] == len(q) and timing["fps"] > 0
    assert abs(timing["solve_s"] - sum(timing[k] for k in ("body_solve_s", "right_hand_solve_s", "left_hand_solve_s"))) < 1e-9
    assert info["object_scale"] == 1.0
    assert info["table_scale"] == info["meta"]["clip_params"]["leg_scale"]
    assert info["meta"]["self_collision"] is False
    print(f"PASS method={info['method']} q={q.shape} finite=true frames={len(data['frames'])} finger_assembly=exact")
    if len(sys.argv) > 5:
        expected = np.load(sys.argv[5], allow_pickle=False)
        angle_deg = float(np.rad2deg(np.max(np.abs(q[:, 7:] - expected["q"][:, 7:]))))
        position_mm = float(np.max(np.abs(q[:, :3] - expected["q"][:, :3])) * 1000)
        a, b = q[:, 3:7], expected["q"][:, 3:7]
        same_sign = np.where(np.sum(a * b, axis=1, keepdims=True) < 0, -1, 1)
        rotation_deg = float(np.rad2deg(4 * np.arcsin(np.clip(np.linalg.norm(a - same_sign * b, axis=1) / 2, 0, 1))).max())
        assert max(angle_deg, rotation_deg) <= 0.001 and position_mm <= 0.01
        for name in ("object_poses", "part_poses", "table_poses"):
            if name in data:
                np.testing.assert_allclose(data[name], expected[name], rtol=0, atol=1e-8)
        print(f"PASS Python reference: joints_max_deg={angle_deg:.9g} base_rotation_max_deg={rotation_deg:.9g} base_max_mm={position_mm:.9g}")


if __name__ == "__main__":
    main()
