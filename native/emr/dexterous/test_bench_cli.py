"""Test-only finite production CLI regression using the configured raw GRAB fixture."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

exe, config, assets, grab = map(lambda p: Path(p).resolve(), sys.argv[1:5])
with tempfile.TemporaryDirectory(prefix="htmr-dexterous-cli-") as tmp:
    root = Path(tmp)
    env = {**os.environ, "EMR_CONFIG_DIR": str(config), "EMR_ASSETS_DIR": str(assets),
           "EMR_GRAB_DIR": str(grab), "EMR_MANO_DIR": str(grab / "mano"),
           "EMR_OUTPUTS_DIR": str(root / "outputs"), "EMR_CACHE_DIR": str(root / "cache"),
           "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1",
           "PATH": "/nonexistent"}
    common = ["--clips", "s1/fixture", "--max-frames", "2", "--methods", "contact_frax",
              "--sides", "right", "left", "--frax-set", "max_iters=2", "polish=False"]

    def run(args):
        result = subprocess.run([str(exe), "retarget", "dexterous"] + common + args,
                                env=env, cwd=root, text=True, capture_output=True, timeout=180)
        assert result.returncode == 0, (args, result.returncode, result.stdout, result.stderr)
        return result.stdout

    run([])
    folder = root / "outputs/grab_to_robot_hand"
    rows = [folder / f"grab_runs/s1_fixture{side}.json" for side in ("", "_left")]
    before = [p.read_bytes() for p in rows]
    assert all(json.loads(p.read_text())["frames"] == 2 for p in rows)
    assert all(p.with_suffix(".npz").is_file() for p in rows)
    assert run([]).count("resumed") == 2
    assert before == [p.read_bytes() for p in rows]
    assert "resumed" not in run(["--no-resume"])
    run(["--no-score", "--tag", "_clock"])
    assert not (folder / "grab_results_clock.json").exists()
    assert not (folder / "grab_results_clock.md").exists()
    for side in ("", "_left"):
        row = json.loads((folder / f"grab_runs_clock_timing/s1_fixture{side}.json").read_text())
        assert row["score_seconds"] == 0 and "human_eq18" not in row
        assert row["methods"]["contact_frax"]["summary"] is None
    queue = root / "claims"
    assert run(["--queue", str(queue), "--order", "object"]).count("resumed") == 2
    assert len(list(queue.glob("*.claim"))) == 2
    assert list(folder.glob("grab_results_w*.json"))
    assert "s1_fixture (" not in run(["--queue", str(queue)])
    assert not any(str(root) in p.read_text() for p in rows)
print("dexterous CLI: in-process, dual-hand resume, force rerun, timing isolation and atomic claims passed")
