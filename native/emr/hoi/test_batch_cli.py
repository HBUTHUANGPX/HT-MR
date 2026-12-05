"""Exercise real CLI parsing, skip accounting and finite self-exec workers without models."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

exe = Path(sys.argv[1]).resolve()
prefix = [str(exe)] + (["retarget", "hoi"] if exe.name == "emr-native" else [])
with tempfile.TemporaryDirectory(prefix="htmr-hoi-batch-") as tmp:
    root = Path(tmp)
    configs = root / "configs/emr/datasets"
    configs.mkdir(parents=True)
    entries = [
        {"dataset": "grab", "sequence": "s1/first", "window": [4, 12], "tags": ["first"]},
        {"dataset": "arctic", "sequence": "s01/box_use_01"},
        {"dataset": "humoto", "sequence": "seq/cup"},
    ]
    (configs / "hoi_small17.json").write_text(json.dumps({"clips": entries}))
    old = root / "old list.json"
    old.write_text(json.dumps({"sequences": ["s1/first", "s2/last"]}))
    env = {**os.environ, "HTMR_EMR_ROOT": str(root), "EMR_CONFIG_DIR": "configs/emr",
           "EMR_OUTPUTS_DIR": "outputs", "EMR_DATA_DIR": "absent"}
    for key in ("EMR_GRAB_DIR", "EMR_ARCTIC_DIR", "EMR_HUMOTO_DIR", "EMR_MANO_DIR", "EMR_BODY_MODELS_DIR"):
        env[key] = str(root / "absent")
    names = ["s1_first", "arctic_s01_box_use_01", "humoto_seq_cup", "s2_last"]
    def seed(folder):
        folder.mkdir(parents=True, exist_ok=True)
        for name in names:
            (folder / (name + ".json")).write_text(json.dumps({"timing": {"solve_s": 2., "frames": 10.}}))
    def run(args, code=0):
        r = subprocess.run(prefix + args, cwd=root, env=env, capture_output=True, text=True, timeout=60)
        assert r.returncode == code, (args, r.returncode, r.stdout, r.stderr)
        return r.stdout
    seed(root / "outputs/hoi/hand_first")
    output = run([])
    assert output.count(": exists") == 3 and "3 clips, 30 frames, solve 6.0 s: 5.0 FPS" in output
    out = root / "outputs/custom/decoupled_tag"
    seed(out)
    common = ["--clips", "hoi_small17", str(old), "grab:s1/first@0-4", "--method=decoupled",
              "--out-dir", "custom", "--tag", "_tag", "--set", "couple=False", "--hand-template", "mean"]
    before = {p: p.read_bytes() for p in out.glob("*.json")}
    output = run(common)
    assert output.count(": exists") == 4 and "4 clips, 40 frames, solve 8.0 s: 5.0 FPS" in output
    assert {p: p.read_bytes() for p in before} == before
    run(common + ["--overwrite"], 1)
    cores = sorted(os.sched_getaffinity(0))[:2]
    core_spec = f"{cores[0]}-{cores[-1]}" if cores[-1]-cores[0] == len(cores)-1 else ",".join(map(str, cores))
    output = run(common + ["--cores", core_spec, "--clips-per-process", "2"])
    assert output.count(": exists") == 4 and "4 clips, 40 frames, solve 8.0 s" in output.splitlines()[-1]
    output = run(common + ["--worker", "--cores", str(cores[0])])
    assert output.count(": exists") == 4
    # A failed batch stops at its first failing clip; later batches still run and are reaped.
    output = run(["--clips", "grab:s0/missing", "s1_first", "s2_last", "--cores", str(cores[0]),
                  "--clips-per-process", "2", "--out-dir", "custom", "--method", "decoupled", "--tag", "_tag"], 1)
    assert "s1_first: exists" not in output and "s2_last: exists" in output
    absolute = root / "absolute results"
    seed(absolute / "decoupled")
    assert "s1_first: exists" in run(["--clips=s1_first", "--method", "decoupled", "--out-dir", str(absolute)])
    for args in (["--clips"], ["--max-frames", "0"], ["--hand-template", "bad"], ["--method", "bad"],
                 ["--cores", "-1"], ["--unknown"], ["--window-start", "1"], ["--clips", "bad:clip"],
                 ["--clips-per-process", "bad"]):
        run(args, 1)
print("HOI standard CLI: defaults, relative roots, lists, stable deduplication, skip totals, overwrite, workers and failures passed")
