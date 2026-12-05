#!/usr/bin/env python3
"""Regression: stored robot settings may name an explicit JSON config."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

binary, base = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
env = {**os.environ, **json.loads((base/'environment.json').read_text())}
with tempfile.TemporaryDirectory(prefix='htmr-vis-config-') as temporary:
    root = Path(temporary)
    run = root/'run'
    run.mkdir()
    for suffix in ('', '_left'):
        for ext in ('.npz', '.json'):
            shutil.copy2(base/'fixtures/paired'/('s1_fixture'+suffix+ext), run)
    def invoke(command, out):
        args = [str(binary), 'visualize', command, '--run-dir', str(run), '--clips', 's1_fixture',
                '--methods', 'contact_frax', '--grab-root', str(base/'inputs/grab-paired'),
                '--mano-dir', str(base/'inputs/grab-paired/mano'), '--width', '80', '--height', '60',
                '--max-frames', '1', '--out-dir', str(out)]
        result = subprocess.run(args, env=env, capture_output=True, text=True, timeout=90)
        assert result.returncode == 0, (result.stdout, result.stderr)
        videos = list(out.glob('*.mp4'))
        assert len(videos) == 1, (result.stdout, result.stderr)
        return videos[0].read_bytes()
    configs = Path(env['EMR_CONFIG_DIR'])/'robots'
    for command in ('dexterous', 'dexterous-bimanual'):
        meta_path = run/'s1_fixture.json'
        row = json.loads(meta_path.read_text())
        row['settings']['robot'] = 'sharpa_wave'
        meta_path.write_text(json.dumps(row))
        named = invoke(command, root/command/'named')
        row['settings']['robot'] = str(configs/'sharpa_wave.json')
        meta_path.write_text(json.dumps(row))
        explicit = invoke(command, root/command/'explicit')
        assert named == explicit, 'Explicit config changed rendered output'
print('Single/bimanual named and explicit robot JSON configs match')
