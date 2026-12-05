#!/usr/bin/env python3
"""Public entrypoints must never delegate to the old --root/view schema."""
import subprocess,sys
from pathlib import Path
binary=sys.argv[1]
for command in ('locomotion','hoi'):
    p=subprocess.run([binary,'visualize',command,'--help'],capture_output=True,text=True,timeout=30)
    assert p.returncode==0 and '--result' in p.stdout and '--collision' in p.stdout,(command,p.stdout,p.stderr)
    for args in ([],['--result','missing.npz','--unknown'],['--result']):
        p=subprocess.run([binary,'visualize',command,*args],capture_output=True,text=True,timeout=30)
        assert p.returncode!=0 and 'native view schema' not in p.stderr,(command,p.stdout,p.stderr)

for command, required in (('dexterous','--run-dir'), ('dexterous-bimanual','--run-dir'), ('dexterous_bimanual','--run-dir'), ('hoi-compare','--run'), ('hoi_compare','--run')):
    p=subprocess.run([binary,'visualize',command,'--help'],capture_output=True,text=True,timeout=30)
    assert p.returncode==0 and required in p.stdout,(command,p.stdout,p.stderr)
    p=subprocess.run([binary,'visualize',command,'--unknown'],capture_output=True,text=True,timeout=30)
    assert p.returncode!=0 and 'native view schema' not in p.stderr,(command,p.stdout,p.stderr)

source=(Path(__file__).parents[1]/'cli'/'emr_native_main.cpp').read_text()
assert 'run_view' not in source and 'native view schema' not in source
assert '"view"' not in source, 'visualization must not forward to umr-native view'
print('All five native visualization entrypoints, aliases and validation passed')
