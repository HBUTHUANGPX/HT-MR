#!/usr/bin/env python3
"""Public entrypoints must never delegate to the old --root/view schema."""
import subprocess,sys
binary=sys.argv[1]
for command in ('locomotion','hoi'):
    p=subprocess.run([binary,'visualize',command,'--help'],capture_output=True,text=True,timeout=30)
    assert p.returncode==0 and '--result' in p.stdout and '--collision' in p.stdout,(command,p.stdout,p.stderr)
    for args in ([],['--result','missing.npz','--unknown'],['--result']):
        p=subprocess.run([binary,'visualize',command,*args],capture_output=True,text=True,timeout=30)
        assert p.returncode!=0 and 'native view schema' not in p.stderr,(command,p.stdout,p.stderr)
print('Native visualization CLI help and validation passed')
