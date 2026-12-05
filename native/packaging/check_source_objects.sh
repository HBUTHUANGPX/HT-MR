#!/usr/bin/env bash
# Read-only source/object/link evidence capture. List must contain exactly 29
# repository-relative source paths, one per line; no inferred replacement list.
set -euo pipefail
[[ $# == 4 ]] || { echo "Usage: $0 REPO BUILD SOURCE_LIST_29 NEW_EVIDENCE_DIR" >&2; exit 2; }
repo=$(realpath "$1") build=$(realpath "$2") list=$(realpath "$3")
mkdir -- "$4"
out=$(realpath "$4")
exec python3 - "$repo" "$build" "$list" "$out" <<'PY'
import pathlib,sys,json,hashlib,re,shlex
repo,build,listing,out=map(pathlib.Path,sys.argv[1:])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
lines=[s.strip() for s in listing.read_text().splitlines() if s.strip() and not s.lstrip().startswith('#')]
if len(lines)!=29 or len(set(lines))!=29:raise SystemExit('Expected exactly 29 distinct source paths')
(out/'sources.input.txt').write_bytes(listing.read_bytes())
commands=[]
if (build/'compile_commands.json').is_file():commands=json.loads((build/'compile_commands.json').read_text())
links=list(build.rglob('link.txt'));makes=list(build.rglob('build.make'));rows=[]
for rel in lines:
 p=repo/rel
 if pathlib.Path(rel).is_absolute() or not p.resolve().is_relative_to(repo):raise SystemExit('Source must stay inside repository: '+rel)
 row={'source':rel,'exists':p.is_file(),'source_sha256':sha(p) if p.is_file() else None,'compile_commands':[],'make_rules':[],'objects':[],'links':[]}
 for c in commands:
  cp=pathlib.Path(c['file']);cp=cp if cp.is_absolute() else pathlib.Path(c['directory'])/cp
  if cp.resolve()==p.resolve():row['compile_commands'].append(c)
 for m in makes:
  txt=m.read_text(errors='replace')
  if str(p) in txt:row['make_rules'].append({'path':str(m),'sha256':sha(m),'matching_lines':[s for s in txt.splitlines() if str(p) in s]})
 # CMake preserves source basename/extensions in object paths. Capture all
 # candidates and demand link evidence; filename presence alone is insufficient.
 for obj in build.rglob(p.name+'.o'):
  # Only include objects belonging to a rule for this exact source path.
  if not any(str(obj.parent.parent / 'build.make') == r['path'] for r in row['make_rules']):
   continue
  try:mtime_ok=obj.stat().st_mtime_ns>=p.stat().st_mtime_ns
  except FileNotFoundError:mtime_ok=False
  row['objects'].append({'path':str(obj),'sha256':sha(obj),'not_older_than_source':mtime_ok})
  relative=str(obj.relative_to(build))
  for link in links:
   text=link.read_text(errors='replace');local=str(obj.relative_to(link.parent.parent.parent)) if obj.is_relative_to(link.parent.parent.parent) else relative
   if relative in text or local in text or str(obj) in text:
    row['links'].append({'path':str(link),'sha256':sha(link),'command':text})
 row['evidence_complete']=bool(row['exists'] and (row['compile_commands'] or row['make_rules']) and row['objects'] and row['links'] and all(x['not_older_than_source'] for x in row['objects']))
 rows.append(row)
result={'source_list_sha256':sha(listing),'repo':str(repo),'build':str(build),'files':rows,'passed':sum(r['evidence_complete'] for r in rows),'required':29,'limitations':['Makefile/object and link-command evidence; no claim of DWARF or binary-to-source reproducibility.','Ninja without compile_commands/link.txt is reported incomplete, never silently accepted.','Archive link evidence proves archive membership, not final executable retention.']}
(out/'source-object-links.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({'passed':result['passed'],'required':29}));sys.exit(0 if result['passed']==29 else 1)
PY
