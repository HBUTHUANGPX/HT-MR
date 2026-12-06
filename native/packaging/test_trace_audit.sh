#!/usr/bin/env bash
set -euo pipefail
audit=$1
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
printf '%s\n' '12 openat(AT_FDCWD, "/missing.py", O_RDONLY) = -1 ENOENT' '12 execve("/bundle/emr-native", [], []) = 0' > "$scratch/good"
bash "$audit" "$scratch/good" >/dev/null
for row in '12 execve("/usr/bin/python3", [], []) = -1 ENOENT' '12 openat(AT_FDCWD, "/x/site-packages/data", O_RDONLY) = 3' '12 openat(AT_FDCWD, "module.py", O_RDONLY) = 4'; do
 printf '%s\n' "$row" > "$scratch/bad"
 if bash "$audit" "$scratch/bad" >/dev/null; then echo 'forbidden record accepted' >&2; exit 1; fi
done
printf '%s\n' '12 openat(AT_FDCWD, "module.pyc", O_RDONLY <unfinished ...>' '12 <... openat resumed>) = 3' > "$scratch/split"
if bash "$audit" "$scratch/split" >/dev/null; then echo 'split forbidden record accepted' >&2; exit 1; fi
printf '%s\n' '12 openat(AT_FDCWD, "safe", O_RDONLY <unfinished ...>' > "$scratch/incomplete"
if bash "$audit" "$scratch/incomplete" >/dev/null 2>&1; then echo 'incomplete trace accepted' >&2; exit 1; fi
: > "$scratch/empty"
for path in "$scratch/empty" "$scratch/missing"; do
 if bash "$audit" "$path" >/dev/null 2>&1; then echo 'missing/empty trace accepted' >&2; exit 1; fi
done
for prefix in '12    ' '[pid 12] '; do
 printf '%s\n' "${prefix}openat(AT_FDCWD, \"module.py\", O_RDONLY <unfinished ...>" "${prefix}<... openat resumed>) = 3" > "$scratch/padded"
 if bash "$audit" "$scratch/padded" >/dev/null 2>&1; then echo 'padded split record accepted' >&2; exit 1; fi
done
