#!/usr/bin/env bash
set -euo pipefail
dest=$(realpath "$1"); mkdir -p "$dest/audit"
if find "$dest" -type f \( -name '*.py' -o -name '*.pyc' -o -name '*cpython*' -o -name 'libpython*' \) | grep -q .; then echo 'Python files in native distribution' >&2; exit 1; fi
: > "$dest/audit/ldd.txt"
while IFS= read -r -d '' file; do
 [[ $file != "$dest/share/umr/cuda/"*.cubin ]] || continue
 readelf -h "$file" >/dev/null 2>&1 || continue
 [[ $(basename "$file") != ld-linux* ]] || continue
 printf '%s\n' "${file#"$dest/"}" >> "$dest/audit/ldd.txt"
 output=$(env -i PATH=/usr/bin:/bin /usr/bin/ldd "$file" 2>&1 || true)
 printf '%s\n' "$output" >> "$dest/audit/ldd.txt"
 if printf '%s\n' "$output" | grep -E 'not found|site-packages|/\.venv/|anaconda|libpython'; then exit 1; fi
 while IFS= read -r dependency; do
  case $dependency in "$dest"/*|/lib*/ld-linux*|/usr/lib*/ld-linux*|*/libcuda.so*|*/libnvidia-*.so*|*/libGLX_nvidia.so*|*/libEGL_nvidia.so*) ;; *) echo "External dependency: $dependency" >&2; exit 1;; esac
 done < <(printf '%s\n' "$output" | awk '/=> \/.* \(/ {print $3}')
 rpath=$(patchelf --print-rpath "$file" 2>/dev/null || true)
 IFS=: read -ra parts <<< "$rpath"
 for part in "${parts[@]}"; do [[ -z $part || $part == '\$ORIGIN'* || $part == '$ORIGIN'* ]] || { echo "Absolute RPATH $file: $part" >&2; exit 1; }; done
done < <(find "$dest/bin" "$dest/lib" "$dest/share" -type f -print0)
