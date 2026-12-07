#!/usr/bin/env bash
# Native regression; requires g++, libxml2/yaml development files, bwrap, strace.
# All compilation and generated fixtures stay in the caller's external workdir.
set -euo pipefail
repo=$(realpath "$1")
work=$(realpath -m "$2")
mkdir -p "$work"
native="$repo/native/umr"
if [[ $# -ge 3 ]]; then
  binary=$(realpath "$3")
else
g++ -std=c++20 -O2 -I"$native/include" -I/usr/include/libxml2 \
  "$native/tests/robot_xml_relocation.cpp" "$native/src/robot_xml.cpp" \
  "$native/src/config.cpp" "$native/src/value.cpp" "$native/src/yaml.cpp" \
  -lxml2 -lyaml -o "$work/test-robot-xml-relocation"
binary="$work/test-robot-xml-relocation"
fi
input="$work/input"
output="$work/output"
"$binary" "$input" "$output" setup
for mode in readonly explicit explicit-fail disabled; do
  bwrap --die-with-parent --ro-bind / / --bind "$work" "$work" \
    --ro-bind "$input" "$input" \
    /usr/bin/strace -f -e trace=openat -o "$work/$mode.strace" \
    "$binary" "$input" "$output" "$mode" >"$work/$mode.log" 2>&1
  cat "$work/$mode.log"
done
# Assert a real read-only filesystem failure preceded the successful fallback.
grep -F 'EROFS' "$work/readonly.strace"
"$binary" "$input" "$output" writable
"$binary" "$input" "$output" relative
